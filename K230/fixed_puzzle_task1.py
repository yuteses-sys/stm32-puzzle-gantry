"""
Problem E - task 1 vision program for the LC K230 CanMV board.

Pipeline:
    1. Locate the black A4 sheet and rectify it to paper coordinates.
    2. Derive the physical A4 half line at y = 148.5 mm.
    3. Segment the four white pieces in the upper half.
    4. Match them against the fixed 100 mm x 60 mm puzzle geometry.
    5. Draw the solved puzzle and report stable piece poses.

The file is intentionally standalone so it can be copied to the K230 SD card
and run directly from CanMV IDE.
"""

import gc
import math
import os
import time

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from ulab import numpy as np
except ImportError:
    import numpy as np

try:
    import image
    from media.display import Display
    from media.media import MediaManager
    from media.sensor import CAM_CHN_ID_0, CAM_CHN_ID_1, Sensor
    K230_RUNTIME = True
except ImportError:
    image = None
    Display = None
    MediaManager = None
    Sensor = None
    CAM_CHN_ID_0 = 0
    CAM_CHN_ID_1 = 1
    K230_RUNTIME = False


# ---------------------------------------------------------------------------
# User configuration
# ---------------------------------------------------------------------------

BUILD_NAME = "V4.4"

PUZZLE_MODE_BASIC_FIXED = 1
PUZZLE_MODE_RANDOM_WHITE = 2
PUZZLE_MODE_RANDOM_CARD = 3

CAMERA_WIDTH = 1920
CAMERA_HEIGHT = 1080
CAMERA_FPS = 30
DETECT_WIDTH = 640
DETECT_HEIGHT = 360
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_TO_IDE = True
DISPLAY_IDE_QUALITY = 60
FORCE_IDE_PREVIEW = False
IDE_PREVIEW_INTERVAL_FRAMES = 6

VIDEO_CHANNEL = CAM_CHN_ID_0
DETECT_CHANNEL = CAM_CHN_ID_1

# The physical top edge of the portrait A4 sheet in the camera image.
# Valid values: "TOP", "RIGHT", "BOTTOM", "LEFT".
PAPER_TOP_EDGE = "LEFT"

# Keep None for automatic black-paper detection. If the background is also
# black, fill four image points in physical paper order:
# top-left, top-right, bottom-right, bottom-left.
MANUAL_PAPER_CORNERS = None

A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0
A4_HALF_Y_MM = 148.5
PIXELS_PER_MM = 2.0
RECTIFIED_WIDTH = int(A4_WIDTH_MM * PIXELS_PER_MM)
RECTIFIED_HEIGHT = int(A4_HEIGHT_MM * PIXELS_PER_MM)

# The fixed target is centered in the lower half.
TARGET_X_MM = 55.0
TARGET_Y_MM = 190.0
TARGET_WIDTH_MM = 100.0
TARGET_HEIGHT_MM = 60.0

FIXED_TARGET_MIRROR_X = False
FIXED_TARGET_MIRROR_Y = False
# Place the large triangle first, then the lower, upper-left and middle pieces.
JOB_ORDER = (1, 3, 0, 2)

PAPER_DARK_MAX = 120
PAPER_ADAPTIVE_MIN = 70
PAPER_ADAPTIVE_MAX = 195
PAPER_OTSU_OFFSET = -10
PAPER_FRAME_EXCLUSION_PX = 18
PAPER_MIN_FRAME_FRACTION = 0.16
PAPER_MAX_FRAME_FRACTION = 0.94
PAPER_SINGLE_MIN_FULL_FRAME_FRACTION = 0.40
PAPER_DETECT_INTERVAL = 8
PAPER_DETECT_INTERVAL_MS = 250
PAPER_HOLD_FRAMES = 120
PAPER_HOLD_MS = 2500
PAPER_SMOOTH_ALPHA = 0.25
PAPER_MAX_SMOOTH_JUMP_PX = 10.0
PAPER_LARGE_JUMP_CONFIRMATIONS = 2
PAPER_INCOHERENT_JUMP_CONFIRMATIONS = 4
PAPER_LARGE_JUMP_MATCH_PX = 14.0
PAPER_PENDING_HOLD_CONFIRMATIONS = 2
PAPER_BORDER_TOUCH_PENALTY = 0.06
PAPER_PAIR_COMPONENT_MIN_FRACTION = 0.065
PAPER_PAIR_COMPONENT_MAX_FRACTION = 0.60
PAPER_PAIR_MIN_BALANCE = 0.45
PAPER_PAIR_MIN_DARK_FILL = 0.90
PAPER_PAIR_MAX_COMPONENTS = 5
PAPER_PAIR_SCORE_BONUS = 0.08
PAPER_DIVIDER_SEARCH_MM = 18.0
PAPER_DIVIDER_MIN_COVERAGE = 0.58
PAPER_DIVIDER_END_BAND_FRACTION = 0.16
PAPER_DIVIDER_MIN_END_COVERAGE = 0.40
PAPER_DIVIDER_MAX_GAP_FRACTION = 0.22
PAPER_DIVIDER_EDGE_COVERAGE = 0.24
PAPER_DIVIDER_MIN_WIDTH_MM = 0.5
PAPER_DIVIDER_MAX_WIDTH_MM = 10.0
PAPER_DIVIDER_MAX_OFFSET_MM = 18.0
PAPER_DIVIDER_BRIGHT_MIN = 135
PAPER_DIVIDER_BRIGHT_MAX = 235
PAPER_DIVIDER_SCORE_BONUS = 0.46

WHITE_GRAY_MIN = 112
WHITE_GRAY_MAX = 230
WHITE_OTSU_MARGIN = 18
PAPER_EDGE_MARGIN_MM = 5.0
DIVIDER_PIECE_GAP_MM = 2.0
HALF_LINE_MARGIN_MM = 7.0
MIN_PIECE_AREA_MM2 = 260.0
MAX_PIECE_AREA_MM2 = 2800.0
MAX_PIECE_CANDIDATES = 7
POLYGON_APPROX_RATIOS = (
    0.012, 0.018, 0.025, 0.035, 0.050, 0.065, 0.080
)

FIXED_AREA_ORDER = (1, 3, 2, 0)
FIXED_AREA_FRACTION_MAX_ERROR = 0.09
FIXED_TOTAL_SCALE_MIN = 0.78
FIXED_TOTAL_SCALE_MAX = 1.22
FIXED_EDGE_SIGNATURE_MAX_ERROR = 0.12

MAX_PAIR_RMS_MM = 4.5
MIN_PAIR_SCALE = 0.80
MAX_PAIR_SCALE = 1.20
MAX_PAIR_AREA_ERROR = 0.42
MAX_ASSIGNMENT_COST = 50.0
MIN_ASSIGNMENT_MARGIN = 1.0

STABLE_REQUIRED_FRAMES = 5
STABLE_POSITION_MM = 2.0
STABLE_ANGLE_DEG = 2.5

OSD_REFRESH_MS = 120
STATUS_PRINT_MS = 1000
GC_INTERVAL_FRAMES = 60


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

EPSILON = 1e-7


def ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.monotonic() * 1000)


def ticks_diff(new_value, old_value):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(new_value, old_value)
    return new_value - old_value


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def distance(first, second):
    dx = first[0] - second[0]
    dy = first[1] - second[1]
    return math.sqrt(dx * dx + dy * dy)


def normalize_angle_degrees(angle):
    while angle <= -180.0:
        angle += 360.0
    while angle > 180.0:
        angle -= 360.0
    return angle


def angle_error_degrees(first, second):
    return abs(normalize_angle_degrees(first - second))


def signed_polygon_area(polygon):
    total = 0.0
    for index in range(len(polygon)):
        first = polygon[index]
        second = polygon[(index + 1) % len(polygon)]
        total += first[0] * second[1] - first[1] * second[0]
    return 0.5 * total


def polygon_area(polygon):
    return abs(signed_polygon_area(polygon))


def polygon_centroid(polygon):
    cross_sum = 0.0
    center_x = 0.0
    center_y = 0.0
    for index in range(len(polygon)):
        first = polygon[index]
        second = polygon[(index + 1) % len(polygon)]
        cross = first[0] * second[1] - second[0] * first[1]
        cross_sum += cross
        center_x += (first[0] + second[0]) * cross
        center_y += (first[1] + second[1]) * cross
    if abs(cross_sum) < EPSILON:
        return (
            sum(point[0] for point in polygon) / len(polygon),
            sum(point[1] for point in polygon) / len(polygon),
        )
    return center_x / (3.0 * cross_sum), center_y / (3.0 * cross_sum)


def point_in_polygon(point, polygon):
    inside = False
    previous = polygon[-1]
    for current in polygon:
        crosses = ((current[1] > point[1]) != (previous[1] > point[1]))
        if crosses:
            denominator = previous[1] - current[1]
            if abs(denominator) < EPSILON:
                denominator = EPSILON
            x_cross = (
                (previous[0] - current[0])
                * (point[1] - current[1])
                / denominator
                + current[0]
            )
            if point[0] < x_cross:
                inside = not inside
        previous = current
    return inside


def point_segment_distance(point, start, end):
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq < EPSILON:
        return distance(point, start)
    ratio = (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
    ) / length_sq
    ratio = clamp(ratio, 0.0, 1.0)
    closest = (start[0] + ratio * dx, start[1] + ratio * dy)
    return distance(point, closest)


def polygon_clearance(point, polygon):
    if not point_in_polygon(point, polygon):
        return 0.0
    return min(
        point_segment_distance(
            point, polygon[index], polygon[(index + 1) % len(polygon)]
        )
        for index in range(len(polygon))
    )


def safest_polygon_point(polygon):
    center = polygon_centroid(polygon)
    best_point = center
    best_clearance = polygon_clearance(center, polygon)
    min_x = min(point[0] for point in polygon)
    max_x = max(point[0] for point in polygon)
    min_y = min(point[1] for point in polygon)
    max_y = max(point[1] for point in polygon)
    step = 1.0
    y = min_y + 0.5
    while y <= max_y:
        x = min_x + 0.5
        while x <= max_x:
            candidate = (x, y)
            clearance = polygon_clearance(candidate, polygon)
            if clearance > best_clearance:
                best_point = candidate
                best_clearance = clearance
            x += step
        y += step
    return best_point, best_clearance


def ensure_clockwise(polygon):
    points = list(polygon)
    if signed_polygon_area(points) < 0.0:
        points.reverse()
    return points


def solve_linear_system(augmented):
    size = len(augmented)
    matrix = [list(row) for row in augmented]
    for column in range(size):
        pivot = column
        pivot_value = abs(matrix[pivot][column])
        for row in range(column + 1, size):
            value = abs(matrix[row][column])
            if value > pivot_value:
                pivot = row
                pivot_value = value
        if pivot_value < EPSILON:
            raise ValueError("singular homography")
        if pivot != column:
            matrix[column], matrix[pivot] = matrix[pivot], matrix[column]
        divisor = matrix[column][column]
        for item in range(column, size + 1):
            matrix[column][item] /= divisor
        for row in range(size):
            if row == column:
                continue
            factor = matrix[row][column]
            if abs(factor) < EPSILON:
                continue
            for item in range(column, size + 1):
                matrix[row][item] -= factor * matrix[column][item]
    return [matrix[index][size] for index in range(size)]


def homography_from_four_points(source, destination):
    rows = []
    for (x_value, y_value), (u_value, v_value) in zip(source, destination):
        rows.append([
            x_value, y_value, 1.0, 0.0, 0.0, 0.0,
            -u_value * x_value, -u_value * y_value, u_value,
        ])
        rows.append([
            0.0, 0.0, 0.0, x_value, y_value, 1.0,
            -v_value * x_value, -v_value * y_value, v_value,
        ])
    values = solve_linear_system(rows)
    return [
        [values[0], values[1], values[2]],
        [values[3], values[4], values[5]],
        [values[6], values[7], 1.0],
    ]


def apply_homography(point, matrix):
    x_value, y_value = point
    denominator = (
        matrix[2][0] * x_value
        + matrix[2][1] * y_value
        + matrix[2][2]
    )
    if abs(denominator) < EPSILON:
        return None
    return (
        (
            matrix[0][0] * x_value
            + matrix[0][1] * y_value
            + matrix[0][2]
        ) / denominator,
        (
            matrix[1][0] * x_value
            + matrix[1][1] * y_value
            + matrix[1][2]
        ) / denominator,
    )


def order_image_quad(points):
    if len(points) != 4:
        raise ValueError("quad needs four points")
    top_left = min(points, key=lambda point: point[0] + point[1])
    bottom_right = max(points, key=lambda point: point[0] + point[1])
    top_right = max(points, key=lambda point: point[0] - point[1])
    bottom_left = min(points, key=lambda point: point[0] - point[1])
    ordered = [top_left, top_right, bottom_right, bottom_left]
    if len(set((round(p[0], 3), round(p[1], 3)) for p in ordered)) != 4:
        raise ValueError("invalid quad")
    return ordered


def orient_paper_quad(image_quad):
    # Each list is physical top-left, top-right, bottom-right, bottom-left.
    # For LEFT, physical x grows from image top to bottom; this is a mirrored
    # ordering relative to the image contour and is required by the fixture.
    orientations = {
        "TOP": (0, 1, 2, 3),
        "RIGHT": (1, 2, 3, 0),
        "BOTTOM": (2, 3, 0, 1),
        "LEFT": (0, 3, 2, 1),
    }
    indices = orientations.get(PAPER_TOP_EDGE)
    if indices is None:
        raise ValueError("invalid PAPER_TOP_EDGE")
    return [image_quad[index] for index in indices]


def similarity_fit(source, target):
    if len(source) != len(target) or not source:
        return None
    # Vertex fitting must use the arithmetic mean. An area centroid gives
    # unequal vertex weights and produces a false RMS error on triangles.
    count = len(source)
    source_center = (
        sum(point[0] for point in source) / count,
        sum(point[1] for point in source) / count,
    )
    target_center = (
        sum(point[0] for point in target) / count,
        sum(point[1] for point in target) / count,
    )
    denominator = 0.0
    cosine_sum = 0.0
    sine_sum = 0.0
    for source_point, target_point in zip(source, target):
        sx = source_point[0] - source_center[0]
        sy = source_point[1] - source_center[1]
        tx = target_point[0] - target_center[0]
        ty = target_point[1] - target_center[1]
        denominator += sx * sx + sy * sy
        cosine_sum += sx * tx + sy * ty
        sine_sum += sx * ty - sy * tx
    if denominator < EPSILON:
        return None
    cosine = cosine_sum / denominator
    sine = sine_sum / denominator
    scale = math.sqrt(cosine * cosine + sine * sine)
    offset_x = (
        target_center[0]
        - cosine * source_center[0]
        + sine * source_center[1]
    )
    offset_y = (
        target_center[1]
        - sine * source_center[0]
        - cosine * source_center[1]
    )
    error_sum = 0.0
    for source_point, target_point in zip(source, target):
        fitted = (
            cosine * source_point[0] - sine * source_point[1] + offset_x,
            sine * source_point[0] + cosine * source_point[1] + offset_y,
        )
        error = distance(fitted, target_point)
        error_sum += error * error
    return {
        "cosine": cosine,
        "sine": sine,
        "scale": scale,
        "angle_deg": math.degrees(math.atan2(sine, cosine)),
        "offset": (offset_x, offset_y),
        "rms_mm": math.sqrt(error_sum / len(source)),
    }


def best_similarity_fit(source, target):
    best = None
    count = len(source)
    orientations = [list(target), list(reversed(target))]
    for oriented in orientations:
        for shift in range(count):
            shifted = [
                oriented[(index + shift) % count] for index in range(count)
            ]
            fit = similarity_fit(source, shifted)
            if fit is not None and (
                best is None or fit["rms_mm"] < best["rms_mm"]
            ):
                best = fit
    return best


def apply_similarity(point, transform):
    return (
        transform["cosine"] * point[0]
        - transform["sine"] * point[1]
        + transform["offset"][0],
        transform["sine"] * point[0]
        + transform["cosine"] * point[1]
        + transform["offset"][1],
    )


def polygon_edge_lengths(polygon):
    return [
        distance(polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    ]


def polygon_edge_signature(polygon):
    lengths = sorted(polygon_edge_lengths(polygon), reverse=True)
    total = sum(lengths)
    if total <= EPSILON:
        return []
    return [value / total for value in lengths]


def edge_signature_error(first, second):
    first_signature = polygon_edge_signature(first)
    second_signature = polygon_edge_signature(second)
    if len(first_signature) != len(second_signature):
        return 1.0
    return max(
        abs(first_signature[index] - second_signature[index])
        for index in range(len(first_signature))
    )


def longest_edge_angle_degrees(polygon):
    lengths = polygon_edge_lengths(polygon)
    edge_index = max(range(len(lengths)), key=lambda index: lengths[index])
    first = polygon[edge_index]
    second = polygon[(edge_index + 1) % len(polygon)]
    return math.degrees(math.atan2(
        second[1] - first[1], second[0] - first[0]
    ))


def fixed_piece_rotation_degrees(template_polygon, observed_polygon):
    return normalize_angle_degrees(
        longest_edge_angle_degrees(template_polygon)
        - longest_edge_angle_degrees(observed_polygon)
    )


def fixed_target_point(point):
    x_value = point[0]
    y_value = point[1]
    if FIXED_TARGET_MIRROR_X:
        x_value = TARGET_WIDTH_MM - x_value
    if FIXED_TARGET_MIRROR_Y:
        y_value = TARGET_HEIGHT_MM - y_value
    return (x_value, y_value)


def fixed_target_polygon(polygon):
    return [fixed_target_point(point) for point in polygon]


def build_templates():
    # Figure 2 geometry, in millimetres relative to the target top-left.
    polygons = (
        ((0.0, 0.0), (20.0, 0.0), (36.0, 12.0), (0.0, 20.0)),
        ((20.0, 0.0), (100.0, 0.0), (100.0, 60.0)),
        ((0.0, 20.0), (36.0, 12.0), (76.0, 42.0), (0.0, 30.0)),
        ((0.0, 30.0), (76.0, 42.0), (100.0, 60.0), (0.0, 60.0)),
    )
    templates = []
    for piece_id, polygon in enumerate(polygons):
        ordered = ensure_clockwise(fixed_target_polygon(polygon))
        safe_point = polygon_centroid(ordered)
        clearance = polygon_clearance(safe_point, ordered)
        templates.append({
            "piece_id": piece_id,
            "polygon": ordered,
            "area_mm2": polygon_area(ordered),
            "safe_point": safe_point,
            "clearance_mm": clearance,
        })
    return templates


FIXED_TEMPLATES = build_templates()


# ---------------------------------------------------------------------------
# Paper and piece detection
# ---------------------------------------------------------------------------

NP_UINT8 = getattr(np, "uint8", None)
NP_INT32 = getattr(np, "int32", getattr(np, "int16", None))
NP_FLOAT = getattr(np, "float", getattr(np, "float32", None))


def contour_points(contour):
    points = []
    for value in contour:
        first = value[0]
        if hasattr(first, "__len__"):
            points.append((float(first[0]), float(first[1])))
        else:
            points.append((float(value[0]), float(value[1])))
    return points


class PaperMapper:
    def __init__(self, paper_corners):
        rect_corners = (
            (0.0, 0.0),
            (RECTIFIED_WIDTH - 1.0, 0.0),
            (RECTIFIED_WIDTH - 1.0, RECTIFIED_HEIGHT - 1.0),
            (0.0, RECTIFIED_HEIGHT - 1.0),
        )
        self.paper_corners = list(paper_corners)
        self.image_to_rect_matrix = homography_from_four_points(
            self.paper_corners, rect_corners
        )
        self.rect_to_image_matrix = homography_from_four_points(
            rect_corners, self.paper_corners
        )
        self.cv_image_to_rect = np.array(
            self.image_to_rect_matrix, dtype=NP_FLOAT
        )

    def paper_to_image(self, point_mm):
        rect_point = (
            point_mm[0] * PIXELS_PER_MM,
            point_mm[1] * PIXELS_PER_MM,
        )
        return apply_homography(rect_point, self.rect_to_image_matrix)


class BlackPaperDetector:
    def __init__(self):
        self.close_kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT, (9, 9)
        )

    @staticmethod
    def combined_hull(first, second):
        points = contour_points(first) + contour_points(second)
        contour = np.array(
            [
                [[int(round(point[0])), int(round(point[1]))]]
                for point in points
            ],
            dtype=NP_INT32,
        )
        return cv2.convexHull(contour)

    @staticmethod
    def divider_evidence(gray, oriented_corners):
        result = {
            "valid": False,
            "y_mm": 0.0,
            "width_mm": 0.0,
            "coverage": 0.0,
            "threshold": 0,
            "end_coverage": 0.0,
            "gap_fraction": 1.0,
            "continuity": 0.0,
        }
        try:
            rect_width = int(round(A4_WIDTH_MM))
            rect_height = int(round(A4_HEIGHT_MM))
            rect_corners = (
                (0.0, 0.0),
                (rect_width - 1.0, 0.0),
                (rect_width - 1.0, rect_height - 1.0),
                (0.0, rect_height - 1.0),
            )
            matrix = homography_from_four_points(
                oriented_corners, rect_corners
            )
            rectified = cv2.warpPerspective(
                gray,
                np.array(matrix, dtype=NP_FLOAT),
                (rect_width, rect_height),
                flags=cv2.INTER_LINEAR,
            )
            otsu_value, _ = cv2.threshold(
                rectified,
                0,
                255,
                cv2.THRESH_BINARY | cv2.THRESH_OTSU,
            )
            bright_threshold = int(clamp(
                int(otsu_value) + WHITE_OTSU_MARGIN,
                PAPER_DIVIDER_BRIGHT_MIN,
                PAPER_DIVIDER_BRIGHT_MAX,
            ))
            bright = cv2.inRange(
                rectified, (bright_threshold,), (255,)
            )
            margin = max(4, int(round(PAPER_EDGE_MARGIN_MM)))
            usable_width = rect_width - margin * 2
            search_start = max(0, int(round(
                A4_HALF_Y_MM - PAPER_DIVIDER_SEARCH_MM
            )))
            search_end = min(rect_height - 1, int(round(
                A4_HALF_Y_MM + PAPER_DIVIDER_SEARCH_MM
            )))
            coverages = []
            for row_y in range(search_start, search_end + 1):
                row = bright[
                    row_y:row_y + 1,
                    margin:rect_width - margin,
                ]
                coverage = float(cv2.countNonZero(row)) / max(
                    1, usable_width
                )
                coverages.append(coverage)
            if not coverages:
                return result
            peak_index = max(
                range(len(coverages)),
                key=lambda index: coverages[index],
            )
            peak_coverage = coverages[peak_index]
            peak_y = search_start + peak_index
            band_width = max(
                6,
                int(round(
                    usable_width
                    * PAPER_DIVIDER_END_BAND_FRACTION
                )),
            )
            left_band = bright[
                peak_y:peak_y + 1,
                margin:margin + band_width,
            ]
            right_band = bright[
                peak_y:peak_y + 1,
                rect_width - margin - band_width:
                rect_width - margin,
            ]
            end_coverage = min(
                float(cv2.countNonZero(left_band)) / band_width,
                float(cv2.countNonZero(right_band)) / band_width,
            )
            peak_row = bright[
                peak_y, margin:rect_width - margin
            ]
            longest_gap = 0
            current_gap = 0
            for pixel_x in range(usable_width):
                if int(peak_row[pixel_x]) == 0:
                    current_gap += 1
                    longest_gap = max(longest_gap, current_gap)
                else:
                    current_gap = 0
            gap_fraction = float(longest_gap) / max(
                1, usable_width
            )
            top = peak_index
            bottom = peak_index
            while (
                top > 0
                and coverages[top - 1]
                >= PAPER_DIVIDER_EDGE_COVERAGE
            ):
                top -= 1
            while (
                bottom + 1 < len(coverages)
                and coverages[bottom + 1]
                >= PAPER_DIVIDER_EDGE_COVERAGE
            ):
                bottom += 1
            weights = coverages[top:bottom + 1]
            total_weight = sum(weights)
            if total_weight > EPSILON:
                center_index = sum(
                    (top + index) * weight
                    for index, weight in enumerate(weights)
                ) / total_weight
            else:
                center_index = float(peak_index)
            center_y = search_start + center_index
            width_mm = float(bottom - top + 1)
            result = {
                "valid": (
                    peak_coverage >= PAPER_DIVIDER_MIN_COVERAGE
                    and end_coverage
                    >= PAPER_DIVIDER_MIN_END_COVERAGE
                    and gap_fraction
                    <= PAPER_DIVIDER_MAX_GAP_FRACTION
                    and PAPER_DIVIDER_MIN_WIDTH_MM
                    <= width_mm
                    <= PAPER_DIVIDER_MAX_WIDTH_MM
                    and abs(center_y - A4_HALF_Y_MM)
                    <= PAPER_DIVIDER_MAX_OFFSET_MM
                ),
                "y_mm": center_y,
                "width_mm": width_mm,
                "coverage": peak_coverage,
                "end_coverage": end_coverage,
                "gap_fraction": gap_fraction,
                "continuity": 1.0 - gap_fraction,
                "threshold": bright_threshold,
            }
            del rectified
            del bright
            return result
        except Exception:
            return result

    def detect(self, gray):
        otsu_value, _ = cv2.threshold(
            gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU
        )
        adaptive_threshold = int(clamp(
            int(otsu_value) + PAPER_OTSU_OFFSET,
            PAPER_ADAPTIVE_MIN,
            PAPER_ADAPTIVE_MAX,
        ))
        thresholds = [adaptive_threshold]
        if adaptive_threshold != PAPER_DARK_MAX:
            thresholds.append(PAPER_DARK_MAX)

        frame_area = float(DETECT_WIDTH * DETECT_HEIGHT)
        best = None
        divider_cache = {}
        for dark_threshold in thresholds:
            _, mask = cv2.threshold(
                gray,
                dark_threshold,
                255,
                cv2.THRESH_BINARY_INV,
            )
            # Camera/display black bars and cables can touch the frame border.
            # Remove the outer band before closing so they cannot merge with A4.
            edge = PAPER_FRAME_EXCLUSION_PX
            cv2.rectangle(
                mask, (0, 0), (DETECT_WIDTH - 1, edge), (0,), -1
            )
            cv2.rectangle(
                mask,
                (0, DETECT_HEIGHT - 1 - edge),
                (DETECT_WIDTH - 1, DETECT_HEIGHT - 1),
                (0,),
                -1,
            )
            cv2.rectangle(
                mask, (0, 0), (edge, DETECT_HEIGHT - 1), (0,), -1
            )
            cv2.rectangle(
                mask,
                (DETECT_WIDTH - 1 - edge, 0),
                (DETECT_WIDTH - 1, DETECT_HEIGHT - 1),
                (0,),
                -1,
            )
            mask = cv2.morphologyEx(
                mask,
                cv2.MORPH_CLOSE,
                self.close_kernel,
                iterations=1,
            )
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            candidate_contours = [
                (contour, False, 1.0) for contour in contours
            ]
            components = []
            for component in contours:
                component_area = float(cv2.contourArea(component))
                component_fraction = component_area / frame_area
                if (
                    PAPER_PAIR_COMPONENT_MIN_FRACTION
                    <= component_fraction
                    <= PAPER_PAIR_COMPONENT_MAX_FRACTION
                ):
                    components.append((component_area, component))
            components.sort(key=lambda item: item[0], reverse=True)
            components = components[:PAPER_PAIR_MAX_COMPONENTS]
            for first_index in range(len(components)):
                first_area, first_contour = components[first_index]
                for second_index in range(
                    first_index + 1, len(components)
                ):
                    second_area, second_contour = components[second_index]
                    balance = min(first_area, second_area) / max(
                        first_area, second_area
                    )
                    if balance < PAPER_PAIR_MIN_BALANCE:
                        continue
                    combined = self.combined_hull(
                        first_contour, second_contour
                    )
                    combined_area = float(cv2.contourArea(combined))
                    if combined_area < 1.0:
                        continue
                    combined_fraction = combined_area / frame_area
                    dark_fill = (
                        first_area + second_area
                    ) / combined_area
                    if (
                        combined_fraction < PAPER_MIN_FRAME_FRACTION
                        or combined_fraction > PAPER_MAX_FRAME_FRACTION
                        or dark_fill < PAPER_PAIR_MIN_DARK_FILL
                    ):
                        continue
                    candidate_contours.append((
                        combined,
                        True,
                        min(1.0, dark_fill),
                    ))
            for contour, paired, dark_fill in candidate_contours:
                area = float(cv2.contourArea(contour))
                fraction = area / frame_area
                if (
                    fraction < PAPER_MIN_FRAME_FRACTION
                    or fraction > PAPER_MAX_FRAME_FRACTION
                ):
                    continue
                perimeter = float(cv2.arcLength(contour, True))
                if perimeter < 1.0:
                    continue
                approximation = cv2.approxPolyDP(
                    contour, 0.025 * perimeter, True
                )
                if len(approximation) != 4:
                    hull = cv2.convexHull(contour)
                    hull_perimeter = float(cv2.arcLength(hull, True))
                    approximation = cv2.approxPolyDP(
                        hull, 0.030 * hull_perimeter, True
                    )
                if len(approximation) != 4:
                    continue
                if not cv2.isContourConvex(approximation):
                    continue
                try:
                    image_quad = order_image_quad(
                        contour_points(approximation)
                    )
                except ValueError:
                    continue
                oriented_corners = orient_paper_quad(image_quad)
                sides = [
                    distance(
                        image_quad[index],
                        image_quad[(index + 1) % 4],
                    )
                    for index in range(4)
                ]
                short_side = min(
                    (sides[0] + sides[2]) * 0.5,
                    (sides[1] + sides[3]) * 0.5,
                )
                long_side = max(
                    (sides[0] + sides[2]) * 0.5,
                    (sides[1] + sides[3]) * 0.5,
                )
                if short_side < 40.0:
                    continue
                aspect = long_side / short_side
                if aspect < 1.12 or aspect > 1.82:
                    continue
                quad_area = polygon_area(image_quad)
                if quad_area < 1.0:
                    continue
                rectangularity = min(1.0, area / quad_area)
                divider_key = tuple(
                    (
                        int(round(point[0])),
                        int(round(point[1])),
                    )
                    for point in oriented_corners
                )
                divider = divider_cache.get(divider_key)
                if divider is None:
                    divider = self.divider_evidence(
                        gray, oriented_corners
                    )
                    divider_cache[divider_key] = divider
                if (
                    not paired
                    and fraction
                    < PAPER_SINGLE_MIN_FULL_FRAME_FRACTION
                    and not divider["valid"]
                ):
                    continue
                aspect_error = abs(
                    aspect - A4_HEIGHT_MM / A4_WIDTH_MM
                )
                score = (
                    fraction
                    + 0.25 * rectangularity
                    - 0.12 * aspect_error
                )
                if paired:
                    score += PAPER_PAIR_SCORE_BONUS * dark_fill
                if divider["valid"]:
                    score += PAPER_DIVIDER_SCORE_BONUS * (
                        0.75 + 0.25 * divider["coverage"]
                    )
                border_margin = PAPER_FRAME_EXCLUSION_PX + 2
                touched_sides = (
                    int(any(
                        point[0] <= border_margin
                        for point in image_quad
                    ))
                    + int(any(
                        point[0]
                        >= DETECT_WIDTH - 1 - border_margin
                        for point in image_quad
                    ))
                    + int(any(
                        point[1] <= border_margin
                        for point in image_quad
                    ))
                    + int(any(
                        point[1]
                        >= DETECT_HEIGHT - 1 - border_margin
                        for point in image_quad
                    ))
                )
                score -= (
                    touched_sides * PAPER_BORDER_TOUCH_PENALTY
                )
                if best is None or score > best[0]:
                    best = (
                        score,
                        oriented_corners,
                        area,
                        dark_threshold,
                        paired,
                        dark_fill,
                        divider,
                    )
        if best is None:
            return None
        return {
            "corners": best[1],
            "area_px": best[2],
            "dark_threshold": best[3],
            "paper_score": best[0],
            "paper_source": "PAIR" if best[4] else "SINGLE",
            "dark_fill": best[5],
            "divider_valid": best[6]["valid"],
            "divider_y_mm": best[6]["y_mm"],
            "divider_width_mm": best[6]["width_mm"],
            "divider_coverage": best[6]["coverage"],
            "divider_end_coverage": best[6]["end_coverage"],
            "divider_gap_fraction": best[6]["gap_fraction"],
            "divider_continuity": best[6]["continuity"],
        }


class FixedPieceMatcher:
    @staticmethod
    def pair_result(observation, template):
        if len(observation["polygon_mm"]) != len(template["polygon"]):
            return None
        fit = best_similarity_fit(
            template["polygon"], observation["polygon_mm"]
        )
        if fit is None:
            return None
        area_error = abs(
            observation["area_mm2"] - template["area_mm2"]
        ) / template["area_mm2"]
        if (
            fit["rms_mm"] > MAX_PAIR_RMS_MM
            or fit["scale"] < MIN_PAIR_SCALE
            or fit["scale"] > MAX_PAIR_SCALE
            or area_error > MAX_PAIR_AREA_ERROR
        ):
            return None
        cost = (
            fit["rms_mm"] * 2.0
            + abs(fit["scale"] - 1.0) * 28.0
            + area_error * 10.0
        )
        return {
            "cost": cost,
            "fit": fit,
            "area_error": area_error,
        }

    def match(self, observations, source_frame):
        if len(observations) < 4:
            return {
                "valid": False,
                "reason": "NEED_4_PIECES",
                "jobs": [],
            }
        pair_table = []
        for observation in observations:
            pair_table.append([
                self.pair_result(observation, template)
                for template in FIXED_TEMPLATES
            ])

        solutions = []

        def search(template_index, used, selected, total_cost):
            if template_index == len(FIXED_TEMPLATES):
                solutions.append((total_cost, list(selected)))
                return
            for observation_index in range(len(observations)):
                if observation_index in used:
                    continue
                pair = pair_table[observation_index][template_index]
                if pair is None:
                    continue
                used.append(observation_index)
                selected.append((observation_index, pair))
                search(
                    template_index + 1,
                    used,
                    selected,
                    total_cost + pair["cost"],
                )
                selected.pop()
                used.pop()

        search(0, [], [], 0.0)
        if not solutions:
            return {
                "valid": False,
                "reason": "SHAPE_MISMATCH",
                "jobs": [],
            }
        solutions.sort(key=lambda item: item[0])
        best_cost, best_selection = solutions[0]
        second_cost = solutions[1][0] if len(solutions) > 1 else None
        if best_cost > MAX_ASSIGNMENT_COST:
            return {
                "valid": False,
                "reason": "MATCH_COST",
                "jobs": [],
            }
        if (
            second_cost is not None
            and second_cost - best_cost < MIN_ASSIGNMENT_MARGIN
        ):
            return {
                "valid": False,
                "reason": "AMBIGUOUS",
                "jobs": [],
            }

        jobs_by_piece = {}
        confidence = int(clamp(1000.0 - best_cost * 24.0, 0.0, 1000.0))
        for piece_id, selected in enumerate(best_selection):
            observation_index, pair = selected
            observation = observations[observation_index]
            template = FIXED_TEMPLATES[piece_id]
            fit = pair["fit"]
            pick_mm = apply_similarity(template["safe_point"], fit)
            place_mm = (
                TARGET_X_MM + template["safe_point"][0],
                TARGET_Y_MM + template["safe_point"][1],
            )
            pair_confidence = int(clamp(
                1000.0 - pair["cost"] * 45.0, 0.0, 1000.0
            ))
            observation["piece_id"] = piece_id
            observation["pick_mm"] = pick_mm
            observation["fit"] = fit
            jobs_by_piece[piece_id] = {
                "piece_id": piece_id,
                "pick_mm": pick_mm,
                "place_mm": place_mm,
                "rotation_deg": normalize_angle_degrees(-fit["angle_deg"]),
                "clearance_mm": template["clearance_mm"],
                "confidence": min(confidence, pair_confidence),
                "flags": 0x0001,
            }

        jobs = []
        for job_id, piece_id in enumerate(JOB_ORDER):
            job = dict(jobs_by_piece[piece_id])
            job["job_id"] = job_id
            jobs.append(job)
        return {
            "valid": True,
            "reason": "OK",
            "jobs": jobs,
            "confidence": min(job["confidence"] for job in jobs),
            "source_frame": int(source_frame) & 0xFFFFFFFF,
            "cost": best_cost,
        }


class WhitePieceDetector:
    def __init__(self):
        self.matcher = FixedPieceMatcher()
        self.small_kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT, (3, 3)
        )
        self.source_mask = np.zeros(
            (RECTIFIED_HEIGHT, RECTIFIED_WIDTH), dtype=NP_UINT8
        )
        margin = int(PAPER_EDGE_MARGIN_MM * PIXELS_PER_MM)
        cv2.rectangle(
            self.source_mask,
            (margin, margin),
            (RECTIFIED_WIDTH - 1 - margin, RECTIFIED_HEIGHT - 1 - margin),
            (255,),
            -1,
        )

    def contour_to_observation(self, contour):
        hull = cv2.convexHull(contour)
        perimeter = float(cv2.arcLength(hull, True))
        if perimeter < 1.0:
            return None
        best = None
        for ratio in POLYGON_APPROX_RATIOS:
            approximation = cv2.approxPolyDP(
                hull, perimeter * ratio, True
            )
            if len(approximation) < 3 or len(approximation) > 4:
                continue
            polygon_px = contour_points(approximation)
            polygon_mm = ensure_clockwise([
                (
                    point[0] / PIXELS_PER_MM,
                    point[1] / PIXELS_PER_MM,
                )
                for point in polygon_px
            ])
            area_mm2 = polygon_area(polygon_mm)
            if (
                area_mm2 < MIN_PIECE_AREA_MM2
                or area_mm2 > MAX_PIECE_AREA_MM2
            ):
                continue
            local_cost = None
            for template in FIXED_TEMPLATES:
                pair = self.matcher.pair_result(
                    {
                        "polygon_mm": polygon_mm,
                        "area_mm2": area_mm2,
                    },
                    template,
                )
                if pair is not None and (
                    local_cost is None or pair["cost"] < local_cost
                ):
                    local_cost = pair["cost"]
            if local_cost is None:
                continue
            observation = {
                "polygon_px": polygon_px,
                "polygon_mm": polygon_mm,
                "area_mm2": area_mm2,
                "center_mm": polygon_centroid(polygon_mm),
                "piece_id": None,
            }
            if best is None or local_cost < best[0]:
                best = (local_cost, observation)
        return None if best is None else best[1]

    @staticmethod
    def contour_to_fixed_profile(contour, template, contour_area_mm2):
        hull = cv2.convexHull(contour)
        perimeter = float(cv2.arcLength(hull, True))
        if perimeter < 1.0:
            return None
        best = None
        required_vertices = len(template["polygon"])
        for ratio in POLYGON_APPROX_RATIOS:
            approximation = cv2.approxPolyDP(
                hull, perimeter * ratio, True
            )
            if len(approximation) != required_vertices:
                continue
            polygon_px = contour_points(approximation)
            polygon_mm = ensure_clockwise([
                (
                    point[0] / PIXELS_PER_MM,
                    point[1] / PIXELS_PER_MM,
                )
                for point in polygon_px
            ])
            signature_error = edge_signature_error(
                template["polygon"], polygon_mm
            )
            candidate = (
                signature_error,
                ratio,
                {
                    "polygon_px": polygon_px,
                    "polygon_mm": polygon_mm,
                    "area_mm2": contour_area_mm2,
                    "center_mm": polygon_centroid(polygon_mm),
                    "piece_id": template["piece_id"],
                    "edge_signature_error": signature_error,
                },
            )
            if best is None or candidate[:2] < best[:2]:
                best = candidate
        return None if best is None else best[2]

    def match_fixed_profile(self, ranked, source_frame):
        if len(ranked) < 4:
            return None
        selected = ranked[:4]
        observed_areas = [
            area_px / (PIXELS_PER_MM ** 2)
            for area_px, _ in selected
        ]
        observed_total = sum(observed_areas)
        expected_areas = [
            FIXED_TEMPLATES[piece_id]["area_mm2"]
            for piece_id in FIXED_AREA_ORDER
        ]
        expected_total = sum(expected_areas)
        if observed_total <= EPSILON or expected_total <= EPSILON:
            return None
        total_scale = math.sqrt(observed_total / expected_total)
        if (
            total_scale < FIXED_TOTAL_SCALE_MIN
            or total_scale > FIXED_TOTAL_SCALE_MAX
        ):
            return None
        area_fraction_error = max(
            abs(
                observed_areas[index] / observed_total
                - expected_areas[index] / expected_total
            )
            for index in range(4)
        )
        if area_fraction_error > FIXED_AREA_FRACTION_MAX_ERROR:
            return None

        observations = []
        jobs_by_piece = {}
        maximum_edge_error = 0.0
        for index, piece_id in enumerate(FIXED_AREA_ORDER):
            area_px, contour = selected[index]
            template = FIXED_TEMPLATES[piece_id]
            observation = self.contour_to_fixed_profile(
                contour,
                template,
                area_px / (PIXELS_PER_MM ** 2),
            )
            if observation is None:
                return None
            signature_error = observation["edge_signature_error"]
            if signature_error > FIXED_EDGE_SIGNATURE_MAX_ERROR:
                return None
            maximum_edge_error = max(
                maximum_edge_error, signature_error
            )
            # Pick and place must reference the same material point.
            fit = best_similarity_fit(
                template["polygon"], observation["polygon_mm"]
            )
            if (
                fit is None
                or fit["rms_mm"] > MAX_PAIR_RMS_MM
                or fit["scale"] < MIN_PAIR_SCALE
                or fit["scale"] > MAX_PAIR_SCALE
            ):
                return None
            pick_mm = apply_similarity(template["safe_point"], fit)
            observed_clearance = polygon_clearance(
                pick_mm, observation["polygon_mm"]
            )
            observation["pick_mm"] = pick_mm
            observation["rotation_deg"] = normalize_angle_degrees(
                -fit["angle_deg"]
            )
            observations.append(observation)
            jobs_by_piece[piece_id] = {
                "piece_id": piece_id,
                "pick_mm": pick_mm,
                "place_mm": (
                    TARGET_X_MM + template["safe_point"][0],
                    TARGET_Y_MM + template["safe_point"][1],
                ),
                "rotation_deg": observation["rotation_deg"],
                "clearance_mm": min(
                    template["clearance_mm"], observed_clearance
                ),
                "flags": 0x0001,
            }

        confidence = int(clamp(
            1000.0
            - area_fraction_error * 4000.0
            - maximum_edge_error * 2200.0
            - abs(total_scale - 1.0) * 800.0,
            0.0,
            1000.0,
        ))
        jobs = []
        for job_id, piece_id in enumerate(JOB_ORDER):
            job = dict(jobs_by_piece[piece_id])
            job["job_id"] = job_id
            job["confidence"] = confidence
            jobs.append(job)
        return {
            "valid": True,
            "reason": "OK_FIXED_PROFILE",
            "jobs": jobs,
            "observations": observations,
            "confidence": confidence,
            "source_frame": int(source_frame) & 0xFFFFFFFF,
            "cost": (
                area_fraction_error * 100.0
                + maximum_edge_error * 100.0
            ),
            "match_profile": "AREA_EDGE",
            "fixed_total_scale": total_scale,
            "fixed_area_fraction_error": area_fraction_error,
            "fixed_edge_signature_error": maximum_edge_error,
        }

    def detect(
        self,
        rectified,
        source_frame,
        divider_y_mm=None,
        divider_width_mm=0.0,
    ):
        gray = cv2.cvtColor(rectified, cv2.COLOR_BGR2GRAY)
        otsu_value, _ = cv2.threshold(
            gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU
        )
        white_threshold = int(clamp(
            int(otsu_value) + WHITE_OTSU_MARGIN,
            WHITE_GRAY_MIN,
            WHITE_GRAY_MAX,
        ))
        white_mask = cv2.inRange(
            gray, (white_threshold,), (255,)
        )
        white_mask = cv2.bitwise_and(
            white_mask, self.source_mask
        )
        if divider_y_mm is None:
            source_limit_mm = A4_HALF_Y_MM - HALF_LINE_MARGIN_MM
        else:
            source_limit_mm = (
                divider_y_mm
                - divider_width_mm * 0.5
                - DIVIDER_PIECE_GAP_MM
            )
        upper_limit = int(clamp(
            source_limit_mm * PIXELS_PER_MM,
            0,
            RECTIFIED_HEIGHT - 1,
        ))
        cv2.rectangle(
            white_mask,
            (0, upper_limit + 1),
            (RECTIFIED_WIDTH - 1, RECTIFIED_HEIGHT - 1),
            (0,),
            -1,
        )
        white_mask = cv2.morphologyEx(
            white_mask,
            cv2.MORPH_CLOSE,
            self.small_kernel,
            iterations=1,
        )
        white_mask = cv2.morphologyEx(
            white_mask,
            cv2.MORPH_OPEN,
            self.small_kernel,
            iterations=1,
        )
        contours, _ = cv2.findContours(
            white_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        ranked = []
        minimum_area_px = MIN_PIECE_AREA_MM2 * PIXELS_PER_MM ** 2
        maximum_area_px = MAX_PIECE_AREA_MM2 * PIXELS_PER_MM ** 2
        for contour in contours:
            area_px = float(cv2.contourArea(contour))
            if minimum_area_px <= area_px <= maximum_area_px:
                ranked.append((area_px, contour))
        ranked.sort(key=lambda item: item[0], reverse=True)
        observations = []
        for _, contour in ranked[:MAX_PIECE_CANDIDATES]:
            observation = self.contour_to_observation(contour)
            if observation is not None:
                observations.append(observation)
        result = self.matcher.match(observations, source_frame)
        if not result.get("valid", False):
            fixed_result = self.match_fixed_profile(ranked, source_frame)
            if fixed_result is not None:
                result = fixed_result
                observations = fixed_result["observations"]
            elif len(ranked) >= 4:
                result = dict(result)
                result["reason"] = "MIRROR_OR_SHAPE_MISMATCH"
        result["source_limit_mm"] = source_limit_mm
        result["observations"] = observations
        result["white_threshold"] = white_threshold
        result["raw_count"] = len(ranked)
        return result


class PuzzleVision:
    def __init__(self):
        self.paper_detector = BlackPaperDetector()
        self.piece_detector = WhitePieceDetector()
        self.paper_corners = None
        self.mapper = None
        self.last_paper_frame = -PAPER_HOLD_FRAMES - 1
        self.last_paper_detect_ms = 0
        self.last_paper_ms = ticks_ms() - PAPER_HOLD_MS - 1
        self.paper_metadata = {}
        self.paper_expired = False
        self.pending_paper_corners = None
        self.pending_paper_count = 0
        self.pending_paper_required = (
            PAPER_LARGE_JUMP_CONFIRMATIONS
        )
        self.paper_update_pending = False
        self.paper_transition_completed = False
        self.last_result = None

    @staticmethod
    def smooth_corners(previous, current):
        maximum_jump = max(
            distance(previous[index], current[index])
            for index in range(4)
        )
        if maximum_jump > PAPER_MAX_SMOOTH_JUMP_PX:
            return list(previous)
        return [
            (
                previous[index][0] * (1.0 - PAPER_SMOOTH_ALPHA)
                + current[index][0] * PAPER_SMOOTH_ALPHA,
                previous[index][1] * (1.0 - PAPER_SMOOTH_ALPHA)
                + current[index][1] * PAPER_SMOOTH_ALPHA,
            )
            for index in range(4)
        ]

    @staticmethod
    def maximum_corner_jump(first, second):
        return max(
            distance(first[index], second[index])
            for index in range(4)
        )

    def accept_paper_detection(self, corners):
        if self.paper_corners is None:
            self.pending_paper_corners = None
            self.pending_paper_count = 0
            return list(corners)

        jump = self.maximum_corner_jump(self.paper_corners, corners)
        if jump <= PAPER_MAX_SMOOTH_JUMP_PX:
            self.paper_update_pending = False
            self.pending_paper_corners = None
            self.pending_paper_count = 0
            return self.smooth_corners(self.paper_corners, corners)

        corner_jumps = [
            distance(self.paper_corners[index], corners[index])
            for index in range(4)
        ]
        quiet_corner_count = sum(
            jump_value <= PAPER_MAX_SMOOTH_JUMP_PX * 0.5
            for jump_value in corner_jumps
        )
        required_confirmations = (
            PAPER_INCOHERENT_JUMP_CONFIRMATIONS
            if quiet_corner_count >= 2
            else PAPER_LARGE_JUMP_CONFIRMATIONS
        )
        if (
            self.pending_paper_corners is not None
            and self.maximum_corner_jump(
                self.pending_paper_corners, corners
            ) <= PAPER_LARGE_JUMP_MATCH_PX
        ):
            self.pending_paper_count += 1
            self.pending_paper_required = max(
                self.pending_paper_required,
                required_confirmations,
            )
        else:
            self.pending_paper_corners = list(corners)
            self.pending_paper_count = 1
            self.pending_paper_required = required_confirmations

        if self.pending_paper_count < self.pending_paper_required:
            return None
        self.pending_paper_corners = None
        self.pending_paper_count = 0
        return list(corners)

    def update_paper(self, frame_array, frame_number):
        if MANUAL_PAPER_CORNERS is not None:
            corners = [
                (float(point[0]), float(point[1]))
                for point in MANUAL_PAPER_CORNERS
            ]
            if self.paper_corners != corners:
                self.paper_corners = corners
                self.mapper = PaperMapper(corners)
                self.paper_metadata = {
                    "paper_score": 1.0,
                    "paper_source": "MANUAL",
                    "divider_valid": False,
                }
            self.last_paper_ms = ticks_ms()
            self.paper_expired = False
            self.last_paper_frame = frame_number
            return True

        now_ms = ticks_ms()
        should_detect = (
            self.mapper is None
            or frame_number % PAPER_DETECT_INTERVAL == 0
            or ticks_diff(now_ms, self.last_paper_detect_ms)
            >= PAPER_DETECT_INTERVAL_MS
        )
        if should_detect:
            self.last_paper_detect_ms = now_ms
            gray = cv2.cvtColor(frame_array, cv2.COLOR_BGR2GRAY)
            detection = self.paper_detector.detect(gray)
            if detection is not None:
                corners = self.accept_paper_detection(
                    detection["corners"]
                )
                if corners is not None:
                    self.paper_transition_completed = (
                        self.paper_update_pending or self.paper_expired
                    )
                    self.paper_update_pending = False
                    self.paper_corners = corners
                    self.paper_metadata = dict(detection)
                    self.paper_metadata.pop("corners", None)
                    self.paper_expired = False
                    self.mapper = PaperMapper(corners)
                    self.last_paper_frame = frame_number
                    self.last_paper_ms = now_ms
                else:
                    self.paper_update_pending = True
        paper_valid = (
            self.mapper is not None
            and frame_number - self.last_paper_frame <= PAPER_HOLD_FRAMES
            and ticks_diff(now_ms, self.last_paper_ms) <= PAPER_HOLD_MS
        )
        if not paper_valid:
            self.paper_expired = True
        return paper_valid

    def process(self, frame_array, frame_number):
        if not self.update_paper(frame_array, frame_number):
            return {
                "valid": False,
                "reason": "NO_A4",
                "paper_valid": False,
                "observations": [],
                "jobs": [],
                "plan_changed": True,
                "plan_provisional": True,
                "solver_state": "NO_A4",
                "paper_expired": True,
            }
        if (
            self.paper_update_pending
            and self.pending_paper_count
            >= PAPER_PENDING_HOLD_CONFIRMATIONS
            and self.last_result is not None
        ):
            result = dict(self.last_result)
            result["source_frame"] = int(frame_number) & 0xFFFFFFFF
            result["observation_held"] = True
            result["paper_transition_held"] = True
            result["plan_provisional"] = True
            if "solver_state" in result:
                result["solver_state"] = "PAPER_HOLD"
            return result
        if (
            self.paper_transition_completed
            and hasattr(self.piece_detector, "reset_tracking")
        ):
            self.piece_detector.reset_tracking()
        rectified = cv2.warpPerspective(
            frame_array,
            self.mapper.cv_image_to_rect,
            (RECTIFIED_WIDTH, RECTIFIED_HEIGHT),
            flags=cv2.INTER_LINEAR,
        )
        divider_valid = self.paper_metadata.get(
            "divider_valid", False
        )
        result = self.piece_detector.detect(
            rectified,
            frame_number,
            self.paper_metadata.get("divider_y_mm")
            if divider_valid else None,
            self.paper_metadata.get("divider_width_mm", 0.0),
        )
        result["paper_valid"] = True
        result["paper_corners"] = list(self.paper_corners)
        result["mapper"] = self.mapper
        result["paper_transition_held"] = False
        result["paper_transition_completed"] = (
            self.paper_transition_completed
        )
        if self.paper_transition_completed:
            result["plan_changed"] = True
        result.update(self.paper_metadata)
        result["paper_expired"] = False
        result["divider_line_y_mm"] = result.get(
            "divider_y_mm", A4_HALF_Y_MM
        )
        self.paper_transition_completed = False
        self.last_result = dict(result)
        del rectified
        return result


class PlanStability:
    def __init__(self):
        self.last_jobs = None
        self.count = 0

    @staticmethod
    def jobs_close(first, second):
        if first is None or len(first) != len(second):
            return False
        first_by_piece = {job["piece_id"]: job for job in first}
        second_by_piece = {job["piece_id"]: job for job in second}
        if set(first_by_piece) != set(second_by_piece):
            return False
        for piece_id in first_by_piece:
            first_job = first_by_piece[piece_id]
            second_job = second_by_piece[piece_id]
            if (
                distance(first_job["pick_mm"], second_job["pick_mm"])
                > STABLE_POSITION_MM
                or distance(
                    first_job["place_mm"], second_job["place_mm"]
                ) > STABLE_POSITION_MM
                or angle_error_degrees(
                    first_job["rotation_deg"],
                    second_job["rotation_deg"],
                ) > STABLE_ANGLE_DEG
            ):
                return False
        return True

    def update(self, detection):
        if not detection.get("valid", False):
            self.last_jobs = None
            self.count = 0
            return {"ready": False, "count": 0, "jobs": []}
        jobs = detection["jobs"]
        if self.jobs_close(self.last_jobs, jobs):
            self.count += 1
        else:
            self.count = 1
        self.last_jobs = jobs
        return {
            "ready": self.count >= STABLE_REQUIRED_FRAMES,
            "count": self.count,
            "jobs": jobs,
        }


class BasicFixedPuzzleSolver:
    """Stable public API for the fixed-pieces basic task."""

    MODE_ID = PUZZLE_MODE_BASIC_FIXED
    MODE_NAME = "BASIC_FIXED"

    def __init__(self):
        self.vision = PuzzleVision()
        self.stability = PlanStability()
        self.cached_plan = None

    def reset(self):
        self.vision = PuzzleVision()
        self.stability = PlanStability()
        self.cached_plan = None

    @staticmethod
    def copy_job(job):
        copied = dict(job)
        copied["pick_mm"] = tuple(job["pick_mm"])
        copied["place_mm"] = tuple(job["place_mm"])
        return copied

    def cache_stable_plan(self, detection, stability):
        if self.cached_plan is not None or not stability["ready"]:
            return
        self.cached_plan = {
            "mode_id": self.MODE_ID,
            "mode_name": self.MODE_NAME,
            "source_frame": detection.get("source_frame", 0),
            "confidence": detection.get("confidence", 0),
            "cost": detection.get("cost", 0.0),
            "jobs": [
                self.copy_job(job) for job in stability["jobs"]
            ],
        }

    def process(self, frame_array, frame_number):
        detection = self.vision.process(frame_array, frame_number)
        if (
            not detection.get("paper_valid", False)
            or detection.get("plan_provisional", False)
        ):
            self.cached_plan = None
            stability = self.stability.update({"valid": False})
            return detection, stability
        if detection.get("plan_changed", False):
            self.cached_plan = None
            self.stability.update({"valid": False})
        stability = self.stability.update(detection)
        self.cache_stable_plan(detection, stability)
        return detection, stability

    def plan_ready(self):
        return self.cached_plan is not None

    def get_cached_plan(self):
        if self.cached_plan is None:
            return None
        return {
            "mode_id": self.cached_plan["mode_id"],
            "mode_name": self.cached_plan["mode_name"],
            "source_frame": self.cached_plan["source_frame"],
            "confidence": self.cached_plan["confidence"],
            "cost": self.cached_plan["cost"],
            "jobs": [
                self.copy_job(job)
                for job in self.cached_plan["jobs"]
            ],
        }


# K230 application
# ---------------------------------------------------------------------------

COLOR_PAPER = (255, 0, 255, 0)
COLOR_HALF = (255, 255, 80, 80)
COLOR_TARGET = (255, 0, 255, 255)
COLOR_TEXT = (255, 255, 255, 255)
COLOR_ERROR = (255, 255, 64, 64)
PIECE_COLORS = (
    (255, 255, 220, 0),
    (255, 0, 220, 255),
    (255, 255, 64, 255),
    (255, 64, 255, 64),
)


class FixedPuzzleApp:
    def __init__(self):
        self.sensor = None
        self.osd = None
        self.display_initialized = False
        self.media_initialized = False
        self.solver = BasicFixedPuzzleSolver()
        self.frame_number = 0
        self.last_osd_ms = 0
        self.last_status_ms = 0
        self.fps = 0
        self.fps_count = 0
        self.fps_started_ms = ticks_ms()
        # Display.to_ide already sends the composited LCD/OSD image.  Sending
        # the RGB888 detector frame as well replaces that image in the IDE and
        # falls back to slow CPU JPEG encoding on K230.
        self.ide_preview_enabled = (
            FORCE_IDE_PREVIEW and not DISPLAY_TO_IDE
        )
        self.frame_error_count = 0

    def init_camera(self):
        self.sensor = Sensor(
            width=CAMERA_WIDTH,
            height=CAMERA_HEIGHT,
            fps=CAMERA_FPS,
        )
        self.sensor.reset()
        self.sensor.set_framesize(
            width=DISPLAY_WIDTH,
            height=DISPLAY_HEIGHT,
            chn=VIDEO_CHANNEL,
        )
        self.sensor.set_pixformat(
            Sensor.YUV420SP, chn=VIDEO_CHANNEL
        )
        self.sensor.set_framesize(
            width=DETECT_WIDTH,
            height=DETECT_HEIGHT,
            chn=DETECT_CHANNEL,
        )
        self.sensor.set_pixformat(
            Sensor.RGB888, chn=DETECT_CHANNEL
        )
        bind_info = self.sensor.bind_info(
            x=0, y=0, chn=VIDEO_CHANNEL
        )
        Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)
        try:
            Display.init(
                Display.ST7701,
                width=DISPLAY_WIDTH,
                height=DISPLAY_HEIGHT,
                osd_num=1,
                to_ide=DISPLAY_TO_IDE,
                quality=DISPLAY_IDE_QUALITY,
            )
        except TypeError:
            # Older CanMV firmware does not expose the JPEG quality argument.
            Display.init(
                Display.ST7701,
                width=DISPLAY_WIDTH,
                height=DISPLAY_HEIGHT,
                osd_num=1,
                to_ide=DISPLAY_TO_IDE,
            )
        self.display_initialized = True
        self.osd = image.Image(
            DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888
        )
        MediaManager.init()
        self.media_initialized = True
        self.sensor.run()
        time.sleep_ms(500)
        self.osd.clear()
        self.osd.draw_string_advanced(
            8,
            8,
            20,
            "{} STARTING LCD+IDE".format(BUILD_NAME),
            color=COLOR_TEXT,
        )
        Display.show_image(
            self.osd,
            0,
            0,
            Display.LAYER_OSD3,
        )

    def push_ide_preview(self, frame, detection):
        if (
            not self.ide_preview_enabled
            or self.frame_number % IDE_PREVIEW_INTERVAL_FRAMES != 0
        ):
            return
        try:
            try:
                frame.draw_string_advanced(
                    6,
                    6,
                    14,
                    "{} {} FPS={}".format(
                        BUILD_NAME,
                        detection.get("reason", "-"),
                        self.fps,
                    ),
                    color=(80, 255, 80),
                )
            except Exception:
                pass
            frame.compress_for_ide()
        except Exception as error:
            self.ide_preview_enabled = False
            print("[IDE] explicit preview disabled:", error)

    def show_frame_error(self, error):
        self.osd.clear()
        self.osd.draw_string_advanced(
            8,
            8,
            20,
            "{} FRAME ERROR {}".format(
                BUILD_NAME,
                self.frame_error_count,
            ),
            color=COLOR_ERROR,
        )
        self.osd.draw_string_advanced(
            8,
            36,
            14,
            str(error)[:72],
            color=COLOR_TEXT,
        )
        Display.show_image(
            self.osd,
            0,
            0,
            Display.LAYER_OSD3,
        )

    @staticmethod
    def display_point(image_point):
        return (
            int(round(image_point[0] * DISPLAY_WIDTH / DETECT_WIDTH)),
            int(round(image_point[1] * DISPLAY_HEIGHT / DETECT_HEIGHT)),
        )

    def draw_image_polygon(self, polygon, color, thickness=2):
        if polygon is None or len(polygon) < 2:
            return
        for index in range(len(polygon)):
            first = self.display_point(polygon[index])
            second = self.display_point(
                polygon[(index + 1) % len(polygon)]
            )
            self.osd.draw_line(
                first[0], first[1], second[0], second[1],
                color=color, thickness=thickness
            )

    def draw_paper_polygon(self, polygon_mm, mapper, color, thickness=2):
        points = [mapper.paper_to_image(point) for point in polygon_mm]
        self.draw_image_polygon(points, color, thickness)

    def draw_text(self, x_value, y_value, size, text, color):
        self.osd.draw_string_advanced(
            x_value, y_value, size, text, color=color
        )

    def draw_overlay(self, detection, stability):
        self.osd.clear()
        mapper = detection.get("mapper")
        if mapper is not None:
            self.draw_image_polygon(
                detection.get("paper_corners"), COLOR_PAPER, 2
            )
            line_y_mm = detection.get(
                "divider_line_y_mm", A4_HALF_Y_MM
            )
            half_start = mapper.paper_to_image((0.0, line_y_mm))
            half_end = mapper.paper_to_image((A4_WIDTH_MM, line_y_mm))
            start = self.display_point(half_start)
            end = self.display_point(half_end)
            self.osd.draw_line(
                start[0], start[1], end[0], end[1],
                color=COLOR_HALF, thickness=3
            )
            if detection.get("valid", False):
                for template in FIXED_TEMPLATES:
                    target_polygon = [
                        (
                            TARGET_X_MM + point[0],
                            TARGET_Y_MM + point[1],
                        )
                        for point in template["polygon"]
                    ]
                    self.draw_paper_polygon(
                        target_polygon, mapper, COLOR_TARGET, 1
                    )
                    target_label_mm = (
                        TARGET_X_MM + template["safe_point"][0],
                        TARGET_Y_MM + template["safe_point"][1],
                    )
                    target_label_image = mapper.paper_to_image(
                        target_label_mm
                    )
                    target_label_display = self.display_point(
                        target_label_image
                    )
                    self.draw_text(
                        target_label_display[0] - 8,
                        target_label_display[1] - 8,
                        18,
                        "P{}".format(template["piece_id"]),
                        PIECE_COLORS[template["piece_id"]],
                    )
            for observation in detection.get("observations", []):
                piece_id = observation.get("piece_id")
                color = (
                    PIECE_COLORS[piece_id]
                    if piece_id is not None else COLOR_ERROR
                )
                self.draw_paper_polygon(
                    observation["polygon_mm"], mapper, color, 2
                )
                center_image = mapper.paper_to_image(
                    observation["center_mm"]
                )
                center_display = self.display_point(center_image)
                label = (
                    "P{}".format(piece_id)
                    if piece_id is not None else "?"
                )
                self.draw_text(
                    center_display[0] - 8,
                    center_display[1] - 8,
                    18,
                    label,
                    color,
                )

        ready_text = (
            "READY" if stability["ready"]
            else "{}/{}".format(
                stability["count"], STABLE_REQUIRED_FRAMES
            )
        )
        reason = detection.get("reason", "NO_A4")
        color = COLOR_TEXT if stability["ready"] else COLOR_ERROR
        self.draw_text(
            8, 8, 18,
            "{} {} {}".format(BUILD_NAME, reason, ready_text),
            color,
        )
        self.draw_text(
            8, 30, 16,
            "A4={} L={} WHITE={}/4 T={} FPS={}".format(
                1 if detection.get("paper_valid", False) else 0,
                1 if detection.get("divider_valid", False) else 0,
                len(detection.get("observations", [])),
                detection.get("white_threshold", 0),
                self.fps,
            ),
            COLOR_TEXT,
        )
        Display.show_image(self.osd, 0, 0, Display.LAYER_OSD3)

    def update_fps(self):
        self.fps_count += 1
        now_ms = ticks_ms()
        elapsed = ticks_diff(now_ms, self.fps_started_ms)
        if elapsed >= 1000:
            self.fps = int(self.fps_count * 1000 / max(1, elapsed))
            self.fps_count = 0
            self.fps_started_ms = now_ms

    def print_status(self, detection, stability, now_ms):
        if ticks_diff(now_ms, self.last_status_ms) < STATUS_PRINT_MS:
            return
        self.last_status_ms = now_ms
        print(
            "[VISION] valid={} reason={} a4={} pieces={} stable={}/{} "
            "threshold={} confidence={} source={} line={}".format(
                detection.get("valid", False),
                detection.get("reason", "-"),
                detection.get("paper_valid", False),
                len(detection.get("observations", [])),
                stability["count"],
                STABLE_REQUIRED_FRAMES,
                detection.get("white_threshold", 0),
                detection.get("confidence", 0),
                detection.get("paper_source", "-"),
                detection.get("divider_valid", False),
            )
        )
        if stability["ready"]:
            for job in stability["jobs"]:
                print(
                    "[JOB] id={} piece={} pick=({:.1f},{:.1f}) "
                    "place=({:.1f},{:.1f}) rotate={:.1f}".format(
                        job["job_id"],
                        job["piece_id"],
                        job["pick_mm"][0],
                        job["pick_mm"][1],
                        job["place_mm"][0],
                        job["place_mm"][1],
                        job["rotation_deg"],
                    )
                )

    def run(self):
        try:
            self.init_camera()
            print("[READY] {} vision-only mode".format(BUILD_NAME))
            while True:
                os.exitpoint()
                frame = None
                frame_array = None
                try:
                    frame = self.sensor.snapshot(chn=DETECT_CHANNEL)
                    frame_array = frame.to_numpy_ref()
                    detection, stability = self.solver.process(
                        frame_array, self.frame_number
                    )
                    now_ms = ticks_ms()
                    self.update_fps()
                    if (
                        ticks_diff(now_ms, self.last_osd_ms)
                        >= OSD_REFRESH_MS
                    ):
                        self.draw_overlay(detection, stability)
                        self.last_osd_ms = now_ms
                    self.push_ide_preview(frame, detection)
                    self.print_status(
                        detection, stability, now_ms
                    )
                    self.frame_error_count = 0
                except Exception as error:
                    self.frame_error_count += 1
                    print(
                        "[FRAME ERROR {}] {}".format(
                            self.frame_error_count,
                            error,
                        )
                    )
                    self.show_frame_error(error)
                    gc.collect()
                    time.sleep_ms(80)
                finally:
                    if frame_array is not None:
                        del frame_array
                    if frame is not None:
                        del frame
                self.frame_number = (
                    self.frame_number + 1
                ) & 0xFFFFFFFF
                if self.frame_number % GC_INTERVAL_FRAMES == 0:
                    gc.collect()
        finally:
            if self.sensor is not None:
                try:
                    self.sensor.stop()
                except Exception:
                    pass
            if self.display_initialized:
                try:
                    Display.deinit()
                except Exception:
                    pass
            if self.media_initialized:
                try:
                    time.sleep_ms(100)
                    MediaManager.deinit()
                except Exception:
                    pass
            print("[INFO] resources released")


# ---------------------------------------------------------------------------
# Desktop self-test
# ---------------------------------------------------------------------------

def transform_polygon(polygon, angle_deg, offset_x, offset_y):
    angle = math.radians(angle_deg)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    return [
        (
            cosine * point[0] - sine * point[1] + offset_x,
            sine * point[0] + cosine * point[1] + offset_y,
        )
        for point in polygon
    ]


def move_polygon_about_pick(polygon, pick_mm, place_mm, rotation_deg):
    angle = math.radians(rotation_deg)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    moved = []
    for point in polygon:
        local_x = point[0] - pick_mm[0]
        local_y = point[1] - pick_mm[1]
        moved.append((
            cosine * local_x - sine * local_y + place_mm[0],
            sine * local_x + cosine * local_y + place_mm[1],
        ))
    return moved


def polygon_vertex_set_error(first, second):
    return max(
        max(min(distance(point, target) for target in second)
            for point in first),
        max(min(distance(target, point) for point in first)
            for target in second),
    )


def assert_job_reaches_target(job, observed_polygon, tolerance_mm):
    template = FIXED_TEMPLATES[job["piece_id"]]
    actual = move_polygon_about_pick(
        observed_polygon,
        job["pick_mm"],
        job["place_mm"],
        job["rotation_deg"],
    )
    target = [
        (TARGET_X_MM + point[0], TARGET_Y_MM + point[1])
        for point in template["polygon"]
    ]
    assert polygon_vertex_set_error(actual, target) < tolerance_mm


def run_self_test():
    total_area = sum(
        template["area_mm2"] for template in FIXED_TEMPLATES
    )
    assert abs(total_area - TARGET_WIDTH_MM * TARGET_HEIGHT_MM) < 1e-6

    observations = []
    test_angles = (37.0, -62.0, 118.0, -135.0)
    test_offsets = ((42.0, 33.0), (155.0, 36.0),
                    (72.0, 92.0), (160.0, 105.0))
    for piece_id in (2, 0, 3, 1):
        template = FIXED_TEMPLATES[piece_id]
        polygon = transform_polygon(
            template["polygon"],
            test_angles[piece_id],
            test_offsets[piece_id][0],
            test_offsets[piece_id][1],
        )
        observations.append({
            "polygon_mm": ensure_clockwise(polygon),
            "polygon_px": [],
            "area_mm2": polygon_area(polygon),
            "center_mm": polygon_centroid(polygon),
            "piece_id": None,
        })
    result = FixedPieceMatcher().match(observations, 123)
    assert result["valid"], result
    assert [job["piece_id"] for job in result["jobs"]] == list(JOB_ORDER)
    for job in result["jobs"]:
        expected = normalize_angle_degrees(-test_angles[job["piece_id"]])
        assert angle_error_degrees(job["rotation_deg"], expected) < 1e-5
        observation = next(
            item for item in observations
            if item["piece_id"] == job["piece_id"]
        )
        assert_job_reaches_target(job, observation["polygon_mm"], 1e-5)

    profile_ranked = []
    profile_polygons = {}
    profile_angles = (23.0, -71.0, 132.0, -148.0)
    profile_offsets = (
        (32.0, 28.0),
        (132.0, 42.0),
        (70.0, 96.0),
        (158.0, 104.0),
    )
    for piece_id in FIXED_AREA_ORDER:
        polygon = transform_polygon(
            FIXED_TEMPLATES[piece_id]["polygon"],
            profile_angles[piece_id],
            profile_offsets[piece_id][0],
            profile_offsets[piece_id][1],
        )
        contour = np.array(
            [
                [[
                    int(round(point[0] * PIXELS_PER_MM)),
                    int(round(point[1] * PIXELS_PER_MM)),
                ]]
                for point in polygon
            ],
            dtype=NP_INT32,
        )
        profile_polygons[piece_id] = [
            (point[0][0] / PIXELS_PER_MM,
             point[0][1] / PIXELS_PER_MM)
            for point in contour
        ]
        profile_ranked.append((float(cv2.contourArea(contour)), contour))
    profile_ranked.sort(key=lambda item: item[0], reverse=True)
    profile_result = WhitePieceDetector().match_fixed_profile(
        profile_ranked, 321
    )
    assert profile_result is not None and profile_result["valid"]
    for job in profile_result["jobs"]:
        expected = normalize_angle_degrees(
            -profile_angles[job["piece_id"]]
        )
        assert angle_error_degrees(job["rotation_deg"], expected) < 0.8
        assert_job_reaches_target(
            job, profile_polygons[job["piece_id"]], 1.0
        )

    invalid_ranked = list(profile_ranked)
    square = np.array(
        (((0, 0),), ((66, 0),), ((66, 66),), ((0, 66),)),
        dtype=NP_INT32,
    )
    invalid_ranked[2] = (float(cv2.contourArea(square)), square)
    invalid_ranked.sort(key=lambda item: item[0], reverse=True)
    assert WhitePieceDetector().match_fixed_profile(
        invalid_ranked, 322
    ) is None

    flat_contour = np.array(
        ((10.0, 20.0), (30.0, 40.0)), dtype=NP_FLOAT
    )
    nested_contour = np.array(
        (((10.0, 20.0),), ((30.0, 40.0),)), dtype=NP_FLOAT
    )
    expected_points = [(10.0, 20.0), (30.0, 40.0)]
    assert contour_points(flat_contour) == expected_points
    assert contour_points(nested_contour) == expected_points

    print("[SELFTEST] PASS")


def main():
    if not K230_RUNTIME:
        run_self_test()
        return
    if cv2 is None:
        raise RuntimeError("cv2 module is required by this program")
    os.exitpoint(os.EXITPOINT_ENABLE)
    FixedPuzzleApp().run()


if __name__ == "__main__":
    main()
