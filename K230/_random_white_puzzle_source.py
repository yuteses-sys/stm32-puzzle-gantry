"""
Geometry-only solver for unknown white puzzle pieces.

The input contains two to four convex pieces with three to five edges. The
solver does not use a fixed template. It joins compatible edges with rigid
transforms, rejects overlap, and scores complete layouts by how closely their
union fills a rectangle in the allowed physical size range.
"""

import math

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from ulab import numpy as np
except ImportError:
    import numpy as np

CORE_AVAILABLE = True
try:
    import fixed_puzzle_task1 as core
except ImportError:
    # CanMV only sends the currently running script by default.  Keep a
    # camera-preview fallback so this file can still run while the shared
    # fixed-puzzle module has not been copied to the K230 filesystem.
    CORE_AVAILABLE = False

    class _PreviewCore:
        PUZZLE_MODE_RANDOM_WHITE = 2
        STABLE_REQUIRED_FRAMES = 3

        class FixedPuzzleApp:
            pass

    core = _PreviewCore()


BUILD_NAME = "V4.3"
MODE_ID = core.PUZZLE_MODE_RANDOM_WHITE
MODE_NAME = "RANDOM_WHITE"

MIN_PIECE_COUNT = 2
MAX_PIECE_COUNT = 4
MIN_PIECE_AREA_MM2 = 180.0
MAX_PIECE_AREA_MM2 = 9000.0
MAX_PIECE_CANDIDATES = 6
POLYGON_APPROX_RATIOS = (
    0.006,
    0.009,
    0.012,
    0.016,
    0.022,
    0.030,
    0.042,
)

MIN_TARGET_LONG_MM = 88.0
MAX_TARGET_LONG_MM = 123.0
MIN_TARGET_SHORT_MM = 48.0
MAX_TARGET_SHORT_MM = 93.0
MAX_PARTIAL_SPAN_MM = 132.0

MAX_EDGE_LENGTH_ERROR_MM = 4.5
MAX_EDGE_LENGTH_ERROR_RATIO = 0.14
MIN_PARTIAL_EDGE_MM = 14.0
MIN_PARTIAL_EDGE_RATIO = 0.24
OVERLAP_TOLERANCE_MM = 2.0
MIN_RECTANGLE_FILL_RATIO = 0.68
MAX_RECTANGLE_FILL_RATIO = 1.06
RANDOM_CONSENSUS_WINDOW_FRAMES = 5
RANDOM_INITIAL_CONSENSUS_VOTES = 2
RANDOM_SOLVED_CONSENSUS_VOTES = 3
RANDOM_CHANGED_CONSENSUS_VOTES = 3
MIN_HULL_RECTANGULARITY = 0.86
BOUNDARY_TOLERANCE_MM = 5.0
MIN_SINGLE_SIDE_COVERAGE = 0.80
MIN_MEAN_SIDE_COVERAGE = 0.90
MAX_SOLUTION_SCORE = 44.0
EARLY_ACCEPT_SCORE = 18.0
EARLY_ACCEPT_HULL_RECTANGULARITY = 0.92
EARLY_ACCEPT_FILL_RATIO = 0.90
MAX_SEARCH_NODES = 12000
MAX_COMPLETE_SOLUTIONS = 160

RANDOM_TARGET_MARGIN_MM = 7.0
RANDOM_SIGNATURE_CONFIRM_FRAMES = 2
RANDOM_VERIFY_CONFIRM_FRAMES = 2
RANDOM_CHANGED_CONFIRM_FRAMES = 5
RANDOM_OBSERVATION_HOLD_FRAMES = 5
RANDOM_RESOLVE_COOLDOWN_FRAMES = 6
RANDOM_FAILED_RETRY_FRAMES = 12
RANDOM_RESOLVE_COOLDOWN_MS = 450
RANDOM_FAILED_RETRY_MS = 1200
RANDOM_CENTER_TOLERANCE_MM = 3.5
RANDOM_BOUNDARY_TOLERANCE_MM = 5.0
RANDOM_AREA_TOLERANCE_MM2 = 240.0
RANDOM_AREA_TOLERANCE_RATIO = 0.16


def polygon_bbox(polygon):
    min_x = min(point[0] for point in polygon)
    max_x = max(point[0] for point in polygon)
    min_y = min(point[1] for point in polygon)
    max_y = max(point[1] for point in polygon)
    return min_x, min_y, max_x, max_y


def polygon_span(polygons):
    points = [
        point
        for polygon in polygons
        for point in polygon
    ]
    min_x, min_y, max_x, max_y = polygon_bbox(points)
    return max_x - min_x, max_y - min_y


def polygon_center_mean(polygon):
    return (
        sum(point[0] for point in polygon) / len(polygon),
        sum(point[1] for point in polygon) / len(polygon),
    )


def convex_hull_points(points):
    ordered = sorted(set(
        (float(point[0]), float(point[1]))
        for point in points
    ))
    if len(ordered) <= 2:
        return ordered

    def cross(origin, first, second):
        return (
            (first[0] - origin[0])
            * (second[1] - origin[1])
            - (first[1] - origin[1])
            * (second[0] - origin[0])
        )

    lower = []
    for point in ordered:
        while (
            len(lower) >= 2
            and cross(lower[-2], lower[-1], point) <= 0.0
        ):
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(ordered):
        while (
            len(upper) >= 2
            and cross(upper[-2], upper[-1], point) <= 0.0
        ):
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def hull_axis_alignment_error(hull):
    total_length = 0.0
    off_axis_length = 0.0
    for edge_index in range(len(hull)):
        start, end = edge_points(hull, edge_index)
        delta_x = abs(end[0] - start[0])
        delta_y = abs(end[1] - start[1])
        length = math.sqrt(
            delta_x * delta_x + delta_y * delta_y
        )
        total_length += length
        off_axis_length += min(delta_x, delta_y)
    return off_axis_length / max(core.EPSILON, total_length)


def merged_interval_length(intervals, minimum, maximum):
    clipped = []
    for start, end in intervals:
        lower = min(start, end)
        upper = max(start, end)
        start = core.clamp(lower, minimum, maximum)
        end = core.clamp(upper, minimum, maximum)
        if end > start:
            clipped.append((start, end))
    if not clipped:
        return 0.0
    clipped.sort(key=lambda interval: interval[0])
    total = 0.0
    current_start, current_end = clipped[0]
    for start, end in clipped[1:]:
        if start <= current_end:
            current_end = max(current_end, end)
        else:
            total += current_end - current_start
            current_start, current_end = start, end
    total += current_end - current_start
    return total


def rectangle_boundary_metrics(
    placements,
    width,
    height,
    tolerance_mm=5.0,
):
    intervals = {
        "top": [],
        "right": [],
        "bottom": [],
        "left": [],
    }
    piece_on_boundary = {}
    for piece_id, placement in placements.items():
        polygon = placement["polygon"]
        contributes = False
        for edge_index in range(len(polygon)):
            start, end = edge_points(polygon, edge_index)
            if (
                abs(start[1]) <= tolerance_mm
                and abs(end[1]) <= tolerance_mm
            ):
                intervals["top"].append((start[0], end[0]))
                contributes = True
            if (
                abs(start[1] - height) <= tolerance_mm
                and abs(end[1] - height) <= tolerance_mm
            ):
                intervals["bottom"].append((start[0], end[0]))
                contributes = True
            if (
                abs(start[0]) <= tolerance_mm
                and abs(end[0]) <= tolerance_mm
            ):
                intervals["left"].append((start[1], end[1]))
                contributes = True
            if (
                abs(start[0] - width) <= tolerance_mm
                and abs(end[0] - width) <= tolerance_mm
            ):
                intervals["right"].append((start[1], end[1]))
                contributes = True
        piece_on_boundary[piece_id] = contributes

    coverages = {
        "top": merged_interval_length(
            intervals["top"], 0.0, width
        ) / max(core.EPSILON, width),
        "bottom": merged_interval_length(
            intervals["bottom"], 0.0, width
        ) / max(core.EPSILON, width),
        "left": merged_interval_length(
            intervals["left"], 0.0, height
        ) / max(core.EPSILON, height),
        "right": merged_interval_length(
            intervals["right"], 0.0, height
        ) / max(core.EPSILON, height),
    }
    coverage_values = list(coverages.values())
    return {
        "coverages": coverages,
        "minimum_coverage": min(coverage_values),
        "mean_coverage": sum(coverage_values) / 4.0,
        "all_pieces_on_boundary": all(
            piece_on_boundary.values()
        ),
    }


def edge_points(polygon, edge_index):
    return (
        polygon[edge_index],
        polygon[(edge_index + 1) % len(polygon)],
    )


def edge_length(polygon, edge_index):
    first, second = edge_points(polygon, edge_index)
    return core.distance(first, second)


def edge_lengths_compatible(first_length, second_length):
    error = abs(first_length - second_length)
    allowed = max(
        MAX_EDGE_LENGTH_ERROR_MM,
        0.5
        * (first_length + second_length)
        * MAX_EDGE_LENGTH_ERROR_RATIO,
    )
    return error <= allowed


def make_rigid_transform(
    source_start,
    source_end,
    target_start,
    target_end,
    anchor_mode="MID",
):
    source_angle = math.atan2(
        source_end[1] - source_start[1],
        source_end[0] - source_start[0],
    )
    target_angle = math.atan2(
        target_end[1] - target_start[1],
        target_end[0] - target_start[0],
    )
    angle = target_angle - source_angle
    cosine = math.cos(angle)
    sine = math.sin(angle)

    if anchor_mode == "START":
        source_anchor = source_start
        target_anchor = target_start
    elif anchor_mode == "END":
        source_anchor = source_end
        target_anchor = target_end
    else:
        source_anchor = (
            0.5 * (source_start[0] + source_end[0]),
            0.5 * (source_start[1] + source_end[1]),
        )
        target_anchor = (
            0.5 * (target_start[0] + target_end[0]),
            0.5 * (target_start[1] + target_end[1]),
        )
    rotated_anchor = (
        cosine * source_anchor[0] - sine * source_anchor[1],
        sine * source_anchor[0] + cosine * source_anchor[1],
    )
    return {
        "cosine": cosine,
        "sine": sine,
        "offset": (
            target_anchor[0] - rotated_anchor[0],
            target_anchor[1] - rotated_anchor[1],
        ),
        "angle_deg": core.normalize_angle_degrees(
            math.degrees(angle)
        ),
    }


def attachment_modes(
    source_length,
    target_length,
    allow_partial_edges,
):
    if edge_lengths_compatible(source_length, target_length):
        return ("MID",)
    if not allow_partial_edges:
        return ()
    shorter = min(source_length, target_length)
    longer = max(source_length, target_length)
    if (
        shorter >= MIN_PARTIAL_EDGE_MM
        and shorter / max(core.EPSILON, longer)
        >= MIN_PARTIAL_EDGE_RATIO
    ):
        return ("START", "END")
    return ()


def transform_point(point, transform):
    return (
        transform["cosine"] * point[0]
        - transform["sine"] * point[1]
        + transform["offset"][0],
        transform["sine"] * point[0]
        + transform["cosine"] * point[1]
        + transform["offset"][1],
    )


def transform_polygon(polygon, transform):
    return [transform_point(point, transform) for point in polygon]


def projection_range(polygon, axis):
    values = [
        point[0] * axis[0] + point[1] * axis[1]
        for point in polygon
    ]
    return min(values), max(values)


def convex_polygons_overlap(first, second, tolerance_mm):
    for polygon in (first, second):
        for edge_index in range(len(polygon)):
            start, end = edge_points(polygon, edge_index)
            edge_x = end[0] - start[0]
            edge_y = end[1] - start[1]
            length = math.sqrt(edge_x * edge_x + edge_y * edge_y)
            if length < core.EPSILON:
                continue
            axis = (-edge_y / length, edge_x / length)
            first_min, first_max = projection_range(first, axis)
            second_min, second_max = projection_range(second, axis)
            overlap = min(first_max, second_max) - max(
                first_min, second_min
            )
            if overlap <= tolerance_mm:
                return False
    return True


def remove_redundant_vertices(polygon):
    points = list(polygon)
    changed = True
    while changed and len(points) > 3:
        changed = False
        for index in range(len(points)):
            previous = points[index - 1]
            current = points[index]
            following = points[(index + 1) % len(points)]
            first_x = current[0] - previous[0]
            first_y = current[1] - previous[1]
            second_x = following[0] - current[0]
            second_y = following[1] - current[1]
            first_length = math.sqrt(
                first_x * first_x + first_y * first_y
            )
            second_length = math.sqrt(
                second_x * second_x + second_y * second_y
            )
            if min(first_length, second_length) < 7.0:
                del points[index]
                changed = True
                break
            cross_ratio = abs(
                first_x * second_y - first_y * second_x
            ) / max(core.EPSILON, first_length * second_length)
            dot = first_x * second_x + first_y * second_y
            if cross_ratio < 0.07 and dot > 0.0:
                del points[index]
                changed = True
                break
    return points


def compose_global_rotation(transform, angle_deg):
    angle = math.radians(angle_deg)
    global_cosine = math.cos(angle)
    global_sine = math.sin(angle)
    cosine = transform["cosine"]
    sine = transform["sine"]
    offset = transform["offset"]
    return {
        "cosine": global_cosine * cosine - global_sine * sine,
        "sine": global_sine * cosine + global_cosine * sine,
        "offset": (
            global_cosine * offset[0] - global_sine * offset[1],
            global_sine * offset[0] + global_cosine * offset[1],
        ),
        "angle_deg": core.normalize_angle_degrees(
            transform["angle_deg"] + angle_deg
        ),
    }


def copy_placement(placement):
    return {
        "piece_id": placement["piece_id"],
        "polygon": list(placement["polygon"]),
        "transform": {
            "cosine": placement["transform"]["cosine"],
            "sine": placement["transform"]["sine"],
            "offset": tuple(placement["transform"]["offset"]),
            "angle_deg": placement["transform"]["angle_deg"],
        },
    }


def make_exposed_segment(piece_id, edge_index, start, end):
    return {
        "piece_id": piece_id,
        "edge_index": edge_index,
        "start": tuple(start),
        "end": tuple(end),
    }


def exposed_segment_length(segment):
    return core.distance(segment["start"], segment["end"])


def interpolate_segment(start, end, ratio):
    return (
        start[0] + (end[0] - start[0]) * ratio,
        start[1] + (end[1] - start[1]) * ratio,
    )


def residual_segments(
    owner_piece_id,
    owner_edge_index,
    owner_start,
    owner_end,
    matched_start,
    matched_end,
):
    """Return the still-exposed intervals of one collinear polygon edge."""
    edge_x = owner_end[0] - owner_start[0]
    edge_y = owner_end[1] - owner_start[1]
    edge_length_squared = edge_x * edge_x + edge_y * edge_y
    if edge_length_squared < core.EPSILON:
        return []

    first_ratio = (
        (matched_start[0] - owner_start[0]) * edge_x
        + (matched_start[1] - owner_start[1]) * edge_y
    ) / edge_length_squared
    second_ratio = (
        (matched_end[0] - owner_start[0]) * edge_x
        + (matched_end[1] - owner_start[1]) * edge_y
    ) / edge_length_squared
    lower = core.clamp(min(first_ratio, second_ratio), 0.0, 1.0)
    upper = core.clamp(max(first_ratio, second_ratio), 0.0, 1.0)
    edge_length_value = math.sqrt(edge_length_squared)
    minimum_residual = max(1.0, OVERLAP_TOLERANCE_MM)
    result = []
    if lower * edge_length_value >= minimum_residual:
        result.append(make_exposed_segment(
            owner_piece_id,
            owner_edge_index,
            owner_start,
            interpolate_segment(owner_start, owner_end, lower),
        ))
    if (1.0 - upper) * edge_length_value >= minimum_residual:
        result.append(make_exposed_segment(
            owner_piece_id,
            owner_edge_index,
            interpolate_segment(owner_start, owner_end, upper),
            owner_end,
        ))
    return result


class RandomGeometryMatcher:
    def __init__(self):
        self.observations = None
        self.solutions = []
        self.solution_signatures = set()
        self.search_nodes = 0
        self.early_solution_found = False
        self.allow_partial_edges = False

    @staticmethod
    def dimension_error(value, minimum, maximum):
        if value < minimum:
            return minimum - value
        if value > maximum:
            return value - maximum
        return 0.0

    @staticmethod
    def normalize_placements(placements):
        copied = {
            piece_id: copy_placement(placement)
            for piece_id, placement in placements.items()
        }
        polygons = [
            placement["polygon"] for placement in copied.values()
        ]
        width, height = polygon_span(polygons)
        normal_error = (
            RandomGeometryMatcher.dimension_error(
                width, MIN_TARGET_LONG_MM, MAX_TARGET_LONG_MM
            )
            + RandomGeometryMatcher.dimension_error(
                height, MIN_TARGET_SHORT_MM, MAX_TARGET_SHORT_MM
            )
        )
        rotated_error = (
            RandomGeometryMatcher.dimension_error(
                height, MIN_TARGET_LONG_MM, MAX_TARGET_LONG_MM
            )
            + RandomGeometryMatcher.dimension_error(
                width, MIN_TARGET_SHORT_MM, MAX_TARGET_SHORT_MM
            )
        )
        if rotated_error < normal_error:
            for placement in copied.values():
                placement["transform"] = compose_global_rotation(
                    placement["transform"], 90.0
                )
                placement["polygon"] = transform_polygon(
                    RandomGeometryMatcher.observation_polygon(
                        placement["piece_id"]
                    ),
                    placement["transform"],
                )

        all_points = [
            point
            for placement in copied.values()
            for point in placement["polygon"]
        ]
        min_x, min_y, max_x, max_y = polygon_bbox(all_points)
        for placement in copied.values():
            placement["polygon"] = [
                (point[0] - min_x, point[1] - min_y)
                for point in placement["polygon"]
            ]
            offset = placement["transform"]["offset"]
            placement["transform"]["offset"] = (
                offset[0] - min_x,
                offset[1] - min_y,
            )
        return copied, max_x - min_x, max_y - min_y

    @staticmethod
    def observation_polygon(piece_id):
        return RandomGeometryMatcher._active_observations[piece_id][
            "polygon_mm"
        ]

    def evaluate_complete(self, placements, length_error):
        RandomGeometryMatcher._active_observations = self.observations
        normalized, width, height = self.normalize_placements(placements)
        dimension_error = (
            self.dimension_error(
                width, MIN_TARGET_LONG_MM, MAX_TARGET_LONG_MM
            )
            + self.dimension_error(
                height, MIN_TARGET_SHORT_MM, MAX_TARGET_SHORT_MM
            )
        )
        if dimension_error > 5.0:
            return

        rectangle_area = width * height
        if rectangle_area < core.EPSILON:
            return
        piece_area = sum(
            observation["area_mm2"]
            for observation in self.observations
        )
        fill_ratio = piece_area / rectangle_area
        if (
            fill_ratio < MIN_RECTANGLE_FILL_RATIO
            or fill_ratio > MAX_RECTANGLE_FILL_RATIO
        ):
            return
        all_points = [
            point
            for placement in normalized.values()
            for point in placement["polygon"]
        ]
        hull = convex_hull_points(all_points)
        hull_rectangularity = (
            core.polygon_area(hull) / rectangle_area
        )
        if hull_rectangularity < MIN_HULL_RECTANGULARITY:
            return
        boundary = rectangle_boundary_metrics(
            normalized,
            width,
            height,
            BOUNDARY_TOLERANCE_MM,
        )
        if (
            not boundary["all_pieces_on_boundary"]
            or boundary["minimum_coverage"]
            < MIN_SINGLE_SIDE_COVERAGE
            or boundary["mean_coverage"]
            < MIN_MEAN_SIDE_COVERAGE
        ):
            return
        axis_error = hull_axis_alignment_error(hull)

        mean_length_error = length_error / max(
            1, len(self.observations) - 1
        )
        score = (
            abs(1.0 - hull_rectangularity) * 110.0
            + abs(1.0 - fill_ratio) * 35.0
            + (1.0 - boundary["mean_coverage"]) * 20.0
            + axis_error * 12.0
            + mean_length_error * 1.8
            + dimension_error * 4.0
        )
        if score > MAX_SOLUTION_SCORE:
            return

        signature_items = []
        for piece_id in sorted(normalized):
            center = polygon_center_mean(
                normalized[piece_id]["polygon"]
            )
            angle = normalized[piece_id]["transform"]["angle_deg"]
            signature_items.append((
                piece_id,
                int(round(center[0])),
                int(round(center[1])),
                int(round(angle / 2.0)),
            ))
        signature = (
            int(round(width)),
            int(round(height)),
            tuple(signature_items),
        )
        if signature in self.solution_signatures:
            return
        self.solution_signatures.add(signature)
        self.solutions.append({
            "score": score,
            "width_mm": width,
            "height_mm": height,
            "fill_ratio": fill_ratio,
            "hull_rectangularity": hull_rectangularity,
            "boundary_coverages": boundary["coverages"],
            "minimum_side_coverage": boundary[
                "minimum_coverage"
            ],
            "mean_side_coverage": boundary["mean_coverage"],
            "axis_alignment_error": axis_error,
            "placements": normalized,
            "mean_edge_error_mm": mean_length_error,
        })
        if (
            score <= EARLY_ACCEPT_SCORE
            and hull_rectangularity
            >= EARLY_ACCEPT_HULL_RECTANGULARITY
            and fill_ratio >= EARLY_ACCEPT_FILL_RATIO
        ):
            self.early_solution_found = True

    def partial_valid(self, new_polygon, placements):
        for placement in placements.values():
            if convex_polygons_overlap(
                new_polygon,
                placement["polygon"],
                OVERLAP_TOLERANCE_MM,
            ):
                return False
        polygons = [
            placement["polygon"] for placement in placements.values()
        ]
        polygons.append(new_polygon)
        width, height = polygon_span(polygons)
        return (
            width <= MAX_PARTIAL_SPAN_MM
            and height <= MAX_PARTIAL_SPAN_MM
        )

    def remaining_edge_possible(
        self,
        remaining_length,
        attaching_piece_id,
        target_piece_id,
    ):
        if remaining_length < MIN_PARTIAL_EDGE_MM:
            return False
        for piece_id, observation in enumerate(self.observations):
            if (
                piece_id == attaching_piece_id
                or piece_id == target_piece_id
            ):
                continue
            for candidate_length in observation["edge_lengths_mm"]:
                if edge_lengths_compatible(
                    remaining_length, candidate_length
                ):
                    return True
        return False

    def search(self, placements, exposed_segments, length_error):
        if (
            self.search_nodes >= MAX_SEARCH_NODES
            or len(self.solutions) >= MAX_COMPLETE_SOLUTIONS
            or self.early_solution_found
        ):
            return
        self.search_nodes += 1
        if len(placements) == len(self.observations):
            self.evaluate_complete(placements, length_error)
            return

        branch_keys = set()
        for target_position, target_segment in enumerate(exposed_segments):
            target_id = target_segment["piece_id"]
            target_edge = target_segment["edge_index"]
            target_start = target_segment["start"]
            target_end = target_segment["end"]
            target_length = exposed_segment_length(target_segment)
            for piece_id, observation in enumerate(self.observations):
                if piece_id in placements:
                    continue
                source_polygon = observation["polygon_mm"]
                for source_edge in range(len(source_polygon)):
                    source_length = edge_length(
                        source_polygon, source_edge
                    )
                    modes = attachment_modes(
                        source_length,
                        target_length,
                        self.allow_partial_edges,
                    )
                    if not modes:
                        continue
                    equal_match = edge_lengths_compatible(
                        source_length, target_length
                    )
                    source_start, source_end = edge_points(
                        source_polygon, source_edge
                    )
                    for anchor_mode in modes:
                        transform = make_rigid_transform(
                            source_start,
                            source_end,
                            target_end,
                            target_start,
                            anchor_mode,
                        )
                        transformed = transform_polygon(
                            source_polygon, transform
                        )
                        center = polygon_center_mean(transformed)
                        branch_key = (
                            piece_id,
                            source_edge,
                            target_id,
                            target_edge,
                            int(round(
                                0.5
                                * (target_start[0] + target_end[0])
                            )),
                            int(round(
                                0.5
                                * (target_start[1] + target_end[1])
                            )),
                            int(round(center[0] * 0.5)),
                            int(round(center[1] * 0.5)),
                            int(round(
                                transform["angle_deg"] / 2.0
                            )),
                            anchor_mode,
                        )
                        if branch_key in branch_keys:
                            continue
                        branch_keys.add(branch_key)
                        if not self.partial_valid(
                            transformed, placements
                        ):
                            continue

                        placements[piece_id] = {
                            "piece_id": piece_id,
                            "polygon": transformed,
                            "transform": transform,
                        }

                        next_exposed = [
                            segment
                            for position, segment in enumerate(
                                exposed_segments
                            )
                            if position != target_position
                        ]
                        transformed_source_start = transform_point(
                            source_start, transform
                        )
                        transformed_source_end = transform_point(
                            source_end, transform
                        )
                        if not equal_match:
                            next_exposed.extend(residual_segments(
                                target_id,
                                target_edge,
                                target_start,
                                target_end,
                                transformed_source_start,
                                transformed_source_end,
                            ))
                            next_exposed.extend(residual_segments(
                                piece_id,
                                source_edge,
                                transformed_source_start,
                                transformed_source_end,
                                target_start,
                                target_end,
                            ))

                        for new_edge in range(len(transformed)):
                            if new_edge == source_edge:
                                continue
                            new_start, new_end = edge_points(
                                transformed, new_edge
                            )
                            next_exposed.append(make_exposed_segment(
                                piece_id,
                                new_edge,
                                new_start,
                                new_end,
                            ))
                        added_error = (
                            abs(source_length - target_length)
                            if equal_match else 0.0
                        )
                        self.search(
                            placements,
                            next_exposed,
                            length_error + added_error,
                        )
                        del placements[piece_id]

    def solve(self, observations, source_frame):
        self.observations = observations
        if not (
            MIN_PIECE_COUNT
            <= len(observations)
            <= MAX_PIECE_COUNT
        ):
            return {
                "valid": False,
                "reason": "PIECE_COUNT",
                "jobs": [],
                "search_nodes": 0,
            }

        self.reset_search(allow_partial_edges=False)
        self.run_root_search()
        whole_edge_nodes = self.search_nodes
        whole_edge_solutions = list(self.solutions)
        strong_whole_edge_solution = (
            self.solutions
            and max(
                solution["fill_ratio"]
                for solution in self.solutions
            ) >= EARLY_ACCEPT_FILL_RATIO
        )
        if not strong_whole_edge_solution:
            self.reset_search(allow_partial_edges=True)
            self.run_root_search()
            self.search_nodes += whole_edge_nodes
            self.solutions.extend(whole_edge_solutions)

        if not self.solutions:
            return {
                "valid": False,
                "reason": "NO_RECTANGLE",
                "jobs": [],
                "search_nodes": self.search_nodes,
            }
        self.solutions.sort(key=lambda solution: solution["score"])
        best = self.solutions[0]
        result = self.build_result(best, source_frame)
        result["solution_count"] = len(self.solutions)
        self.solutions = []
        self.solution_signatures = set()
        return result

    def reset_search(self, allow_partial_edges):
        self.solutions = []
        self.solution_signatures = set()
        self.search_nodes = 0
        self.early_solution_found = False
        self.allow_partial_edges = allow_partial_edges

    def run_root_search(self):
        root_polygon = self.observations[0]["polygon_mm"]
        for root_edge in range(len(root_polygon)):
            source_start, source_end = edge_points(
                root_polygon, root_edge
            )
            root_length = core.distance(source_start, source_end)
            transform = make_rigid_transform(
                source_start,
                source_end,
                (0.0, 0.0),
                (root_length, 0.0),
            )
            placements = {
                0: {
                    "piece_id": 0,
                    "polygon": transform_polygon(
                        root_polygon, transform
                    ),
                    "transform": transform,
                }
            }
            root_exposed = []
            transformed_root = placements[0]["polygon"]
            for edge_index in range(len(transformed_root)):
                start, end = edge_points(
                    transformed_root, edge_index
                )
                root_exposed.append(make_exposed_segment(
                    0, edge_index, start, end
                ))
            self.search(placements, root_exposed, 0.0)
            if self.early_solution_found:
                break

    def build_result(self, solution, source_frame):
        target_x = (
            core.A4_WIDTH_MM - solution["width_mm"]
        ) * 0.5
        lower_height = core.A4_HEIGHT_MM - core.A4_HALF_Y_MM
        target_y = (
            core.A4_HALF_Y_MM
            + (lower_height - solution["height_mm"]) * 0.5
        )
        target_y = max(
            core.A4_HALF_Y_MM + RANDOM_TARGET_MARGIN_MM,
            target_y,
        )
        confidence = int(core.clamp(
            1000.0 - solution["score"] * 25.0,
            0.0,
            1000.0,
        ))

        jobs = []
        target_polygons = []
        piece_order = sorted(
            range(len(self.observations)),
            key=lambda piece_id: self.observations[piece_id][
                "area_mm2"
            ],
            reverse=True,
        )
        for job_id, piece_id in enumerate(piece_order):
            observation = self.observations[piece_id]
            placement = solution["placements"][piece_id]
            target_polygon = [
                (target_x + point[0], target_y + point[1])
                for point in placement["polygon"]
            ]
            target_polygons.append({
                "piece_id": piece_id,
                "polygon_mm": target_polygon,
            })
            placed_safe = transform_point(
                observation["safe_point_mm"],
                placement["transform"],
            )
            jobs.append({
                "job_id": job_id,
                "piece_id": piece_id,
                "pick_mm": tuple(observation["safe_point_mm"]),
                "place_mm": (
                    target_x + placed_safe[0],
                    target_y + placed_safe[1],
                ),
                "rotation_deg": core.normalize_angle_degrees(
                    placement["transform"]["angle_deg"]
                ),
                "clearance_mm": observation["clearance_mm"],
                "confidence": confidence,
                "flags": 0x0001,
            })

        return {
            "valid": True,
            "reason": "OK",
            "mode_id": MODE_ID,
            "source_frame": int(source_frame) & 0xFFFFFFFF,
            "jobs": jobs,
            "confidence": confidence,
            "score": solution["score"],
            "fill_ratio": solution["fill_ratio"],
            "hull_rectangularity": solution[
                "hull_rectangularity"
            ],
            "boundary_coverages": solution[
                "boundary_coverages"
            ],
            "minimum_side_coverage": solution[
                "minimum_side_coverage"
            ],
            "mean_side_coverage": solution[
                "mean_side_coverage"
            ],
            "axis_alignment_error": solution[
                "axis_alignment_error"
            ],
            "target_width_mm": solution["width_mm"],
            "target_height_mm": solution["height_mm"],
            "target_polygons": target_polygons,
            "search_nodes": self.search_nodes,
            "solution_count": len(self.solutions),
            "mean_edge_error_mm": solution["mean_edge_error_mm"],
        }


def copy_observation(observation):
    copied = dict(observation)
    copied["polygon_mm"] = [
        tuple(point) for point in observation["polygon_mm"]
    ]
    copied["center_mm"] = tuple(observation["center_mm"])
    copied["safe_point_mm"] = tuple(observation["safe_point_mm"])
    copied["edge_lengths_mm"] = list(
        observation["edge_lengths_mm"]
    )
    return copied


def point_to_polygon_boundary(point, polygon):
    return min(
        core.point_segment_distance(
            point,
            polygon[index],
            polygon[(index + 1) % len(polygon)],
        )
        for index in range(len(polygon))
    )


def polygon_boundary_difference(first, second):
    first_error = max(
        point_to_polygon_boundary(point, second)
        for point in first
    )
    second_error = max(
        point_to_polygon_boundary(point, first)
        for point in second
    )
    return max(first_error, second_error)


def observations_compatible(first, second):
    if core.distance(
        first["center_mm"], second["center_mm"]
    ) > RANDOM_CENTER_TOLERANCE_MM:
        return False
    area_error = abs(first["area_mm2"] - second["area_mm2"])
    allowed_area_error = max(
        RANDOM_AREA_TOLERANCE_MM2,
        0.5
        * (first["area_mm2"] + second["area_mm2"])
        * RANDOM_AREA_TOLERANCE_RATIO,
    )
    if area_error > allowed_area_error:
        return False
    return (
        polygon_boundary_difference(
            first["polygon_mm"], second["polygon_mm"]
        )
        <= RANDOM_BOUNDARY_TOLERANCE_MM
    )


def match_observation_order(reference, current):
    """Return current indices aligned to reference, or None if changed."""
    if reference is None or len(reference) != len(current):
        return None
    result = []
    used = set()

    def search(reference_index):
        if reference_index >= len(reference):
            return True
        candidates = []
        for current_index, observation in enumerate(current):
            if (
                current_index not in used
                and observations_compatible(
                    reference[reference_index], observation
                )
            ):
                candidates.append((
                    core.distance(
                        reference[reference_index]["center_mm"],
                        observation["center_mm"],
                    ),
                    current_index,
                ))
        candidates.sort(key=lambda item: item[0])
        for _, current_index in candidates:
            used.add(current_index)
            result.append(current_index)
            if search(reference_index + 1):
                return True
            result.pop()
            used.remove(current_index)
        return False

    if not search(0):
        return None
    return list(result)

def copy_observation_set(observations):
    return [
        copy_observation(observation)
        for observation in observations
    ]


def observation_set_votes(reference, history):
    if reference is None:
        return 0
    return sum(
        match_observation_order(reference, item) is not None
        for item in history
    )


def best_observation_cluster(
    history, excluded=None, valid_only=False
):
    best_votes = 0
    best_observations = None
    for candidate in reversed(history):
        if valid_only and not (
            MIN_PIECE_COUNT <= len(candidate) <= MAX_PIECE_COUNT
        ):
            continue
        if (
            excluded is not None
            and match_observation_order(excluded, candidate) is not None
        ):
            continue
        votes = observation_set_votes(candidate, history)
        if votes > best_votes:
            best_votes = votes
            best_observations = copy_observation_set(candidate)
    return best_votes, best_observations



class RandomPieceDetector:
    def __init__(self):
        self.matcher = RandomGeometryMatcher()
        self.reset_tracking()
        self.small_kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT, (3, 3)
        )
        self.source_mask = np.zeros(
            (core.RECTIFIED_HEIGHT, core.RECTIFIED_WIDTH),
            dtype=core.NP_UINT8,
        )
        margin = int(
            core.PAPER_EDGE_MARGIN_MM * core.PIXELS_PER_MM
        )
        cv2.rectangle(
            self.source_mask,
            (margin, margin),
            (
                core.RECTIFIED_WIDTH - 1 - margin,
                core.RECTIFIED_HEIGHT - 1 - margin,
            ),
            (255,),
            -1,
        )

    def reset_tracking(self):
        self.cached_result = None
        self.last_solved_observations = None
        self.pending_observations = None
        self.pending_signature_count = 0
        self.last_solve_frame = -RANDOM_FAILED_RETRY_FRAMES - 1
        self.last_solve_ms = None
        self.last_observations = None
        self.last_observation_frame = (
            -RANDOM_OBSERVATION_HOLD_FRAMES - 1
        )

        self.observation_history = []

    def contour_to_observation(self, contour):
        hull = cv2.convexHull(contour)
        perimeter = float(cv2.arcLength(hull, True))
        contour_area_px = float(cv2.contourArea(hull))
        if perimeter < 1.0 or contour_area_px < 1.0:
            return None

        best = None
        for ratio in POLYGON_APPROX_RATIOS:
            approximation = cv2.approxPolyDP(
                hull, perimeter * ratio, True
            )
            if len(approximation) < 3 or len(approximation) > 6:
                continue
            polygon_px = core.contour_points(approximation)
            polygon_mm = core.ensure_clockwise([
                (
                    point[0] / core.PIXELS_PER_MM,
                    point[1] / core.PIXELS_PER_MM,
                )
                for point in polygon_px
            ])
            polygon_mm = remove_redundant_vertices(polygon_mm)
            if len(polygon_mm) < 3 or len(polygon_mm) > 5:
                continue
            area_mm2 = core.polygon_area(polygon_mm)
            if not (
                MIN_PIECE_AREA_MM2
                <= area_mm2
                <= MAX_PIECE_AREA_MM2
            ):
                continue
            polygon_area_px = (
                area_mm2 * core.PIXELS_PER_MM ** 2
            )
            area_error = abs(
                polygon_area_px - contour_area_px
            ) / contour_area_px
            candidate_score = area_error + ratio * 0.15
            if best is None or candidate_score < best[0]:
                best = (
                    candidate_score,
                    polygon_mm,
                    area_mm2,
                )

        if best is None:
            return None
        polygon_mm = best[1]
        safe_point, clearance = core.safest_polygon_point(
            polygon_mm
        )
        return {
            "piece_id": None,
            "polygon_mm": polygon_mm,
            "center_mm": core.polygon_centroid(polygon_mm),
            "safe_point_mm": safe_point,
            "clearance_mm": clearance,
            "area_mm2": best[2],
            "edge_lengths_mm": [
                edge_length(polygon_mm, edge_index)
                for edge_index in range(len(polygon_mm))
            ],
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
            gray,
            0,
            255,
            cv2.THRESH_BINARY | cv2.THRESH_OTSU,
        )
        white_threshold = int(core.clamp(
            int(otsu_value) + core.WHITE_OTSU_MARGIN,
            core.WHITE_GRAY_MIN,
            core.WHITE_GRAY_MAX,
        ))
        white_mask = cv2.inRange(
            gray, (white_threshold,), (255,)
        )
        white_mask = cv2.bitwise_and(
            white_mask, self.source_mask
        )
        if divider_y_mm is None:
            source_limit_mm = (
                core.A4_HALF_Y_MM - core.HALF_LINE_MARGIN_MM
            )
        else:
            source_limit_mm = (
                divider_y_mm
                - divider_width_mm * 0.5
                - core.DIVIDER_PIECE_GAP_MM
            )
        upper_limit = int(core.clamp(
            source_limit_mm * core.PIXELS_PER_MM,
            0,
            core.RECTIFIED_HEIGHT - 1,
        ))
        cv2.rectangle(
            white_mask,
            (0, upper_limit + 1),
            (core.RECTIFIED_WIDTH - 1, core.RECTIFIED_HEIGHT - 1),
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
            white_mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )
        ranked = []
        minimum_area_px = (
            MIN_PIECE_AREA_MM2 * core.PIXELS_PER_MM ** 2
        )
        maximum_area_px = (
            MAX_PIECE_AREA_MM2 * core.PIXELS_PER_MM ** 2
        )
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
        observations.sort(
            key=lambda observation: observation["area_mm2"],
            reverse=True,
        )

        detected_count = len(observations)
        observation_held = False
        if (
            self.last_observations is not None
            and (
                detected_count < len(self.last_observations)
                or not (
                    MIN_PIECE_COUNT
                    <= detected_count
                    <= MAX_PIECE_COUNT
                )
            )
            and source_frame - self.last_observation_frame
            <= RANDOM_OBSERVATION_HOLD_FRAMES
        ):
            observations = [
                copy_observation(observation)
                for observation in self.last_observations
            ]
            observation_held = True
        elif (
            MIN_PIECE_COUNT
            <= detected_count
            <= MAX_PIECE_COUNT
        ):
            self.last_observations = [
                copy_observation(observation)
                for observation in observations
            ]
            self.last_observation_frame = source_frame

        solved_order = match_observation_order(
            self.last_solved_observations, observations
        )
        if solved_order is not None:
            observations = [
                observations[index] for index in solved_order
            ]
        for piece_id, observation in enumerate(observations):
            observation["piece_id"] = piece_id

        valid_piece_count = (
            MIN_PIECE_COUNT
            <= len(observations)
            <= MAX_PIECE_COUNT
        )
        if not observation_held:
            self.observation_history.append(
                copy_observation_set(observations)
            )
            if (
                len(self.observation_history)
                > RANDOM_CONSENSUS_WINDOW_FRAMES
            ):
                self.observation_history.pop(0)

        had_cached_result = self.cached_result is not None
        dominant_votes, dominant_observations = (
            best_observation_cluster(
                self.observation_history,
                valid_only=True,
            )
        )
        solved_votes = (
            observation_set_votes(
                self.last_solved_observations,
                self.observation_history,
            )
            if had_cached_result
            else 0
        )
        changed_votes, changed_observations = (
            best_observation_cluster(
                self.observation_history,
                self.last_solved_observations,
            )
            if had_cached_result
            else (0, None)
        )
        current_same_as_solved = (
            had_cached_result and solved_order is not None
        )
        changed_confirmed = (
            had_cached_result
            and changed_observations is not None
            and changed_votes >= RANDOM_CHANGED_CONSENSUS_VOTES
            and solved_votes < RANDOM_SOLVED_CONSENSUS_VOTES
        )
        same_as_solved = (
            had_cached_result
            and not changed_confirmed
            and (
                solved_votes >= RANDOM_SOLVED_CONSENSUS_VOTES
                or (
                    current_same_as_solved
                    and solved_votes
                    >= RANDOM_INITIAL_CONSENSUS_VOTES
                )
            )
        )
        if had_cached_result:
            self.pending_signature_count = changed_votes
            self.pending_observations = (
                copy_observation_set(changed_observations)
                if changed_observations is not None
                else copy_observation_set(observations)
            )
        else:
            self.pending_signature_count = dominant_votes
            self.pending_observations = (
                copy_observation_set(dominant_observations)
                if dominant_observations is not None
                else copy_observation_set(observations)
            )
        solve_observations = (
            changed_observations
            if changed_confirmed
            else dominant_observations
        )
        if solve_observations is None:
            solve_observations = copy_observation_set(observations)

        now_ms = core.ticks_ms()
        solve_elapsed_frames = source_frame - self.last_solve_frame
        solve_elapsed_ms = (
            None
            if self.last_solve_ms is None
            else core.ticks_diff(now_ms, self.last_solve_ms)
        )
        resolve_cooldown_due = (
            self.last_solve_ms is None
            or solve_elapsed_frames >= RANDOM_RESOLVE_COOLDOWN_FRAMES
            or solve_elapsed_ms >= RANDOM_RESOLVE_COOLDOWN_MS
        )
        failed_retry_due = (
            same_as_solved
            and not self.cached_result.get("valid", False)
            and (
                solve_elapsed_frames >= RANDOM_FAILED_RETRY_FRAMES
                or solve_elapsed_ms >= RANDOM_FAILED_RETRY_MS
            )
        )
        should_solve = (
            valid_piece_count
            and not observation_held
            and (
                (
                    self.cached_result is None
                    and dominant_votes
                    >= RANDOM_INITIAL_CONSENSUS_VOTES
                )
                or failed_retry_due
                or (
                    changed_confirmed
                    and resolve_cooldown_due
                )
            )
        )
        if should_solve:
            solve_started_ms = now_ms
            result = self.matcher.solve(
                solve_observations, source_frame
            )
            result["solve_ms"] = core.ticks_diff(
                core.ticks_ms(), solve_started_ms
            )
            self.cached_result = dict(result)
            self.last_solved_observations = [
                copy_observation(observation)
                for observation in solve_observations
            ]
            self.pending_observations = [
                copy_observation(observation)
                for observation in solve_observations
            ]
            self.pending_signature_count = (
                changed_votes
                if had_cached_result
                else dominant_votes
            )
            self.last_solve_frame = source_frame
            self.last_solve_ms = core.ticks_ms()
            result["solver_state"] = (
                "LOCK" if result.get("valid", False)
                else "NO_MATCH"
            )
            result["plan_provisional"] = False
            result["plan_changed"] = (
                had_cached_result and changed_confirmed
            )
        elif self.cached_result is not None:
            result = dict(self.cached_result)
            result["plan_provisional"] = False
            result["plan_changed"] = changed_confirmed
            if observation_held:
                result["solver_state"] = "HOLD"
            elif not same_as_solved:
                verification_started = changed_confirmed
                if (
                    result.get("valid", False)
                    and not (
                        changed_confirmed
                        and not valid_piece_count
                    )
                ):
                    if verification_started:
                        result["reason"] = "VERIFY_SHAPE"
                        result["solver_state"] = "VERIFY_LOCK"
                        result["plan_provisional"] = True
                    else:
                        result["solver_state"] = "LOCK"
                else:
                    result["reason"] = "VERIFY_SHAPE"
                    result["valid"] = False
                    result["jobs"] = []
                    result["solver_state"] = "VERIFY"
            elif result.get("valid", False):
                result["solver_state"] = "LOCK"
            else:
                result["solver_state"] = "RETRY_WAIT"
            result["source_frame"] = (
                int(source_frame) & 0xFFFFFFFF
            )
        else:
            result = {
                "valid": False,
                "reason": (
                    "HOLD_STILL"
                    if valid_piece_count
                    else "NEED_2_4_PIECES"
                ),
                "jobs": [],
                "search_nodes": 0,
                "score": 0.0,
                "source_frame": int(source_frame) & 0xFFFFFFFF,
                "solver_state": "SCAN",
                "plan_provisional": False,
                "plan_changed": False,
            }
        result["observations"] = observations
        result["white_threshold"] = white_threshold
        result["raw_count"] = len(ranked)
        result["detected_count"] = detected_count
        result["source_limit_mm"] = source_limit_mm
        result["observation_held"] = observation_held
        result["signature_count"] = self.pending_signature_count
        return result


class RandomPuzzleVision(core.PuzzleVision):
    def __init__(self):
        super().__init__()
        self.piece_detector = RandomPieceDetector()


class RandomWhitePuzzleSolver:
    def __init__(self):
        self.vision = RandomPuzzleVision()
        self.stability = core.PlanStability()
        self.cached_plan = None
        self.plan_provisional = False

    @staticmethod
    def copy_job(job):
        copied = dict(job)
        copied["pick_mm"] = tuple(job["pick_mm"])
        copied["place_mm"] = tuple(job["place_mm"])
        return copied

    def update_stability(self, detection):
        if not detection.get("paper_valid", False):
            self.cached_plan = None
            self.plan_provisional = True
            self.stability.update({"valid": False})
            return {"ready": False, "count": 0, "jobs": []}

        if detection.get("plan_changed", False):
            self.cached_plan = None
            self.stability.update({"valid": False})
        if detection.get("plan_provisional", False):
            self.cached_plan = None
            self.stability.update({"valid": False})
            return {"ready": False, "count": 0, "jobs": []}

        stability = self.stability.update(detection)
        if self.cached_plan is None and stability["ready"]:
            self.cached_plan = {
                "mode_id": MODE_ID,
                "mode_name": MODE_NAME,
                "source_frame": detection.get("source_frame", 0),
                "confidence": detection.get("confidence", 0),
                "jobs": [
                    self.copy_job(job)
                    for job in stability["jobs"]
                ],
            }
        return stability

    def process(self, frame_array, frame_number):
        detection = self.vision.process(frame_array, frame_number)
        self.plan_provisional = detection.get(
            "plan_provisional", False
        )
        stability = self.update_stability(detection)
        return detection, stability

    def plan_ready(self):
        return (
            self.cached_plan is not None
            and not self.plan_provisional
        )

    def get_cached_plan(self):
        if not self.plan_ready():
            return None
        return {
            "mode_id": self.cached_plan["mode_id"],
            "mode_name": self.cached_plan["mode_name"],
            "source_frame": self.cached_plan["source_frame"],
            "confidence": self.cached_plan["confidence"],
            "jobs": [
                self.copy_job(job)
                for job in self.cached_plan["jobs"]
            ],
        }

    def reset(self):
        self.vision = RandomPuzzleVision()
        self.stability = core.PlanStability()
        self.cached_plan = None
        self.plan_provisional = False


class RandomWhitePuzzleApp(core.FixedPuzzleApp):
    def __init__(self):
        super().__init__()
        self.solver = RandomWhitePuzzleSolver()

    def draw_overlay(self, detection, stability):
        self.osd.clear()
        mapper = detection.get("mapper")
        if mapper is not None:
            self.draw_image_polygon(
                detection.get("paper_corners"),
                core.COLOR_PAPER,
                2,
            )
            line_y_mm = detection.get(
                "divider_line_y_mm", core.A4_HALF_Y_MM
            )
            half_start = mapper.paper_to_image((
                0.0, line_y_mm
            ))
            half_end = mapper.paper_to_image((
                core.A4_WIDTH_MM, line_y_mm
            ))
            start = self.display_point(half_start)
            end = self.display_point(half_end)
            self.osd.draw_line(
                start[0],
                start[1],
                end[0],
                end[1],
                color=core.COLOR_HALF,
                thickness=3,
            )

            for observation in detection.get(
                "observations", []
            ):
                piece_id = observation["piece_id"]
                color = core.PIECE_COLORS[
                    piece_id % len(core.PIECE_COLORS)
                ]
                self.draw_paper_polygon(
                    observation["polygon_mm"],
                    mapper,
                    color,
                    2,
                )
                center = self.display_point(
                    mapper.paper_to_image(
                        observation["center_mm"]
                    )
                )
                self.draw_text(
                    center[0] - 8,
                    center[1] - 8,
                    18,
                    "P{}".format(piece_id),
                    color,
                )

            if detection.get("valid", False):
                for target in detection.get(
                    "target_polygons", []
                ):
                    piece_id = target["piece_id"]
                    color = core.PIECE_COLORS[
                        piece_id % len(core.PIECE_COLORS)
                    ]
                    self.draw_paper_polygon(
                        target["polygon_mm"],
                        mapper,
                        color,
                        2,
                    )
                    target_center = polygon_center_mean(
                        target["polygon_mm"]
                    )
                    center = self.display_point(
                        mapper.paper_to_image(target_center)
                    )
                    self.draw_text(
                        center[0] - 8,
                        center[1] - 8,
                        18,
                        "P{}".format(piece_id),
                        color,
                    )

        ready_text = (
            "READY"
            if stability["ready"]
            else "{}/{}".format(
                stability["count"],
                core.STABLE_REQUIRED_FRAMES,
            )
        )
        reason = detection.get("reason", "NO_A4")
        solver_state = detection.get("solver_state", "PAPER")
        color = (
            core.COLOR_TEXT
            if stability["ready"]
            else core.COLOR_ERROR
        )
        self.draw_text(
            8,
            8,
            18,
            "{} {} {} {}".format(
                BUILD_NAME, solver_state, reason, ready_text
            ),
            color,
        )
        self.draw_text(
            8,
            30,
            15,
            "A4={} L={} W={} FPS={} SCORE={:.1f} N={}".format(
                1 if detection.get("paper_valid", False) else 0,
                1 if detection.get("divider_valid", False) else 0,
                len(detection.get("observations", [])),
                self.fps,
                detection.get("score", 0.0),
                detection.get("search_nodes", 0),
            ),
            core.COLOR_TEXT,
        )
        self.draw_text(
            8,
            50,
            14,
            "T={} RAW={} SIG={} MS={}{}".format(
                detection.get("white_threshold", 0),
                detection.get("raw_count", 0),
                detection.get("signature_count", 0),
                detection.get("solve_ms", 0),
                " HOLD"
                if detection.get("observation_held", False)
                else "",
            ),
            core.COLOR_TEXT,
        )
        core.Display.show_image(
            self.osd,
            0,
            0,
            core.Display.LAYER_OSD3,
        )

    def print_status(self, detection, stability, now_ms):
        if (
            core.ticks_diff(now_ms, self.last_status_ms)
            < core.STATUS_PRINT_MS
        ):
            return
        self.last_status_ms = now_ms
        print(
            "[RANDOM] state={} valid={} reason={} pieces={} source={} line={} "
            "stable={}/{} "
            "size={:.1f}x{:.1f} score={:.2f} nodes={} solve_ms={}".format(
                detection.get("solver_state", "PAPER"),
                detection.get("valid", False),
                detection.get("reason", "-"),
                len(detection.get("observations", [])),
                detection.get("paper_source", "-"),
                detection.get("divider_valid", False),
                stability["count"],
                core.STABLE_REQUIRED_FRAMES,
                detection.get("target_width_mm", 0.0),
                detection.get("target_height_mm", 0.0),
                detection.get("score", 0.0),
                detection.get("search_nodes", 0),
                detection.get("solve_ms", 0),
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


def run_self_test():
    first = core.ensure_clockwise([
        (15.0, 20.0),
        (65.0, 20.0),
        (65.0, 80.0),
        (15.0, 80.0),
    ])
    second = core.ensure_clockwise([
        (90.0, 10.0),
        (140.0, 10.0),
        (140.0, 70.0),
        (90.0, 70.0),
    ])
    observations = []
    for piece_id, polygon in enumerate((first, second)):
        safe_point, clearance = core.safest_polygon_point(polygon)
        observations.append({
            "piece_id": piece_id,
            "polygon_mm": polygon,
            "center_mm": core.polygon_centroid(polygon),
            "safe_point_mm": safe_point,
            "clearance_mm": clearance,
            "area_mm2": core.polygon_area(polygon),
            "edge_lengths_mm": [
                edge_length(polygon, edge_index)
                for edge_index in range(len(polygon))
            ],
        })
    result = RandomGeometryMatcher().solve(observations, 1)
    assert result["valid"], result
    assert len(result["jobs"]) == 2
    assert 88.0 <= result["target_width_mm"] <= 123.0
    assert 48.0 <= result["target_height_mm"] <= 93.0
    print("[RANDOM SELFTEST] PASS")


def run_dependency_preview():
    """Show the live camera when the shared vision module is unavailable."""
    import gc
    import os
    import time

    import image
    from media.display import Display
    from media.media import MediaManager
    from media.sensor import CAM_CHN_ID_0, Sensor

    camera_width = 1920
    camera_height = 1080
    display_width = 800
    display_height = 480
    sensor = None
    display_initialized = False
    media_initialized = False

    try:
        sensor = Sensor(
            width=camera_width,
            height=camera_height,
            fps=30,
        )
        sensor.reset()
        sensor.set_framesize(
            width=display_width,
            height=display_height,
            chn=CAM_CHN_ID_0,
        )
        sensor.set_pixformat(
            Sensor.YUV420SP,
            chn=CAM_CHN_ID_0,
        )
        bind_info = sensor.bind_info(
            x=0,
            y=0,
            chn=CAM_CHN_ID_0,
        )
        Display.bind_layer(
            **bind_info,
            layer=Display.LAYER_VIDEO1
        )
        Display.init(
            Display.ST7701,
            width=display_width,
            height=display_height,
            osd_num=1,
            to_ide=True,
        )
        display_initialized = True

        overlay = image.Image(
            display_width,
            display_height,
            image.ARGB8888,
        )
        MediaManager.init()
        media_initialized = True
        sensor.run()
        time.sleep_ms(500)

        overlay.clear()
        overlay.draw_string_advanced(
            8,
            8,
            20,
            "{} CAMERA PREVIEW".format(BUILD_NAME),
            color=(255, 80, 255, 80),
        )
        overlay.draw_string_advanced(
            8,
            34,
            16,
            "SOLVER OFF: fixed module not loaded",
            color=(255, 255, 220, 40),
        )
        Display.show_image(
            overlay,
            0,
            0,
            Display.LAYER_OSD3,
        )
        print(
            "[PREVIEW] {} fixed_puzzle_task1 unavailable; "
            "random solver is temporarily disabled".format(BUILD_NAME)
        )

        gc_time = time.ticks_ms()
        while True:
            os.exitpoint()
            now = time.ticks_ms()
            if time.ticks_diff(now, gc_time) >= 3000:
                gc.collect()
                gc_time = now
            time.sleep_ms(20)
    finally:
        if sensor is not None:
            try:
                sensor.stop()
            except Exception:
                pass
        if display_initialized:
            try:
                Display.deinit()
            except Exception:
                pass
        if media_initialized:
            try:
                time.sleep_ms(100)
                MediaManager.deinit()
            except Exception:
                pass
        print("[INFO] preview resources released")


if __name__ == "__main__":
    if not CORE_AVAILABLE:
        run_dependency_preview()
    elif core.K230_RUNTIME:
        RandomWhitePuzzleApp().run()
    else:
        run_self_test()
