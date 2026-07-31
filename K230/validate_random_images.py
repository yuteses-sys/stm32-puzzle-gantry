"""Offline validation for random white puzzle images."""

import os
import sys
import math
import random as stdlib_random

import cv2
import numpy as np

import fixed_puzzle_task1 as core
import random_white_puzzle as random_puzzle


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
TEST_DIR = os.path.join(ROOT_DIR, "test_images")
OUTPUT_DIR = os.path.join(ROOT_DIR, "random_validation_output")
IMAGE_EXTENSIONS = (".png", ".jpg", ".jpeg", ".bmp")
WINDOW_TITLE_PREFIX = "K230 Random Puzzle"

PIECE_COLORS = (
    (0, 220, 255),
    (255, 220, 0),
    (255, 64, 255),
    (64, 255, 64),
)

REAL_CAPTURE_EXPECTED_COUNTS = {
    "a61a3bc7-80ee-4585-ab28-93b535844b83": 3,
    "b89a8b19-e8c0-44dc-9600-b97c24489b58": 4,
    "c3e7dcd8-4055-40e1-9523-93befe7fd9fa": 3,
    "eabbddd9-b81d-4996-b8c7-f3fb873f5c60": 4,
}
LEGACY_EXPECTED_COUNTS_BY_SUFFIX = {
    "1": 4,
    "2": 4,
    "3": 3,
    "4": 3,
}
PAPER_ONLY_IMAGES = (
    "field_white_line_white_background.png",
    "field_white_line_wood_background.png",
)
JITTER_FPS_VALUES = (3, 15, 30)
JITTER_READY_RATIO_MIN = 0.95
JITTER_MAX_READY_GAP = 3


class VirtualClock:
    def __init__(self, fps):
        self.fps = float(fps)
        self.now_ms = 1000

    def set_frame(self, frame_number):
        self.now_ms = 1000 + int(round(
            frame_number * 1000.0 / self.fps
        ))

    def ticks_ms(self):
        return self.now_ms



def integer_point(point):
    return int(round(point[0])), int(round(point[1]))


def read_image_unicode(path):
    encoded = np.fromfile(path, dtype=np.uint8)
    if encoded.size == 0:
        return None
    return cv2.imdecode(encoded, cv2.IMREAD_COLOR)


def write_image_unicode(path, image):
    extension = os.path.splitext(path)[1]
    success, encoded = cv2.imencode(extension, image)
    if not success:
        return False
    encoded.tofile(path)
    return True


def draw_polygon(frame, points, color, thickness=2):
    polygon = np.array(
        [integer_point(point) for point in points],
        dtype=np.int32,
    ).reshape((-1, 1, 2))
    cv2.polylines(frame, [polygon], True, color, thickness)


def draw_label(frame, point, label, color, scale=0.68):
    position = integer_point(point)
    cv2.putText(
        frame,
        label,
        (position[0] - 10, position[1] + 7),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        2,
    )


def draw_result(frame, detection, stability):
    output = frame.copy()
    mapper = detection.get("mapper")
    if mapper is not None:
        draw_polygon(
            output,
            detection["paper_corners"],
            (0, 255, 0),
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
        cv2.line(
            output,
            integer_point(half_start),
            integer_point(half_end),
            (0, 0, 255),
            3,
        )

        for observation in detection.get("observations", []):
            piece_id = observation["piece_id"]
            color = PIECE_COLORS[piece_id % len(PIECE_COLORS)]
            image_polygon = [
                mapper.paper_to_image(point)
                for point in observation["polygon_mm"]
            ]
            draw_polygon(output, image_polygon, color, 2)
            draw_label(
                output,
                mapper.paper_to_image(observation["center_mm"]),
                "P{}".format(piece_id),
                color,
            )

        if detection.get("valid", False):
            for target in detection.get("target_polygons", []):
                piece_id = target["piece_id"]
                color = PIECE_COLORS[
                    piece_id % len(PIECE_COLORS)
                ]
                target_image = [
                    mapper.paper_to_image(point)
                    for point in target["polygon_mm"]
                ]
                draw_polygon(output, target_image, color, 2)
                draw_label(
                    output,
                    polygon_center_mean(target_image),
                    "P{}".format(piece_id),
                    color,
                )

    state = "PASS" if (
        detection.get("valid", False)
        and stability["ready"]
    ) else "FAIL"
    status = (
        "{} {} {} pieces={} stable={}/{} score={:.1f}"
    ).format(
        random_puzzle.BUILD_NAME,
        state,
        detection.get("reason", "-"),
        len(detection.get("observations", [])),
        stability["count"],
        core.STABLE_REQUIRED_FRAMES,
        detection.get("score", 0.0),
    )
    cv2.rectangle(
        output,
        (0, 0),
        (core.DETECT_WIDTH - 1, 30),
        (0, 0, 0),
        -1,
    )
    cv2.putText(
        output,
        status,
        (8, 21),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (0, 255, 0) if state == "PASS" else (0, 0, 255),
        2,
    )
    if detection.get("valid", False):
        detail = (
            "{:.1f}x{:.1f}mm fill={:.3f} side={:.3f} nodes={}"
        ).format(
            detection["target_width_mm"],
            detection["target_height_mm"],
            detection["fill_ratio"],
            detection["minimum_side_coverage"],
            detection["search_nodes"],
        )
        cv2.rectangle(
            output,
            (0, 31),
            (core.DETECT_WIDTH - 1, 55),
            (0, 0, 0),
            -1,
        )
        cv2.putText(
            output,
            detail,
            (8, 49),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 255, 255),
            1,
        )
    return output


def polygon_center_mean(polygon):
    return (
        sum(point[0] for point in polygon) / len(polygon),
        sum(point[1] for point in polygon) / len(polygon),
    )


def validate_image(
    path, expected_count=None, require_divider=False
):
    frame = read_image_unicode(path)
    if frame is None:
        return False, "READ_FAILED", None, None
    if (
        frame.shape[1] != core.DETECT_WIDTH
        or frame.shape[0] != core.DETECT_HEIGHT
    ):
        frame = cv2.resize(
            frame,
            (core.DETECT_WIDTH, core.DETECT_HEIGHT),
        )

    previous_ticks_ms = random_puzzle.ticks_ms
    clock = VirtualClock(15)
    random_puzzle.ticks_ms = clock.ticks_ms
    try:
        solver = random_puzzle.RandomWhitePuzzleSolver()
        detection = None
        stability = None
        frame_count = (
            core.STABLE_REQUIRED_FRAMES
            + core.PAPER_DETECT_INTERVAL
        )
        for frame_number in range(frame_count):
            clock.set_frame(frame_number)
            detection, stability = solver.process(
                frame,
                frame_number,
            )

        piece_count = len(detection.get("observations", []))
        expected_ok = (
            expected_count is None
            or (
                piece_count == expected_count
                and (
                    not require_divider
                    or detection.get("divider_valid", False)
                )
            )
        )
        passed = (
            detection.get("valid", False)
            and stability["ready"]
            and solver.plan_ready()
            and random_puzzle.MIN_PIECE_COUNT
            <= piece_count
            <= random_puzzle.MAX_PIECE_COUNT
            and expected_ok
        )
        annotated = draw_result(frame, detection, stability)
        return (
            passed,
            detection.get("reason", "-"),
            detection,
            annotated,
        )
    finally:
        random_puzzle.ticks_ms = previous_ticks_ms


def make_jittered_frame(base, generator):
    transform = np.float32([
        [1.0, 0.0, generator.uniform(-1.5, 1.5)],
        [0.0, 1.0, generator.uniform(-1.0, 1.0)],
    ])
    frame = cv2.warpAffine(
        base,
        transform,
        (core.DETECT_WIDTH, core.DETECT_HEIGHT),
        borderMode=cv2.BORDER_REFLECT,
    )
    noise = generator.normal(0.0, 2.0, frame.shape)
    brightness = generator.uniform(-4.0, 4.0)
    return np.clip(
        frame.astype(np.float32) + noise + brightness,
        0,
        255,
    ).astype(np.uint8)


def validate_jitter_sequence(
    path, fps, frame_count=120, expected_count=None
):
    frame = read_image_unicode(path)
    if frame is None:
        return False, {"reason": "READ_FAILED"}
    frame = cv2.resize(
        frame, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    generator = np.random.default_rng(314159)
    previous_ticks_ms = random_puzzle.ticks_ms
    clock = VirtualClock(fps)
    random_puzzle.ticks_ms = clock.ticks_ms
    try:
        solver = random_puzzle.RandomWhitePuzzleSolver()
        valid_frames = 0
        first_ready = None
        states = {}
        ready_flags = []
        plan_changes = 0
        detection = {}
        for frame_number in range(frame_count):
            clock.set_frame(frame_number)
            detection, stability = solver.process(
                make_jittered_frame(frame, generator),
                frame_number,
            )
            state = detection.get("solver_state", "PAPER")
            states[state] = states.get(state, 0) + 1
            if detection.get("valid", False):
                valid_frames += 1
            if detection.get("plan_changed", False):
                plan_changes += 1
            ready_flags.append(stability["ready"])
            if stability["ready"] and first_ready is None:
                first_ready = frame_number

        final_plan_ready = solver.plan_ready()
        ready_frames = sum(ready_flags)
        if first_ready is None:
            ready_ratio = 0.0
            max_ready_gap = frame_count
        else:
            after_ready = ready_flags[first_ready:]
            ready_ratio = sum(after_ready) / len(after_ready)
            max_ready_gap = 0
            current_gap = 0
            for ready in after_ready:
                if ready:
                    current_gap = 0
                else:
                    current_gap += 1
                    max_ready_gap = max(
                        max_ready_gap, current_gap
                    )

        piece_count = len(detection.get("observations", []))
        expected_ok = (
            expected_count is None
            or piece_count == expected_count
        )
        passed = (
            final_plan_ready
            and valid_frames >= int(frame_count * 0.90)
            and first_ready is not None
            and first_ready <= 20
            and ready_ratio >= JITTER_READY_RATIO_MIN
            and max_ready_gap <= JITTER_MAX_READY_GAP
            and expected_ok
        )
        return passed, {
            "fps": fps,
            "valid_frames": valid_frames,
            "ready_frames": ready_frames,
            "ready_ratio": ready_ratio,
            "max_ready_gap": max_ready_gap,
            "first_ready": first_ready,
            "plan_changes": plan_changes,
            "states": states,
        }
    finally:
        random_puzzle.ticks_ms = previous_ticks_ms


def synthetic_partition(piece_count, width, height, generator):
    split_x = generator.uniform(0.30, 0.55) * width
    left_y = generator.uniform(0.30, 0.65) * height
    right_y = generator.uniform(0.30, 0.65) * height
    if piece_count == 2:
        top_x = generator.uniform(0.25, 0.60) * width
        bottom_x = generator.uniform(0.25, 0.60) * width
        return [
            [
                (0.0, 0.0),
                (top_x, 0.0),
                (bottom_x, height),
                (0.0, height),
            ],
            [
                (top_x, 0.0),
                (width, 0.0),
                (width, height),
                (bottom_x, height),
            ],
        ]
    if piece_count == 3:
        return [
            [
                (0.0, 0.0),
                (split_x, 0.0),
                (split_x, height),
                (0.0, height),
            ],
            [
                (split_x, 0.0),
                (width, 0.0),
                (width, right_y),
                (split_x, left_y),
            ],
            [
                (split_x, left_y),
                (width, right_y),
                (width, height),
                (split_x, height),
            ],
        ]
    return [
        [
            (0.0, 0.0),
            (split_x, 0.0),
            (split_x, left_y),
            (0.0, left_y),
        ],
        [
            (0.0, left_y),
            (split_x, left_y),
            (split_x, height),
            (0.0, height),
        ],
        [
            (split_x, 0.0),
            (width, 0.0),
            (width, right_y),
            (split_x, right_y),
        ],
        [
            (split_x, right_y),
            (width, right_y),
            (width, height),
            (split_x, height),
        ],
    ]


def synthetic_observations(polygons, jitter_mm, generator):
    observations = []
    for polygon in polygons:
        angle = math.radians(generator.uniform(-180.0, 180.0))
        cosine = math.cos(angle)
        sine = math.sin(angle)
        offset_x = generator.uniform(10.0, 190.0)
        offset_y = generator.uniform(10.0, 130.0)
        transformed = core.ensure_clockwise([
            (
                cosine * point[0]
                - sine * point[1]
                + offset_x
                + generator.uniform(-jitter_mm, jitter_mm),
                sine * point[0]
                + cosine * point[1]
                + offset_y
                + generator.uniform(-jitter_mm, jitter_mm),
            )
            for point in polygon
        ])
        safe_point, clearance = core.safest_polygon_point(
            transformed
        )
        observations.append({
            "piece_id": None,
            "polygon_mm": transformed,
            "center_mm": core.polygon_centroid(transformed),
            "safe_point_mm": safe_point,
            "clearance_mm": clearance,
            "area_mm2": core.polygon_area(transformed),
            "edge_lengths_mm": [
                random_puzzle.edge_length(transformed, edge_index)
                for edge_index in range(len(transformed))
            ],
        })
    observations.sort(
        key=lambda observation: observation["area_mm2"],
        reverse=True,
    )
    for piece_id, observation in enumerate(observations):
        observation["piece_id"] = piece_id
    return observations


def validate_geometry_result(result, observations):
    if not result.get("valid", False):
        return False, result.get("reason", "INVALID")

    piece_count = len(observations)
    jobs = result.get("jobs", [])
    targets = result.get("target_polygons", [])
    expected_ids = list(range(piece_count))
    job_ids = sorted(job.get("piece_id", -1) for job in jobs)
    target_ids = sorted(
        target.get("piece_id", -1) for target in targets
    )
    if (
        len(jobs) != piece_count
        or len(targets) != piece_count
        or job_ids != expected_ids
        or target_ids != expected_ids
    ):
        return False, "INCOMPLETE_OUTPUT"

    target_by_id = {
        target["piece_id"]: target["polygon_mm"]
        for target in targets
    }
    job_by_id = {job["piece_id"]: job for job in jobs}
    all_points = [
        point for polygon in target_by_id.values()
        for point in polygon
    ]
    min_x = min(point[0] for point in all_points)
    max_x = max(point[0] for point in all_points)
    min_y = min(point[1] for point in all_points)
    max_y = max(point[1] for point in all_points)
    width = result.get("target_width_mm", 0.0)
    height = result.get("target_height_mm", 0.0)
    if (
        abs((max_x - min_x) - width) > 0.15
        or abs((max_y - min_y) - height) > 0.15
    ):
        return False, "TARGET_SPAN"
    if (
        min_x < -0.5
        or max_x > core.A4_WIDTH_MM + 0.5
        or min_y < core.A4_HALF_Y_MM - 0.5
        or max_y > core.A4_HEIGHT_MM + 0.5
    ):
        return False, "TARGET_OUTSIDE_LOWER_HALF"

    for observation in observations:
        piece_id = observation["piece_id"]
        target_polygon = target_by_id[piece_id]
        job = job_by_id[piece_id]
        source_area = observation["area_mm2"]
        target_area = core.polygon_area(target_polygon)
        if abs(target_area - source_area) / max(
            source_area, 1e-6
        ) > 0.002:
            return False, "PIECE_SHAPE_CHANGED"
        if core.distance(
            job["pick_mm"], observation["safe_point_mm"]
        ) > 0.02:
            return False, "PICK_POINT_CHANGED"
        source_polygon = observation["polygon_mm"]
        if len(source_polygon) != len(target_polygon):
            return False, "TARGET_VERTEX_COUNT"
        angle = math.radians(job["rotation_deg"])
        cosine = math.cos(angle)
        sine = math.sin(angle)
        pick_x, pick_y = job["pick_mm"]
        place_x, place_y = job["place_mm"]
        reconstructed = []
        for source_x, source_y in source_polygon:
            relative_x = source_x - pick_x
            relative_y = source_y - pick_y
            reconstructed.append((
                place_x
                + cosine * relative_x
                - sine * relative_y,
                place_y
                + sine * relative_x
                + cosine * relative_y,
            ))
        maximum_rigid_error = max(
            core.distance(rebuilt, target)
            for rebuilt, target in zip(
                reconstructed, target_polygon
            )
        )
        if maximum_rigid_error > 0.05:
            return False, "JOB_RIGID_TRANSFORM"
        if not core.point_in_polygon(
            job["place_mm"], target_polygon
        ):
            return False, "PLACE_POINT_OUTSIDE_TARGET"

    rectangle_area = width * height
    expected_fill = sum(
        observation["area_mm2"] for observation in observations
    ) / max(rectangle_area, 1e-6)
    if abs(
        expected_fill - result.get("fill_ratio", 0.0)
    ) > 0.002:
        return False, "FILL_RATIO_MISMATCH"
    if not (
        random_puzzle.MIN_TARGET_LONG_MM - 5.0
        <= width
        <= random_puzzle.MAX_TARGET_LONG_MM + 5.0
        and random_puzzle.MIN_TARGET_SHORT_MM - 5.0
        <= height
        <= random_puzzle.MAX_TARGET_SHORT_MM + 5.0
    ):
        return False, "TARGET_DIMENSION"
    return True, "OK"


def validate_synthetic_geometry(cases_per_bucket=10):
    generator = stdlib_random.Random(20260731)
    failures = []
    total = 0
    passed = 0
    for piece_count in (2, 3, 4):
        for jitter_mm in (0.0, 0.5, 1.0, 1.5):
            for case_index in range(cases_per_bucket):
                width = generator.uniform(90.0, 118.0)
                height = generator.uniform(52.0, 86.0)
                observations = synthetic_observations(
                    synthetic_partition(
                        piece_count, width, height, generator
                    ),
                    jitter_mm,
                    generator,
                )
                result = random_puzzle.RandomGeometryMatcher().solve(
                    observations, case_index
                )
                total += 1
                consistent, failure_reason = (
                    validate_geometry_result(result, observations)
                )
                if consistent:
                    passed += 1
                else:
                    failures.append({
                        "pieces": piece_count,
                        "jitter_mm": jitter_mm,
                        "width_mm": width,
                        "height_mm": height,
                        "nodes": result.get("search_nodes", 0),
                        "reason": failure_reason,
                    })
    return passed == total, {
        "passed": passed,
        "total": total,
        "failures": failures,
    }


def paper_area_fraction(corners):
    polygon = np.array(corners, dtype=np.float32).reshape((-1, 1, 2))
    return abs(float(cv2.contourArea(polygon))) / float(
        core.DETECT_WIDTH * core.DETECT_HEIGHT
    )


def validate_paper_only(path):
    frame = read_image_unicode(path)
    if frame is None:
        return False, {"reason": "READ_FAILED"}
    frame = cv2.resize(
        frame, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    paper = core.BlackPaperDetector().detect(
        cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    )
    if paper is None:
        return False, {"reason": "NO_A4"}

    area_fraction = paper_area_fraction(paper["corners"])
    divider_offset = abs(
        paper.get("divider_y_mm", 0.0) - core.A4_HALF_Y_MM
    )
    direct_ok = (
        area_fraction >= 0.45
        and paper.get("divider_valid", False)
        and divider_offset <= core.PAPER_DIVIDER_MAX_OFFSET_MM
        and paper.get("divider_coverage", 0.0)
        >= core.PAPER_DIVIDER_MIN_COVERAGE
    )

    previous_ticks_ms = random_puzzle.ticks_ms
    clock = VirtualClock(15)
    random_puzzle.ticks_ms = clock.ticks_ms
    try:
        solver = random_puzzle.RandomWhitePuzzleSolver()
        detection = {}
        for frame_number in range(16):
            clock.set_frame(frame_number)
            detection, _ = solver.process(frame, frame_number)
        no_false_plan = (
            detection.get("paper_valid", False)
            and not detection.get("valid", False)
            and len(detection.get("observations", [])) == 0
            and not solver.plan_ready()
        )
    finally:
        random_puzzle.ticks_ms = previous_ticks_ms

    return direct_ok and no_false_plan, {
        "source": paper.get("paper_source", "-"),
        "area_fraction": area_fraction,
        "divider_y_mm": paper.get("divider_y_mm", 0.0),
        "divider_width_mm": paper.get("divider_width_mm", 0.0),
        "divider_coverage": paper.get("divider_coverage", 0.0),
        "no_false_plan": no_false_plan,
    }


def validate_synthetic_dividers(path, thicknesses=(2, 6, 10)):
    frame = read_image_unicode(path)
    if frame is None:
        return False, [{"reason": "READ_FAILED"}]
    frame = cv2.resize(
        frame, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    detector = core.BlackPaperDetector()
    baseline = detector.detect(
        cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    )
    if baseline is None:
        return False, [{"reason": "NO_BASELINE_A4"}]

    baseline_corners = baseline["corners"]
    baseline_area = paper_area_fraction(baseline_corners)
    mapper = core.PaperMapper(baseline_corners)
    line_start = integer_point(mapper.paper_to_image((
        0.0, core.A4_HALF_Y_MM
    )))
    line_end = integer_point(mapper.paper_to_image((
        core.A4_WIDTH_MM, core.A4_HALF_Y_MM
    )))
    cases = []
    all_passed = True
    for thickness in thicknesses:
        synthetic = frame.copy()
        cv2.line(
            synthetic,
            line_start,
            line_end,
            (245, 245, 245),
            thickness,
        )
        detected = detector.detect(
            cv2.cvtColor(synthetic, cv2.COLOR_BGR2GRAY)
        )
        if detected is None:
            cases.append({
                "thickness_px": thickness,
                "passed": False,
                "reason": "NO_A4",
            })
            all_passed = False
            continue
        corner_error = max(
            core.distance(first, second)
            for first, second in zip(
                baseline_corners, detected["corners"]
            )
        )
        area_ratio = (
            paper_area_fraction(detected["corners"])
            / max(baseline_area, 1e-6)
        )
        passed = (
            detected.get("divider_valid", False)
            and corner_error <= 8.0
            and area_ratio >= 0.90
        )
        cases.append({
            "thickness_px": thickness,
            "passed": passed,
            "source": detected.get("paper_source", "-"),
            "corner_error_px": corner_error,
            "area_ratio": area_ratio,
            "divider_width_mm": detected.get(
                "divider_width_mm", 0.0
            ),
            "divider_end_coverage": detected.get(
                "divider_end_coverage", 0.0
            ),
            "divider_gap_fraction": detected.get(
                "divider_gap_fraction", 1.0
            ),
        })
        all_passed = all_passed and passed

    fragmented = frame.copy()
    cv2.line(
        fragmented,
        line_start,
        line_end,
        (45, 45, 45),
        16,
    )
    left_end = integer_point(mapper.paper_to_image((
        core.A4_WIDTH_MM * 0.35,
        core.A4_HALF_Y_MM,
    )))
    right_start = integer_point(mapper.paper_to_image((
        core.A4_WIDTH_MM * 0.65,
        core.A4_HALF_Y_MM,
    )))
    cv2.line(
        fragmented,
        line_start,
        left_end,
        (245, 245, 245),
        6,
    )
    cv2.line(
        fragmented,
        right_start,
        line_end,
        (245, 245, 245),
        6,
    )
    fragmented_detection = detector.detect(
        cv2.cvtColor(fragmented, cv2.COLOR_BGR2GRAY)
    )
    fragmented_passed = (
        fragmented_detection is not None
        and not fragmented_detection.get("divider_valid", False)
    )
    cases.append({
        "case": "FRAGMENTED_30_PERCENT_GAP",
        "passed": fragmented_passed,
        "source": (
            "-" if fragmented_detection is None
            else fragmented_detection.get("paper_source", "-")
        ),
        "coverage": (
            0.0 if fragmented_detection is None
            else fragmented_detection.get("divider_coverage", 0.0)
        ),
        "end_coverage": (
            0.0 if fragmented_detection is None
            else fragmented_detection.get(
                "divider_end_coverage", 0.0
            )
        ),
        "gap_fraction": (
            1.0 if fragmented_detection is None
            else fragmented_detection.get(
                "divider_gap_fraction", 1.0
            )
        ),
    })
    all_passed = all_passed and fragmented_passed
    return all_passed, cases


def validate_half_paper_rejection(path):
    frame = read_image_unicode(path)
    if frame is None:
        return False, [{"reason": "READ_FAILED"}]
    frame = cv2.resize(
        frame, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    detector = core.BlackPaperDetector()
    baseline = detector.detect(
        cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    )
    if baseline is None:
        return False, [{"reason": "NO_BASELINE_A4"}]

    mapper = core.PaperMapper(baseline["corners"])
    half_ranges = (
        ("TOP_REMOVED", 0.0, core.A4_HALF_Y_MM),
        (
            "BOTTOM_REMOVED",
            core.A4_HALF_Y_MM,
            core.A4_HEIGHT_MM,
        ),
    )
    cases = []
    all_passed = True
    for name, start_y, end_y in half_ranges:
        synthetic = frame.copy()
        covered = np.array(
            [
                integer_point(mapper.paper_to_image((0.0, start_y))),
                integer_point(
                    mapper.paper_to_image((core.A4_WIDTH_MM, start_y))
                ),
                integer_point(
                    mapper.paper_to_image((core.A4_WIDTH_MM, end_y))
                ),
                integer_point(mapper.paper_to_image((0.0, end_y))),
            ],
            dtype=np.int32,
        )
        cv2.fillConvexPoly(synthetic, covered, (245, 245, 245))
        detected = detector.detect(
            cv2.cvtColor(synthetic, cv2.COLOR_BGR2GRAY)
        )
        passed = detected is None
        cases.append({
            "case": name,
            "passed": passed,
            "source": (
                "-" if detected is None
                else detected.get("paper_source", "-")
            ),
            "area_fraction": (
                0.0 if detected is None
                else paper_area_fraction(detected["corners"])
            ),
            "divider_valid": (
                False if detected is None
                else detected.get("divider_valid", False)
            ),
        })
        all_passed = all_passed and passed
    return all_passed, cases


def validate_plan_invalidation():
    class StubVision:
        def __init__(self, detection):
            self.detection = detection

        def process(self, _frame, _frame_number):
            return self.detection

    base_job = {
        "job_id": 0,
        "piece_id": 0,
        "pick_mm": (30.0, 40.0),
        "place_mm": (90.0, 210.0),
        "rotation_deg": 15.0,
        "clearance_mm": 8.0,
        "confidence": 900,
        "flags": 1,
    }
    base_detection = {
        "valid": True,
        "paper_valid": True,
        "plan_changed": False,
        "plan_provisional": False,
        "source_frame": 1,
        "confidence": 900,
        "cost": 1.0,
        "jobs": [base_job],
    }

    def exercise(solver):
        stub = StubVision(base_detection)
        solver.vision = stub
        for frame_number in range(core.STABLE_REQUIRED_FRAMES):
            _, stability = solver.process(None, frame_number)
        initially_ready = stability["ready"] and solver.plan_ready()

        changed = dict(base_detection)
        changed["plan_changed"] = True
        stub.detection = changed
        _, changed_stability = solver.process(
            None, core.STABLE_REQUIRED_FRAMES
        )
        changed_cleared = (
            not changed_stability["ready"]
            and changed_stability["count"] == 1
            and solver.cached_plan is None
            and not solver.plan_ready()
        )

        stub.detection = base_detection
        for offset in range(1, core.STABLE_REQUIRED_FRAMES):
            solver.process(
                None, core.STABLE_REQUIRED_FRAMES + offset
            )
        restabilized = solver.plan_ready()

        provisional = dict(base_detection)
        provisional["plan_provisional"] = True
        stub.detection = provisional
        _, provisional_stability = solver.process(None, 20)
        provisional_cleared = (
            not provisional_stability["ready"]
            and provisional_stability["count"] == 0
            and solver.cached_plan is None
            and not solver.plan_ready()
        )
        return {
            "initially_ready": initially_ready,
            "changed_cleared": changed_cleared,
            "restabilized": restabilized,
            "provisional_cleared": provisional_cleared,
        }

    fixed = exercise(core.BasicFixedPuzzleSolver())
    random_result = exercise(random_puzzle.RandomWhitePuzzleSolver())
    passed = all(fixed.values()) and all(random_result.values())
    return passed, {"fixed": fixed, "random": random_result}


def validate_cache_expiry(path):
    frame = read_image_unicode(path)
    if frame is None:
        return False, {"reason": "READ_FAILED"}
    frame = cv2.resize(
        frame, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    blank = np.full_like(frame, 245)
    previous_ticks_ms = random_puzzle.ticks_ms
    clock = VirtualClock(15)
    random_puzzle.ticks_ms = clock.ticks_ms
    try:
        solver = random_puzzle.RandomWhitePuzzleSolver()
        initial_frames = 16
        for frame_number in range(initial_frames):
            clock.set_frame(frame_number)
            detection, _ = solver.process(frame, frame_number)
        initial_ready = solver.plan_ready()

        expired_at = None
        for offset in range(80):
            frame_number = initial_frames + offset
            clock.set_frame(frame_number)
            detection, _ = solver.process(blank, frame_number)
            if (
                not detection.get("paper_valid", False)
                and not solver.plan_ready()
            ):
                expired_at = offset
                break
        passed = (
            initial_ready
            and expired_at is not None
            and solver.cached_plan is None
            and not solver.plan_ready()
        )
        return passed, {
            "initial_ready": initial_ready,
            "expired_after_frames": expired_at,
            "final_reason": detection.get("reason", "-"),
            "cached_plan_cleared": solver.cached_plan is None,
        }
    finally:
        random_puzzle.ticks_ms = previous_ticks_ms


def validate_scene_transition(
    first_path, second_path, expected_second_count
):
    first = read_image_unicode(first_path)
    second = read_image_unicode(second_path)
    if first is None or second is None:
        return False, {"reason": "READ_FAILED"}
    first = cv2.resize(
        first, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    second = cv2.resize(
        second, (core.DETECT_WIDTH, core.DETECT_HEIGHT)
    )
    previous_ticks_ms = random_puzzle.ticks_ms
    clock = VirtualClock(15)
    random_puzzle.ticks_ms = clock.ticks_ms
    try:
        solver = random_puzzle.RandomWhitePuzzleSolver()
        initial_frames = 16
        for frame_number in range(initial_frames):
            clock.set_frame(frame_number)
            first_detection, _ = solver.process(
                first, frame_number
            )
        initial_ready = solver.plan_ready()
        initial_count = len(
            first_detection.get("observations", [])
        )

        invalidated_at = None
        final_detection = {}
        final_stability = {"ready": False}
        for offset in range(30):
            frame_number = initial_frames + offset
            clock.set_frame(frame_number)
            final_detection, final_stability = solver.process(
                second, frame_number
            )
            if invalidated_at is None and not solver.plan_ready():
                invalidated_at = offset
        final_count = len(
            final_detection.get("observations", [])
        )
        passed = (
            initial_ready
            and initial_count != expected_second_count
            and invalidated_at is not None
            and invalidated_at <= 5
            and final_detection.get("valid", False)
            and final_stability["ready"]
            and solver.plan_ready()
            and final_count == expected_second_count
        )
        return passed, {
            "initial_ready": initial_ready,
            "initial_count": initial_count,
            "invalidated_after_frames": invalidated_at,
            "final_count": final_count,
            "final_ready": solver.plan_ready(),
            "final_state": final_detection.get(
                "solver_state", "-"
            ),
        }
    finally:
        random_puzzle.ticks_ms = previous_ticks_ms


def is_uuid_stem(stem):
    if (
        len(stem) != 36
        or stem[8] != "-"
        or stem[13] != "-"
        or stem[18] != "-"
        or stem[23] != "-"
    ):
        return False
    try:
        int(stem.replace("-", ""), 16)
    except ValueError:
        return False
    return True


def expected_piece_count(name):
    stem = os.path.splitext(name)[0].lower()
    if stem in REAL_CAPTURE_EXPECTED_COUNTS:
        return REAL_CAPTURE_EXPECTED_COUNTS[stem]
    if not is_uuid_stem(stem):
        for suffix, count in (
            LEGACY_EXPECTED_COUNTS_BY_SUFFIX.items()
        ):
            if stem.endswith(suffix):
                return count
    return None


def is_random_image(name):
    lower_name = name.lower()
    stem = os.path.splitext(lower_name)[0]
    if not lower_name.endswith(IMAGE_EXTENSIONS):
        return False
    return (
        lower_name.startswith("random")
        or is_uuid_stem(stem)
        or name.startswith("随机")
    )


def show_result_window(image_name, annotated):
    window_title = "{} - {}".format(
        WINDOW_TITLE_PREFIX, image_name
    )
    cv2.namedWindow(window_title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(
        window_title,
        core.DETECT_WIDTH,
        core.DETECT_HEIGHT,
    )
    cv2.imshow(window_title, annotated)
    print("[VIEW] press any key or close the image window to continue")
    while True:
        key = cv2.waitKey(50)
        if key >= 0:
            break
        try:
            visible = cv2.getWindowProperty(
                window_title,
                cv2.WND_PROP_VISIBLE,
            )
        except cv2.error:
            break
        if visible < 1:
            break
    cv2.destroyWindow(window_title)


def main():
    show_windows = "--no-window" not in sys.argv[1:]
    run_stress = "--stress" in sys.argv[1:]
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    image_names = sorted(
        name
        for name in os.listdir(TEST_DIR)
        if is_random_image(name)
    )
    if not image_names:
        print("[ERROR] no random images in {}".format(TEST_DIR))
        return 2

    failed = 0
    previews = []
    for image_index, image_name in enumerate(image_names, start=1):
        input_path = os.path.join(TEST_DIR, image_name)
        image_stem = os.path.splitext(image_name)[0].lower()
        expected_count = expected_piece_count(image_name)
        require_divider = image_stem in REAL_CAPTURE_EXPECTED_COUNTS
        passed, reason, detection, annotated = validate_image(
            input_path, expected_count, require_divider
        )
        output_path = os.path.join(
            OUTPUT_DIR,
            "random_{:03d}_result.png".format(image_index),
        )
        if annotated is not None:
            write_image_unicode(output_path, annotated)
            previews.append((image_name, annotated))

        if detection is None:
            piece_count = 0
            score = 0.0
            dimensions = "-"
            nodes = 0
            paper_source = "-"
            divider_valid = False
        else:
            piece_count = len(
                detection.get("observations", [])
            )
            score = detection.get("score", 0.0)
            dimensions = "{:.1f}x{:.1f}".format(
                detection.get("target_width_mm", 0.0),
                detection.get("target_height_mm", 0.0),
            )
            nodes = detection.get("search_nodes", 0)
            paper_source = detection.get("paper_source", "-")
            divider_valid = detection.get("divider_valid", False)
        print(
            "[{}] #{} name={} reason={} pieces={} expected={} "
            "source={} line={} size={} score={:.2f} nodes={} "
            "output={}".format(
                "PASS" if passed else "FAIL",
                image_index,
                image_name,
                reason,
                piece_count,
                expected_count,
                paper_source,
                divider_valid,
                dimensions,
                score,
                nodes,
                output_path,
            )
        )
        if not passed:
            failed += 1

    print("[SUMMARY] total={} passed={} failed={}".format(
        len(image_names),
        len(image_names) - failed,
        failed,
    ))
    for paper_name in PAPER_ONLY_IMAGES:
        paper_passed, paper = validate_paper_only(
            os.path.join(TEST_DIR, paper_name)
        )
        print(
            "[{}] PAPER name={} source={} area={:.3f} "
            "line_y={:.1f} width={:.1f} coverage={:.2f} "
            "no_plan={}".format(
                "PASS" if paper_passed else "FAIL",
                paper_name,
                paper.get("source", "-"),
                paper.get("area_fraction", 0.0),
                paper.get("divider_y_mm", 0.0),
                paper.get("divider_width_mm", 0.0),
                paper.get("divider_coverage", 0.0),
                paper.get("no_false_plan", False),
            )
        )
        if not paper_passed:
            failed += 1

    if run_stress:
        legacy_names = [
            name for name in image_names
            if not is_uuid_stem(
                os.path.splitext(name)[0].lower()
            )
        ]
        real_names = [
            name for name in image_names
            if os.path.splitext(name)[0].lower()
            in REAL_CAPTURE_EXPECTED_COUNTS
        ]
        for image_index, image_name in enumerate(
            image_names, start=1
        ):
            image_stem = os.path.splitext(image_name)[0].lower()
            expected_count = expected_piece_count(image_name)
            for fps in JITTER_FPS_VALUES:
                stress_passed, stress = validate_jitter_sequence(
                    os.path.join(TEST_DIR, image_name),
                    fps,
                    expected_count=expected_count,
                )
                print(
                    "[{}] JITTER #{} fps={} valid={}/120 "
                    "ready={} ratio={:.3f} gap={} first={} "
                    "changes={} states={}".format(
                        "PASS" if stress_passed else "FAIL",
                        image_index,
                        fps,
                        stress.get("valid_frames", 0),
                        stress.get("ready_frames", 0),
                        stress.get("ready_ratio", 0.0),
                        stress.get("max_ready_gap", 0),
                        stress.get("first_ready"),
                        stress.get("plan_changes", 0),
                        stress.get("states", {}),
                    )
                )
                if not stress_passed:
                    failed += 1
        for paper_name in PAPER_ONLY_IMAGES:
            half_passed, half_cases = validate_half_paper_rejection(
                os.path.join(TEST_DIR, paper_name)
            )
            print(
                "[{}] HALF_PAPER name={} cases={}".format(
                    "PASS" if half_passed else "FAIL",
                    paper_name,
                    half_cases,
                )
            )
            if not half_passed:
                failed += 1

        invalidation_passed, invalidation = (
            validate_plan_invalidation()
        )
        print("[{}] PLAN_INVALIDATION {}".format(
            "PASS" if invalidation_passed else "FAIL", invalidation
        ))
        if not invalidation_passed:
            failed += 1


        for image_name in legacy_names:
            divider_passed, divider_cases = (
                validate_synthetic_dividers(
                    os.path.join(TEST_DIR, image_name)
                )
            )
            print(
                "[{}] DIVIDER name={} cases={}".format(
                    "PASS" if divider_passed else "FAIL",
                    image_name,
                    divider_cases,
                )
            )
            if not divider_passed:
                failed += 1

        if real_names:
            cache_passed, cache = validate_cache_expiry(
                os.path.join(TEST_DIR, real_names[0])
            )
            print(
                "[{}] CACHE_EXPIRY {}".format(
                    "PASS" if cache_passed else "FAIL", cache
                )
            )
            if not cache_passed:
                failed += 1

        if legacy_names and real_names:
            transition_first = next(
                (
                    name for name in legacy_names
                    if name.lower().endswith("1.png")
                ),
                legacy_names[0],
            )
            transition_second = next(
                (
                    name for name in real_names
                    if REAL_CAPTURE_EXPECTED_COUNTS[
                        os.path.splitext(name)[0].lower()
                    ] == 3
                ),
                real_names[0],
            )
            expected_second_count = REAL_CAPTURE_EXPECTED_COUNTS[
                os.path.splitext(transition_second)[0].lower()
            ]
            transition_passed, transition = (
                validate_scene_transition(
                    os.path.join(TEST_DIR, transition_first),
                    os.path.join(TEST_DIR, transition_second),
                    expected_second_count,
                )
            )
            print(
                "[{}] TRANSITION {} -> {} {}".format(
                    "PASS" if transition_passed else "FAIL",
                    transition_first,
                    transition_second,
                    transition,
                )
            )
            if not transition_passed:
                failed += 1

        geometry_passed, geometry = validate_synthetic_geometry()
        print(
            "[{}] GEOMETRY passed={}/{} failures={}".format(
                "PASS" if geometry_passed else "FAIL",
                geometry["passed"],
                geometry["total"],
                geometry["failures"][:5],
            )
        )
        if not geometry_passed:
            failed += 1
    if show_windows:
        for image_name, annotated in previews:
            show_result_window(image_name, annotated)
        cv2.destroyAllWindows()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
