"""Offline validation for every image in K230/test_images."""

import os
import sys

import cv2
import numpy as np

import fixed_puzzle_task1 as puzzle


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
TEST_DIR = os.path.join(ROOT_DIR, "test_images")
TASK1_DIR = os.path.join(ROOT_DIR, "task1")
OUTPUT_DIR = os.path.join(ROOT_DIR, "validation_output")
IMAGE_EXTENSIONS = (".png", ".jpg", ".jpeg", ".bmp")
WINDOW_TITLE_PREFIX = "K230 Puzzle Validation"

PIECE_COLORS = (
    (0, 220, 255),
    (255, 220, 0),
    (255, 64, 255),
    (64, 255, 64),
)


def integer_point(point):
    return int(round(point[0])), int(round(point[1]))


def draw_polygon(frame, points, color, thickness=2):
    polygon = np.array(
        [integer_point(point) for point in points], dtype=np.int32
    ).reshape((-1, 1, 2))
    cv2.polylines(frame, [polygon], True, color, thickness)


def draw_result(frame, detection, stability):
    output = frame.copy()
    mapper = detection.get("mapper")
    if mapper is not None:
        draw_polygon(output, detection["paper_corners"], (0, 255, 0), 2)

        line_y_mm = detection.get(
            "divider_line_y_mm", puzzle.A4_HALF_Y_MM
        )
        half_line = (
            mapper.paper_to_image((0.0, line_y_mm)),
            mapper.paper_to_image((puzzle.A4_WIDTH_MM, line_y_mm)),
        )
        cv2.line(
            output,
            integer_point(half_line[0]),
            integer_point(half_line[1]),
            (0, 0, 255),
            3,
        )

        if detection.get("valid", False):
            for template in puzzle.FIXED_TEMPLATES:
                target = [
                    mapper.paper_to_image((
                        puzzle.TARGET_X_MM + point[0],
                        puzzle.TARGET_Y_MM + point[1],
                    ))
                    for point in template["polygon"]
                ]
                draw_polygon(output, target, (255, 255, 0), 2)
                target_label = integer_point(
                    mapper.paper_to_image((
                        puzzle.TARGET_X_MM + template["safe_point"][0],
                        puzzle.TARGET_Y_MM + template["safe_point"][1],
                    ))
                )
                cv2.putText(
                    output,
                    "P{}".format(template["piece_id"]),
                    (target_label[0] - 10, target_label[1] + 7),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    PIECE_COLORS[template["piece_id"]],
                    2,
                )

        for observation in detection.get("observations", []):
            piece_id = observation.get("piece_id")
            color = (
                PIECE_COLORS[piece_id]
                if piece_id is not None else (0, 0, 255)
            )
            image_polygon = [
                mapper.paper_to_image(point)
                for point in observation["polygon_mm"]
            ]
            draw_polygon(output, image_polygon, color, 2)
            center = integer_point(
                mapper.paper_to_image(observation["center_mm"])
            )
            label = "P{}".format(piece_id) if piece_id is not None else "?"
            cv2.putText(
                output,
                label,
                center,
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                color,
                2,
            )

    state = "PASS" if (
        detection.get("valid", False) and stability["ready"]
    ) else "FAIL"
    status = "{} {} {} pieces={} stable={}/{}".format(
        puzzle.BUILD_NAME,
        state,
        detection.get("reason", "-"),
        len(detection.get("observations", [])),
        stability["count"],
        puzzle.STABLE_REQUIRED_FRAMES,
    )
    cv2.rectangle(output, (0, 0), (puzzle.DETECT_WIDTH - 1, 30), (0, 0, 0), -1)
    cv2.putText(
        output,
        status,
        (8, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0) if state == "PASS" else (0, 0, 255),
        2,
    )
    return output


def validate_image(path):
    frame = cv2.imread(path)
    if frame is None:
        return False, "READ_FAILED", None, None
    if frame.shape[1] != puzzle.DETECT_WIDTH or frame.shape[0] != puzzle.DETECT_HEIGHT:
        frame = cv2.resize(
            frame, (puzzle.DETECT_WIDTH, puzzle.DETECT_HEIGHT)
        )

    solver = puzzle.BasicFixedPuzzleSolver()
    detection = None
    stability = None
    frame_count = puzzle.STABLE_REQUIRED_FRAMES + puzzle.PAPER_DETECT_INTERVAL
    for frame_number in range(frame_count):
        detection, stability = solver.process(frame, frame_number)

    piece_ids = sorted(
        observation.get("piece_id")
        for observation in detection.get("observations", [])
        if observation.get("piece_id") is not None
    )
    passed = (
        detection.get("valid", False)
        and stability["ready"]
        and solver.plan_ready()
        and piece_ids == [0, 1, 2, 3]
    )
    annotated = draw_result(frame, detection, stability)
    return passed, detection.get("reason", "-"), detection, annotated


def show_result_window(image_name, annotated):
    window_title = "{} - {}".format(WINDOW_TITLE_PREFIX, image_name)
    cv2.namedWindow(window_title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(
        window_title, puzzle.DETECT_WIDTH, puzzle.DETECT_HEIGHT
    )
    cv2.imshow(window_title, annotated)
    print("[VIEW] press any key or close the image window to continue")
    while True:
        key = cv2.waitKey(50)
        if key >= 0:
            break
        try:
            visible = cv2.getWindowProperty(
                window_title, cv2.WND_PROP_VISIBLE
            )
        except cv2.error:
            break
        if visible < 1:
            break
    cv2.destroyWindow(window_title)


def is_fixed_image(name):
    lower_name = name.lower()
    if not lower_name.endswith(IMAGE_EXTENSIONS):
        return False
    return (
        lower_name.startswith(("field_capture", "fixed"))
        and not (
        lower_name.startswith("random")
        or name.startswith("随机")
        )
    )


def diagnose_fixed_contours(path, detection):
    frame = cv2.imread(path)
    if frame is None or detection.get("mapper") is None:
        return
    if frame.shape[1] != puzzle.DETECT_WIDTH or frame.shape[0] != puzzle.DETECT_HEIGHT:
        frame = cv2.resize(frame, (puzzle.DETECT_WIDTH, puzzle.DETECT_HEIGHT))
    rectified = cv2.warpPerspective(
        frame,
        detection["mapper"].cv_image_to_rect,
        (puzzle.RECTIFIED_WIDTH, puzzle.RECTIFIED_HEIGHT),
        flags=cv2.INTER_LINEAR,
    )
    gray = cv2.cvtColor(rectified, cv2.COLOR_BGR2GRAY)
    otsu_value, _ = cv2.threshold(
        gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU
    )
    threshold = int(puzzle.clamp(
        int(otsu_value) + puzzle.WHITE_OTSU_MARGIN,
        puzzle.WHITE_GRAY_MIN,
        puzzle.WHITE_GRAY_MAX,
    ))
    mask = cv2.inRange(gray, (threshold,), (255,))
    mask = cv2.bitwise_and(mask, puzzle.WhitePieceDetector().source_mask)
    divider_y = detection.get("divider_y_mm")
    if detection.get("divider_valid", False) and divider_y is not None:
        source_limit = (
            divider_y
            - detection.get("divider_width_mm", 0.0) * 0.5
            - puzzle.DIVIDER_PIECE_GAP_MM
        )
    else:
        source_limit = puzzle.A4_HALF_Y_MM - puzzle.HALF_LINE_MARGIN_MM
    upper_limit = int(puzzle.clamp(
        source_limit * puzzle.PIXELS_PER_MM,
        0,
        puzzle.RECTIFIED_HEIGHT - 1,
    ))
    cv2.rectangle(
        mask,
        (0, upper_limit + 1),
        (puzzle.RECTIFIED_WIDTH - 1, puzzle.RECTIFIED_HEIGHT - 1),
        (0,),
        -1,
    )
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    ranked = []
    minimum = puzzle.MIN_PIECE_AREA_MM2 * puzzle.PIXELS_PER_MM ** 2
    maximum = puzzle.MAX_PIECE_AREA_MM2 * puzzle.PIXELS_PER_MM ** 2
    for contour in contours:
        area_px = float(cv2.contourArea(contour))
        if minimum <= area_px <= maximum:
            ranked.append((area_px, contour))
    ranked.sort(key=lambda item: item[0], reverse=True)
    for contour_index, (area_px, contour) in enumerate(ranked):
        hull = cv2.convexHull(contour)
        perimeter = float(cv2.arcLength(hull, True))
        candidates = []
        for ratio in puzzle.POLYGON_APPROX_RATIOS:
            approximation = cv2.approxPolyDP(hull, perimeter * ratio, True)
            if len(approximation) not in (3, 4):
                continue
            polygon = puzzle.ensure_clockwise([
                (point[0] / puzzle.PIXELS_PER_MM, point[1] / puzzle.PIXELS_PER_MM)
                for point in puzzle.contour_points(approximation)
            ])
            polygon_area = puzzle.polygon_area(polygon)
            if ratio == puzzle.POLYGON_APPROX_RATIOS[0]:
                print("[POLYGON] index={} points={}".format(contour_index, polygon))
            for template in puzzle.FIXED_TEMPLATES:
                if len(template["polygon"]) != len(polygon):
                    continue
                fit = puzzle.best_similarity_fit(template["polygon"], polygon)
                area_error = abs(polygon_area - template["area_mm2"]) / template["area_mm2"]
                cost = fit["rms_mm"] * 2.0 + abs(fit["scale"] - 1.0) * 28.0 + area_error * 10.0
                candidates.append((cost, len(polygon), template["piece_id"], fit["rms_mm"], fit["scale"], area_error, ratio))
        candidates.sort(key=lambda item: item[0])
        print("[CONTOUR] index={} area={:.1f} best={}".format(
            contour_index,
            area_px / puzzle.PIXELS_PER_MM ** 2,
            candidates[0] if candidates else None,
        ))


def main():
    show_windows = "--no-window" not in sys.argv[1:]
    input_dir = TASK1_DIR if "--task1" in sys.argv[1:] else TEST_DIR
    os.makedirs(input_dir, exist_ok=True)
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    image_names = sorted(
        name for name in os.listdir(input_dir)
        if (
            name.lower().endswith(IMAGE_EXTENSIONS)
            if input_dir == TASK1_DIR
            else is_fixed_image(name)
        )
    )
    if not image_names:
        print("[ERROR] no images in {}".format(input_dir))
        return 2

    failed = 0
    previews = []
    for image_name in image_names:
        input_path = os.path.join(input_dir, image_name)
        passed, reason, detection, annotated = validate_image(input_path)
        if "--diagnose" in sys.argv[1:] and detection is not None:
            diagnose_fixed_contours(input_path, detection)
            print("[JOBS] {}".format([
                (
                    job["piece_id"],
                    round(job["rotation_deg"], 2),
                    tuple(round(value, 2) for value in job["pick_mm"]),
                )
                for job in detection.get("jobs", [])
            ]))
        stem = os.path.splitext(image_name)[0]
        output_path = os.path.join(OUTPUT_DIR, stem + "_result.png")
        if annotated is not None:
            cv2.imwrite(output_path, annotated)
            previews.append((image_name, annotated))
        if detection is None:
            pieces = 0
            confidence = 0
            raw_count = 0
        else:
            pieces = len(detection.get("observations", []))
            confidence = detection.get("confidence", 0)
            raw_count = detection.get("raw_count", 0)
        print(
            "[{}] {} reason={} pieces={}/4 raw={} confidence={} output={}".format(
                "PASS" if passed else "FAIL",
                image_name,
                reason,
                pieces,
                raw_count,
                confidence,
                output_path,
            )
        )
        if not passed:
            failed += 1

    print("[SUMMARY] total={} passed={} failed={}".format(
        len(image_names), len(image_names) - failed, failed
    ))
    if show_windows:
        for image_name, annotated in previews:
            show_result_window(image_name, annotated)
        cv2.destroyAllWindows()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
