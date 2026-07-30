"""Offline validation for every image in K230/test_images."""

import os
import sys

import cv2
import numpy as np

import fixed_puzzle_task1 as puzzle


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
TEST_DIR = os.path.join(ROOT_DIR, "test_images")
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

        half_line = (
            mapper.paper_to_image((0.0, puzzle.A4_HALF_Y_MM)),
            mapper.paper_to_image((puzzle.A4_WIDTH_MM, puzzle.A4_HALF_Y_MM)),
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

    vision = puzzle.PuzzleVision()
    tracker = puzzle.PlanStability()
    detection = None
    stability = None
    frame_count = puzzle.STABLE_REQUIRED_FRAMES + puzzle.PAPER_DETECT_INTERVAL
    for frame_number in range(frame_count):
        detection = vision.process(frame, frame_number)
        stability = tracker.update(detection)

    piece_ids = sorted(
        observation.get("piece_id")
        for observation in detection.get("observations", [])
        if observation.get("piece_id") is not None
    )
    passed = (
        detection.get("valid", False)
        and stability["ready"]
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


def main():
    show_windows = "--no-window" not in sys.argv[1:]
    os.makedirs(TEST_DIR, exist_ok=True)
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    image_names = sorted(
        name for name in os.listdir(TEST_DIR)
        if name.lower().endswith(IMAGE_EXTENSIONS)
    )
    if not image_names:
        print("[ERROR] no images in {}".format(TEST_DIR))
        return 2

    failed = 0
    previews = []
    for image_name in image_names:
        input_path = os.path.join(TEST_DIR, image_name)
        passed, reason, detection, annotated = validate_image(input_path)
        stem = os.path.splitext(image_name)[0]
        output_path = os.path.join(OUTPUT_DIR, stem + "_result.png")
        if annotated is not None:
            cv2.imwrite(output_path, annotated)
            previews.append((image_name, annotated))
        if detection is None:
            pieces = 0
            confidence = 0
        else:
            pieces = len(detection.get("observations", []))
            confidence = detection.get("confidence", 0)
        print(
            "[{}] {} reason={} pieces={}/4 confidence={} output={}".format(
                "PASS" if passed else "FAIL",
                image_name,
                reason,
                pieces,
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
