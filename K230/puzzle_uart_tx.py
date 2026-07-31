"""
K230 puzzle recognition entry point with one-way UART plan transmission.

The existing vision solvers already produce the three values required by the
gantry controller for every piece:

    pick_mm       - pickup point in A4 paper coordinates
    place_mm      - placement point in A4 paper coordinates
    rotation_deg  - relative rotation requested from the servo

This file keeps those values in paper coordinates.  It sends millimetres and
degrees as signed integers with a scale of 10, so the STM32 remains responsible
for converting the fixed A4 position to motor pulses.

The transmitter is intentionally one-way: after the vision result becomes
stable, one PLAN_READY frame and all PICK_PLACE_JOB frames are sent once.  The
STM32 must buffer the jobs before it starts moving; the current STM32 dry-run
state machine does not do that yet.
"""

import struct
import time

try:
    from machine import FPIOA, UART
    K230_RUNTIME = True
except ImportError:
    FPIOA = None
    UART = None
    K230_RUNTIME = False


# ---------------------------------------------------------------------------
# User configuration
# ---------------------------------------------------------------------------

# 1 = fixed four-piece puzzle, 2 = random white puzzle.
# Mode 3 uses the same UART packet format, but its vision solver is not present
# in this workspace yet.
VISION_MODE_ID = 1

# LC K230 CanMV commonly exposes UART2 TX on pin 11.  Change this value if the
# actual board wiring uses another supported pin.  Only TX and GND are required
# for this one-way version.
UART_TX_PIN = 11
UART_BAUDRATE = 115200
UART_INTER_FRAME_MS = 20


# ---------------------------------------------------------------------------
# STM32 K230 binary protocol
# ---------------------------------------------------------------------------

FRAME_HEAD = b"\xA5\x5A"
PROTOCOL_VERSION = 0x01

MSG_PLAN_READY = 0x81
MSG_PICK_PLACE_JOB = 0x82

JOB_FLAG_VALID = 0x0001

A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0
FIXED_TARGET_WIDTH_MM = 100.0
FIXED_TARGET_HEIGHT_MM = 60.0


def clamp_int(value, minimum, maximum):
    value = int(value)
    if value < minimum:
        return minimum
    if value > maximum:
        return maximum
    return value


def to_dmm(value_mm):
    """Convert millimetres to signed 0.1 mm units."""
    return clamp_int(round(float(value_mm) * 10.0), -32768, 32767)


def to_ddeg(value_deg):
    """Convert an angle to signed 0.1 degree units in [-180, 180]."""
    angle = float(value_deg)
    while angle <= -180.0:
        angle += 360.0
    while angle > 180.0:
        angle -= 360.0
    return clamp_int(round(angle * 10.0), -32768, 32767)


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(message_type, sequence, plan_id, payload=b""):
    body = struct.pack(
        "<BBHHH",
        PROTOCOL_VERSION,
        int(message_type) & 0xFF,
        len(payload),
        int(sequence) & 0xFFFF,
        int(plan_id) & 0xFFFF,
    ) + payload
    return (
        FRAME_HEAD
        + body
        + struct.pack("<H", crc16_ccitt_false(body))
    )


def encode_plan_payload(plan, target_width_mm, target_height_mm):
    jobs = plan.get("jobs", [])
    mode_id = clamp_int(plan.get("mode_id", VISION_MODE_ID), 0, 255)
    confidence = clamp_int(plan.get("confidence", 0), 0, 1000)
    source_frame = int(plan.get("source_frame", 0)) & 0xFFFFFFFF
    return struct.pack(
        "<BBHHIHH",
        mode_id,
        clamp_int(len(jobs), 0, 255),
        clamp_int(round(target_width_mm * 10.0), 0, 65535),
        clamp_int(round(target_height_mm * 10.0), 0, 65535),
        source_frame,
        5000,
        confidence,
    )


def encode_job_payload(job):
    pick_x, pick_y = job["pick_mm"]
    place_x, place_y = job["place_mm"]

    # Reject bad vision coordinates instead of silently commanding a point
    # outside the physical A4 sheet.
    if not (0.0 <= pick_x <= A4_WIDTH_MM):
        raise ValueError("pick_x outside A4")
    if not (0.0 <= pick_y <= A4_HEIGHT_MM):
        raise ValueError("pick_y outside A4")
    if not (0.0 <= place_x <= A4_WIDTH_MM):
        raise ValueError("place_x outside A4")
    if not (0.0 <= place_y <= A4_HEIGHT_MM):
        raise ValueError("place_y outside A4")

    return struct.pack(
        "<BBhhhhhHHH",
        clamp_int(job.get("job_id", 0), 0, 255),
        clamp_int(job.get("piece_id", 0), 0, 255),
        to_dmm(pick_x),
        to_dmm(pick_y),
        to_dmm(place_x),
        to_dmm(place_y),
        to_ddeg(job.get("rotation_deg", 0.0)),
        clamp_int(
            round(float(job.get("clearance_mm", 0.0)) * 10.0),
            0,
            65535,
        ),
        clamp_int(job.get("confidence", 0), 0, 1000),
        JOB_FLAG_VALID,
    )


def sleep_ms(milliseconds):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(milliseconds)
    else:
        time.sleep(milliseconds / 1000.0)


class PuzzlePlanTransmitter:
    """Encode and transmit a complete stable plan without waiting for RX."""

    def __init__(self, uart):
        self.uart = uart
        self.sequence = 0
        self.plan_id = 1

    def write_frame(self, message_type, plan_id, payload):
        frame = encode_frame(
            message_type,
            self.sequence,
            plan_id,
            payload,
        )
        self.sequence = (self.sequence + 1) & 0xFFFF
        written = self.uart.write(frame)
        if written is not None and written != len(frame):
            raise OSError(
                "UART short write: {}/{}".format(written, len(frame))
            )
        return frame

    def publish(self, plan, target_width_mm=0.0, target_height_mm=0.0):
        jobs = plan.get("jobs", [])
        if not jobs:
            raise ValueError("stable plan contains no jobs")
        if len(jobs) > 4:
            raise ValueError("STM32 supports at most four jobs")

        current_plan_id = self.plan_id
        self.plan_id = (self.plan_id + 1) & 0xFFFF
        if self.plan_id == 0:
            self.plan_id = 1

        self.write_frame(
            MSG_PLAN_READY,
            current_plan_id,
            encode_plan_payload(
                plan,
                target_width_mm,
                target_height_mm,
            ),
        )
        sleep_ms(UART_INTER_FRAME_MS)

        for job in jobs:
            self.write_frame(
                MSG_PICK_PLACE_JOB,
                current_plan_id,
                encode_job_payload(job),
            )
            print(
                "[UART JOB] id={} piece={} pick=({:.1f},{:.1f}) "
                "place=({:.1f},{:.1f}) rotate={:.1f}".format(
                    job.get("job_id", 0),
                    job.get("piece_id", 0),
                    job["pick_mm"][0],
                    job["pick_mm"][1],
                    job["place_mm"][0],
                    job["place_mm"][1],
                    job.get("rotation_deg", 0.0),
                )
            )
            sleep_ms(UART_INTER_FRAME_MS)

        print(
            "[UART PLAN SENT] plan={} mode={} jobs={}".format(
                current_plan_id,
                plan.get("mode_id", VISION_MODE_ID),
                len(jobs),
            )
        )
        return current_plan_id


class MemoryUart:
    """Small desktop-only UART sink used by the protocol self-test."""

    def __init__(self):
        self.frames = []

    def write(self, data):
        self.frames.append(bytes(data))
        return len(data)


def protocol_self_test():
    uart = MemoryUart()
    transmitter = PuzzlePlanTransmitter(uart)
    plan = {
        "mode_id": 1,
        "source_frame": 123,
        "confidence": 950,
        "jobs": [{
            "job_id": 0,
            "piece_id": 2,
            "pick_mm": (35.5, 60.2),
            "place_mm": (105.0, 220.0),
            "rotation_deg": -37.5,
            "clearance_mm": 8.0,
            "confidence": 930,
        }],
    }
    transmitter.publish(plan, 100.0, 60.0)
    assert len(uart.frames) == 2
    assert len(uart.frames[0]) == 26
    assert len(uart.frames[1]) == 30

    plan_fields = struct.unpack("<BBHHIHH", uart.frames[0][10:-2])
    assert plan_fields == (1, 1, 1000, 600, 123, 5000, 950)
    job_fields = struct.unpack("<BBhhhhhHHH", uart.frames[1][10:-2])
    assert job_fields == (
        0,
        2,
        355,
        602,
        1050,
        2200,
        -375,
        80,
        930,
        JOB_FLAG_VALID,
    )
    for frame in uart.frames:
        body = frame[2:-2]
        received_crc = struct.unpack("<H", frame[-2:])[0]
        assert frame[:2] == FRAME_HEAD
        assert crc16_ccitt_false(body) == received_crc
    print("[UART SELFTEST] PASS")


if K230_RUNTIME:
    if VISION_MODE_ID == 1:
        import fixed_puzzle_task1 as vision_program
        BasePuzzleApp = vision_program.FixedPuzzleApp
        TARGET_WIDTH_MM = FIXED_TARGET_WIDTH_MM
        TARGET_HEIGHT_MM = FIXED_TARGET_HEIGHT_MM
    elif VISION_MODE_ID == 2:
        import random_white_puzzle as vision_program
        BasePuzzleApp = vision_program.RandomWhitePuzzleApp
        TARGET_WIDTH_MM = 0.0
        TARGET_HEIGHT_MM = 0.0
    else:
        raise RuntimeError(
            "VISION_MODE_ID 3 has no vision solver in this workspace"
        )


    class PuzzleUartApp(BasePuzzleApp):
        def __init__(self):
            super().__init__()
            self.fpioa = FPIOA()
            self.fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
            self.uart = UART(
                UART.UART2,
                baudrate=UART_BAUDRATE,
                bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE,
                stop=UART.STOPBITS_ONE,
            )
            self.transmitter = PuzzlePlanTransmitter(self.uart)
            self.plan_sent = False

        def try_publish_stable_plan(self, stability):
            if not stability.get("ready", False):
                return
            if self.plan_sent:
                return
            plan = self.solver.get_cached_plan()
            if plan is None:
                return
            self.transmitter.publish(
                plan,
                TARGET_WIDTH_MM,
                TARGET_HEIGHT_MM,
            )
            self.plan_sent = True

        def print_status(self, detection, stability, now_ms):
            super().print_status(detection, stability, now_ms)
            self.try_publish_stable_plan(stability)

        def run(self):
            try:
                print(
                    "[UART] one-way TX UART2 pin={} baud={}".format(
                        UART_TX_PIN,
                        UART_BAUDRATE,
                    )
                )
                super().run()
            finally:
                try:
                    self.uart.deinit()
                except Exception:
                    pass


def main():
    if K230_RUNTIME:
        PuzzleUartApp().run()
    else:
        protocol_self_test()


if __name__ == "__main__":
    main()
