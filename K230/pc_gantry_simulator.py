#!/usr/bin/env python3
"""电脑端 K230 仿真器：通过 USART1 验证 STM32 龙门架干跑协议。"""

import argparse
import struct
import time

try:
    import serial
except ImportError as exc:
    raise SystemExit("缺少 pyserial：请先执行 pip install pyserial") from exc

FRAME_HEAD = b"\xA5\x5A"
VERSION = 0x01

MSG_HELLO = 0x01
MSG_REQUEST_JOB = 0x03
MSG_JOB_ACK = 0x04
MSG_JOB_DONE = 0x05
MSG_FAULT = 0x08
MSG_MCU_STATUS = 0x0A
MSG_PLAN_READY = 0x81
MSG_PICK_PLACE_JOB = 0x82
MSG_ALL_DONE = 0x86
MSG_STOP = 0x88

FLAG_VALID = 0x0001
FLAG_PULSE_COORDINATE = 0x0004
FLAG_DRY_RUN = 0x0008


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode_frame(message_type, sequence, plan_id, payload=b""):
    body = struct.pack("<BBHHH", VERSION, message_type, len(payload), sequence, plan_id) + payload
    return FRAME_HEAD + body + struct.pack("<H", crc16_ccitt_false(body))


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            index = self.buffer.find(FRAME_HEAD)
            if index < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b"\xA5" else b""
                break
            if index:
                del self.buffer[:index]
            if len(self.buffer) < 12:
                break
            version, message_type, length, sequence, plan_id = struct.unpack_from("<BBHHH", self.buffer, 2)
            total = 12 + length
            if version != VERSION or length > 64:
                del self.buffer[0]
                continue
            if len(self.buffer) < total:
                break
            expected = struct.unpack_from("<H", self.buffer, 10 + length)[0]
            body = bytes(self.buffer[2:10 + length])
            del self.buffer[:total]
            if crc16_ccitt_false(body) == expected:
                frames.append((message_type, sequence, plan_id, body[8:]))
            else:
                print("[RX] 丢弃 CRC 错误帧")
        return frames


def main():
    parser = argparse.ArgumentParser(description="STM32 龙门架 USART1 二进制协议仿真器")
    parser.add_argument("--port", required=True, help="USB 转串口的 COM 口，例如 COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--plan-id", type=int, default=1)
    parser.add_argument("--mode", type=int, choices=(1, 2), default=1)
    parser.add_argument("--pick", nargs=2, type=int, metavar=("X", "Y"), default=(300, 300))
    parser.add_argument("--place", nargs=2, type=int, metavar=("X", "Y"), default=(600, 600))
    parser.add_argument("--stop-after-ack", action="store_true", help="收到 JOB_ACK 后发送 STOP 验证故障边界")
    args = parser.parse_args()

    sequence = 0
    plan_sent = False
    job_sent = False
    all_done_sent = False
    stop_sent = False
    started = time.monotonic()
    receiver = FrameParser()

    def send(port, message_type, payload=b"", plan_id=None):
        nonlocal sequence
        frame = encode_frame(message_type, sequence, args.plan_id if plan_id is None else plan_id, payload)
        sequence = (sequence + 1) & 0xFFFF
        port.write(frame)
        print(f"[TX] type=0x{message_type:02X} {frame.hex(' ')}")

    def send_plan(port):
        nonlocal plan_sent
        send(port, MSG_PLAN_READY, struct.pack("<BBHHIHH", args.mode, 1, 0, 0, 0, 5000, 1000))
        plan_sent = True

    def send_job(port, job_id):
        nonlocal job_sent
        payload = struct.pack("<BBhhhhhHHH", job_id, job_id, args.pick[0], args.pick[1], args.place[0], args.place[1], 0, 0, 1000, FLAG_VALID | FLAG_PULSE_COORDINATE | FLAG_DRY_RUN)
        send(port, MSG_PICK_PLACE_JOB, payload)
        job_sent = True

    with serial.Serial(args.port, args.baud, timeout=0.05) as port:
        print(f"已连接 {args.port}，任务脉冲坐标 {args.pick} -> {args.place}。")
        while True:
            if not plan_sent and time.monotonic() - started > 0.5:
                send_plan(port)
            for message_type, _, plan_id, payload in receiver.feed(port.read(128)):
                print(f"[RX] type=0x{message_type:02X} plan={plan_id} {payload.hex(' ')}")
                if message_type == MSG_HELLO and not plan_sent:
                    send_plan(port)
                elif message_type == MSG_REQUEST_JOB and plan_id == args.plan_id and len(payload) == 1:
                    send_job(port, payload[0])
                elif message_type == MSG_JOB_ACK and args.stop_after_ack and not stop_sent:
                    send(port, MSG_STOP, plan_id=args.plan_id)
                    stop_sent = True
                elif message_type == MSG_JOB_DONE and job_sent and not all_done_sent:
                    send(port, MSG_ALL_DONE, struct.pack("<BH", 1, 1000))
                    all_done_sent = True
                elif message_type == MSG_MCU_STATUS and len(payload) == 14:
                    state, active_job, x_pos, y_pos, z_depth = struct.unpack("<BBIII", payload)
                    print(f"      状态={state} 任务={active_job} X={x_pos} Y={y_pos} Z深度={z_depth}")
                elif message_type == MSG_FAULT:
                    print("STM32 已进入故障状态，测试结束。")
                    return
            if all_done_sent:
                print("收到 JOB_DONE 并已发送 ALL_DONE；测试结束。")
                return


if __name__ == "__main__":
    main()
