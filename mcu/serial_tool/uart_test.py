#!/usr/bin/env python3
"""UART 自动收发测试脚本（配合 main_control_test 的 UART3 回显模式）。

用法：
    python3 uart_test.py --port /dev/ttyUSB0 --baud 115200
    python3 uart_test.py --port /dev/ttyUSB0 --frames 100

固件需先通过 J-Link 写 uart_test_cmd = 1 开启 UART3 回显模式。
测试内容：
  1. 长度 1 / 4 / 16 / 64 / 128 字节 x 全 0 / 全 FF / 递增 / 随机，逐帧发送并校验回显；
  2. 连续多帧：默认 100 帧 x 16 字节递增数据拼成一条流发送，校验整体回显。
"""
import argparse
import random
import sys
import time

import serial

LENGTHS = [1, 4, 16, 64, 128]
PATTERNS = ("zero", "ff", "inc", "rand")
BURST_FRAME_LEN = 16


def make_payload(pattern: str, length: int, seed: int) -> bytes:
    """生成指定模式和长度的测试数据。"""
    if pattern == "zero":
        return bytes(length)
    if pattern == "ff":
        return bytes([0xFF]) * length
    if pattern == "inc":
        return bytes((seed + i) & 0xFF for i in range(length))
    rng = random.Random(seed)
    return bytes(rng.randrange(256) for _ in range(length))


def read_exact(ser: serial.Serial, length: int, timeout: float) -> bytes:
    """读取指定长度，超时返回已读到的部分数据。"""
    data = bytearray()
    deadline = time.monotonic() + timeout
    while len(data) < length:
        remain = deadline - time.monotonic()
        if remain <= 0:
            break
        ser.timeout = min(remain, 0.02)
        chunk = ser.read(length - len(data))
        if chunk:
            data.extend(chunk)
    return bytes(data)


def main() -> int:
    parser = argparse.ArgumentParser(description="UART 回显/回环自动测试")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="串口设备")
    parser.add_argument("--baud", type=int, default=115200, help="波特率")
    parser.add_argument("--frames", type=int, default=100, help="连续多帧测试的帧数")
    parser.add_argument("--timeout", type=float, default=0.1, help="单帧等待超时 (s)")
    args = parser.parse_args()

    serial_cfg = dict(port=args.port, baudrate=args.baud,
                      bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                      stopbits=serial.STOPBITS_ONE, timeout=args.timeout)

    try:
        ser = serial.Serial(**serial_cfg)
    except serial.SerialException as exc:
        print(f"[ERROR] 无法打开 {args.port}: {exc}")
        return 1

    total_frames = 0
    ok_frames = 0
    frame_timeouts = 0
    mismatch_bytes = 0
    rx_total = 0

    # 单帧用例：长度 x 数据模式
    for li, length in enumerate(LENGTHS):
        for pi, pattern in enumerate(PATTERNS):
            payload = make_payload(pattern, length, li * 4 + pi)
            total_frames += 1
            ser.reset_input_buffer()
            ser.write(payload)
            ser.flush()

            # 每字节 10 bit, 留出往返和固件处理余量
            timeout = max(args.timeout, len(payload) * 12 / args.baud + 0.05)
            rx = read_exact(ser, len(payload), timeout)
            rx_total += len(rx)

            if len(rx) != len(payload):
                frame_timeouts += 1
                diff = sum(1 for a, b in zip(rx, payload) if a != b) + len(payload) - len(rx)
                mismatch_bytes += diff
                print(f"[FAIL] len={length:3d} pattern={pattern:4s} "
                      f"rx={len(rx)} timeout/partial")
                continue

            diff = sum(1 for a, b in zip(rx, payload) if a != b)
            if diff == 0:
                ok_frames += 1
                print(f"[ OK ] len={length:3d} pattern={pattern:4s}")
            else:
                mismatch_bytes += diff
                print(f"[FAIL] len={length:3d} pattern={pattern:4s} mismatch={diff}")

    # 连续多帧（拼成一条字节流）
    burst = b"".join(
        make_payload("inc", BURST_FRAME_LEN, frame) for frame in range(args.frames)
    )
    total_frames += args.frames
    ser.reset_input_buffer()
    ser.write(burst)
    ser.flush()
    timeout = len(burst) * 12 / args.baud + 0.5
    rx_burst = read_exact(ser, len(burst), timeout)
    rx_total += len(rx_burst)

    if len(rx_burst) == len(burst):
        diff = sum(1 for a, b in zip(rx_burst, burst) if a != b)
        mismatch_bytes += diff
        if diff == 0:
            ok_frames += args.frames
            print(f"[ OK ] burst {args.frames} frames x {BURST_FRAME_LEN} bytes")
        else:
            print(f"[FAIL] burst mismatch={diff}")
    else:
        frame_timeouts += 1
        lost = len(burst) - len(rx_burst)
        mismatch_bytes += lost
        print(f"[FAIL] burst rx={len(rx_burst)}/{len(burst)} lost={lost}")

    ser.close()

    passed = (ok_frames == total_frames and mismatch_bytes == 0 and frame_timeouts == 0)
    print("-" * 56)
    print(f"port={args.port} baud={args.baud} frames={total_frames} "
          f"ok={ok_frames} timeouts={frame_timeouts} "
          f"mismatch_bytes={mismatch_bytes} rx_bytes={rx_total}")
    print("RESULT:", "PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
