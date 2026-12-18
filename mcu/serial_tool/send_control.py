#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""向车载蓝牙串口持续发送 ControlCommand 控制帧。

协议:
    线上帧: 0xA5 | type(1B) | length(1B) | payload | crc16 LE(2B) | 0x5A
    ControlCommand 载荷: <hh  linear(mm/s), angular(mrad/s)

默认串口 rfcomm1（自动补成 /dev/rfcomm1），默认 20 Hz 连续发送。
固件 500 ms 收不到新命令会清零目标，因此必须持续发送；退出时会补发一帧 0,0。

用法:
    python3 send_control.py                          # 交互输入目标
    python3 send_control.py --linear 300 --angular 0
    python3 send_control.py --linear 300 --angular 500 --duration 3
"""

import argparse
import os
import select
import shutil
import struct
import subprocess
import sys
import time

import serial

from serial_tool import build_frame

FRAME_TYPE_CONTROL = 0x01


def int16(text):
    try:
        value = int(text, 0)
    except ValueError:
        raise argparse.ArgumentTypeError("请输入十进制整数")
    if not -32768 <= value <= 32767:
        raise argparse.ArgumentTypeError("范围 -32768..32767")
    return value


def normalize_port(port):
    """rfcomm1 -> /dev/rfcomm1；已经带路径的直接使用。"""
    if "/" in port or port.startswith("COM"):
        return port
    return "/dev/" + port


def ensure_bound(port, bt_dev):
    """rfcomm 设备节点不存在时，调用 btserial bind 补绑（不需要 connect）。"""
    if not port.startswith("/dev/rfcomm"):
        return
    if os.path.exists(port):
        return

    tool = shutil.which("btserial")
    if tool is None:
        print(f"{port} 不存在，且找不到 btserial；请先手动绑定蓝牙串口",
              file=sys.stderr)
        return

    print(f"{port} 不存在，尝试: btserial -d {bt_dev} bind")
    result = subprocess.run([tool, "-d", bt_dev, "bind"], check=False)
    if result.returncode != 0:
        print(f"btserial bind 失败（返回 {result.returncode}）；"
              f"请先确认设备已配对: btserial -d {bt_dev} status",
              file=sys.stderr)


def make_frame(linear, angular):
    payload = struct.pack("<hh", linear, angular)
    return build_frame(FRAME_TYPE_CONTROL, payload)


def parse_target(text):
    parts = text.replace(",", " ").split()
    if len(parts) != 2:
        return None
    try:
        linear = int(parts[0], 0)
        angular = int(parts[1], 0)
    except ValueError:
        return None
    if not -32768 <= linear <= 32767 or not -32768 <= angular <= 32767:
        return None
    return linear, angular


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="向车载蓝牙串口发送 ControlCommand（默认 rfcomm1）")
    parser.add_argument("--port", default="rfcomm1",
                        help="串口设备，默认 rfcomm1（等价 /dev/rfcomm1）")
    parser.add_argument("--bt-dev", default="jdy31",
                        help="btserial 设备别名，用于自动 bind，默认 jdy31")
    parser.add_argument("--baud", type=int, default=115200,
                        help="波特率，默认 115200")
    parser.add_argument("--rate", type=float, default=20.0,
                        help="发送频率 Hz，默认 20")
    parser.add_argument("--linear", type=int16, default=None,
                        help="目标线速度 mm/s")
    parser.add_argument("--angular", type=int16, default=None,
                        help="目标角速度 mrad/s")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="持续秒数，0 表示一直发送，默认 0")
    args = parser.parse_args(argv)

    if args.rate <= 0.0:
        print("--rate 必须大于 0", file=sys.stderr)
        return 2
    if args.duration < 0.0:
        print("--duration 不能为负", file=sys.stderr)
        return 2

    port = normalize_port(args.port)
    interactive = args.linear is None and args.angular is None
    target = (0, 0) if interactive else (args.linear or 0, args.angular or 0)

    ensure_bound(port, args.bt_dev)

    try:
        ser = serial.Serial(
            port=port, baudrate=args.baud, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0.1, write_timeout=1.0,
        )
    except (serial.SerialException, OSError, ValueError) as exc:
        print(f"打开串口 {port} 失败: {exc}", file=sys.stderr)
        print("若使用蓝牙 SPP，请先确认已绑定: rfcomm bind 1 <MAC>", file=sys.stderr)
        return 1

    interval = 1.0 / args.rate
    start = time.monotonic()

    print(f"串口 {port} @ {args.baud} 8N1, {args.rate:g} Hz")
    if interactive:
        print("输入 'linear angular'（mm/s, mrad/s），q 退出；当前目标 0 0")
    else:
        print(f"目标 linear={target[0]} mm/s, angular={target[1]} mrad/s"
              + (f"，持续 {args.duration:g} s" if args.duration > 0 else "，Ctrl+C 退出"))

    failures = 0

    try:
        while True:
            frame = make_frame(target[0], target[1])
            try:
                ser.write(frame)
                failures = 0
            except serial.SerialTimeoutException:
                # rfcomm 打开设备后才开始建链，前几帧可能写不进去；
                # 链路断开后也会先表现为写超时。继续重试，不直接退出。
                failures += 1
                if failures == 1 or failures % 5 == 0:
                    print("写入超时：蓝牙链路可能仍在建立或已断开，继续重试…",
                          file=sys.stderr)
                if failures >= 10:
                    print("连续写入超时，请检查模块供电/配对："
                          f"btserial -d {args.bt_dev} status", file=sys.stderr)
                    return 3
                time.sleep(interval)
                continue
            except (serial.SerialException, OSError) as exc:
                print(f"发送失败: {exc}", file=sys.stderr)
                return 3

            if args.duration > 0.0 and time.monotonic() - start >= args.duration:
                break

            if interactive:
                ready, _, _ = select.select([sys.stdin], [], [], interval)
                if ready:
                    line = sys.stdin.readline()
                    if not line:
                        break
                    text = line.strip()
                    if text.lower() in ("q", "quit", "exit"):
                        break
                    if text:
                        new_target = parse_target(text)
                        if new_target is None:
                            print("格式: linear_mm_s angular_mrad_s，例如 300 0")
                        else:
                            target = new_target
                            print(f"目标: linear={target[0]} mm/s, "
                                  f"angular={target[1]} mrad/s")
            else:
                time.sleep(interval)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(make_frame(0, 0))
            ser.flush()
        except Exception:
            pass
        ser.close()
        print("已停止，已补发 0,0")

    return 0


if __name__ == "__main__":
    sys.exit(main())
