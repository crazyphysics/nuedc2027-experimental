#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无硬件自测：CRC、组帧、分帧/重同步。用法: python3 selftest.py"""

import struct
import sys

from serial_tool import (
    FrameParser, build_frame, crc16_modbus, decode_frame,
)

FAILED = 0


def check(name, cond):
    global FAILED
    if cond:
        print(f"  ok   {name}")
    else:
        FAILED += 1
        print(f"  FAIL {name}")


def test_crc():
    print("[CRC]")
    check("CRC16/MODBUS('123456789') == 0x4B37",
          crc16_modbus(b"123456789") == 0x4B37)
    check("CRC16/MODBUS(07 01 01) == 0x5100",
          crc16_modbus(bytes.fromhex("070101")) == 0x5100)
    check("CRC16/MODBUS(01 04 01000200) == 0x96F0",
          crc16_modbus(bytes.fromhex("010401000200")) == 0x96F0)


def test_build():
    print("[组帧]")
    check("LED mask=0x01",
          build_frame(0x07, b"\x01").hex() == "a507010100515a")
    check("LED mask=0x00",
          build_frame(0x07, b"\x00").hex() == "a5070100c1915a")
    check("LED mask=0x1F",
          build_frame(0x07, b"\x1f").hex() == "a507011f80595a")
    check("Control(1,2)",
          build_frame(0x01, struct.pack("<hh", 1, 2)).hex()
          == "a5010401000200f0965a")
    check("Control(-1,-2)",
          build_frame(0x01, struct.pack("<hh", -1, -2)).hex()
          == "a50104fffffefff00e5a")


def test_parser():
    print("[分帧/重同步]")
    good = build_frame(0x07, b"\x01")

    p = FrameParser()
    check("半帧不产生回调", p.feed(good[:2]) == [])
    frames = p.feed(good[2:])
    check("补全后解出 1 帧", len(frames) == 1 and frames[0][0] == 0x07)

    p = FrameParser()
    frames = p.feed(good + good)
    check("两帧粘连", len(frames) == 2)

    p = FrameParser()
    frames = p.feed(b"\x00\x11\x22" + good)
    check("噪声前缀后可同步",
          len(frames) == 1 and p.take_dropped() == 3)

    bad = bytearray(good)
    bad[4] ^= 0xFF  # 破坏 CRC 低字节
    p = FrameParser()
    frames = p.feed(bytes(bad) + good)
    check("坏帧后仍能解出好帧", len(frames) == 1 and frames[0][0] == 0x07)

    p = FrameParser()
    payload = b"\xA5\x5A\x00"
    frame = build_frame(0x04, payload)
    frames = p.feed(frame)
    check("载荷含 A5/5A 不误切",
          len(frames) == 1 and frames[0][1] == payload)

    p = FrameParser()
    frames = p.feed(b"\x01\x02\x03")
    check("纯噪声计入丢弃", frames == [] and p.take_dropped() == 3)


def test_decode():
    print("[解码]")
    check("LED 解码",
          "Pwr1" in decode_frame(0x07, b"\x01"))
    check("电机解码",
          decode_frame(0x01, struct.pack("<hh", 1, 2))
          == "linear=1 mm/s, angular=2 mrad/s")
    status = bytes([90, 1, 0x21, 2]) + struct.pack("<hh", 100, -50)
    text = decode_frame(0x03, status)
    check("运行状态解码", "Imu" in text and "MotorRight" in text)


def main():
    test_crc()
    test_build()
    test_parser()
    test_decode()
    print()
    if FAILED:
        print(f"失败 {FAILED} 项")
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
