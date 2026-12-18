#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车上下位机串口调试工具（curses 菜单 + 后台接收线程）。

协议：A5 | type | length | payload | crc16 LE | 5A，CRC-16/MODBUS 覆盖 type+length+payload。
"""

import argparse
import curses
import locale
import os
import queue
import re
import struct
import sys
import threading
import time
import unicodedata
from collections import deque
from datetime import datetime

import serial

# ---------------------------------------------------------------------------
# 协议常量
# ---------------------------------------------------------------------------
HEAD, TAIL = 0xA5, 0x5A
MAX_PAYLOAD = 255
WIRE_OVERHEAD = 6  # A5 + type + len + crc_lo + crc_hi + 5A

FRAME_NAMES = {
    0x01: "ControlCommand",
    0x02: "MotionSensing",
    0x03: "OperatingStatus",
    0x04: "QueryRequest",
    0x05: "QueryResponse",
    0x06: "ParamSetter",
    0x07: "LedTest",
}

# (mask, 名称)
LED_BITS = [
    (0x01, "Pwr1"),
    (0x02, "Pwr2"),
    (0x04, "Pwr3"),
    (0x08, "UartComm"),
    (0x10, "UartSpp"),
]
PERIPH_BITS = [
    (0x01, "Imu"),
    (0x02, "Comm0"),
    (0x04, "Comm1"),
    (0x08, "CommSpp"),
    (0x10, "MotorLeft"),
    (0x20, "MotorRight"),
    (0x40, "Reserved"),
]


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def build_frame(ftype: int, payload: bytes) -> bytes:
    if not 0 <= ftype <= 0xFF:
        raise ValueError("frame type must be 0..255")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([ftype, len(payload)]) + payload
    crc = crc16_modbus(body)
    return bytes([HEAD]) + body + bytes([crc & 0xFF, crc >> 8, TAIL])


class FrameParser:
    """按 length 分帧；坏帧后丢 1 字节向后找 0xA5，等价 stream_parser.h。"""

    def __init__(self):
        self.buf = bytearray()
        self.dropped = 0

    def feed(self, data: bytes):
        self.buf.extend(data)
        frames = []
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                self.dropped += len(self.buf)
                self.buf.clear()
                break
            if i > 0:
                self.dropped += i
                del self.buf[:i]
            if len(self.buf) < 3:
                break
            plen = self.buf[2]
            total = plen + WIRE_OVERHEAD
            if len(self.buf) < total:
                break
            body = bytes(self.buf[1:total - 3])  # type + len + payload
            crc_rx = self.buf[total - 3] | (self.buf[total - 2] << 8)
            if self.buf[total - 1] == TAIL and crc16_modbus(body) == crc_rx:
                frames.append((body[0], body[2:], bytes(self.buf[:total])))
                del self.buf[:total]
            else:
                self.dropped += 1
                del self.buf[:1]
        return frames

    def take_dropped(self) -> int:
        n, self.dropped = self.dropped, 0
        return n


def decode_frame(ftype: int, payload: bytes) -> str:
    if ftype == 0x01 and len(payload) == 4:
        lin, ang = struct.unpack("<hh", payload)
        return f"linear={lin} mm/s, angular={ang} mrad/s"
    if ftype == 0x02 and len(payload) == 16:
        v = struct.unpack("<8h", payload)
        return ("encL/R={}/{} mm/s, acc=({},{},{}) mm/s2, "
                "gyro=({},{},{}) mrad/s").format(*v)
    if ftype == 0x03 and len(payload) == 8:
        batt, track, periph, run, lin, ang = struct.unpack("<BBBBhh", payload)
        bits = "|".join(name for mask, name in PERIPH_BITS if periph & mask) or "-"
        return (f"batt={batt} track={track} run={run} "
                f"periph=0x{periph:02X}[{bits}] target=({lin},{ang})")
    if ftype == 0x07 and len(payload) == 1:
        mask = payload[0]
        bits = "|".join(name for m, name in LED_BITS if mask & m) or "-"
        return f"mask=0x{mask:02X}[{bits}]"
    return f"len={len(payload)} payload={payload.hex(' ')}"


def fmt_payload(payload: bytes, ftype: int) -> str:
    if ftype in (0x01, 0x02, 0x03, 0x07):
        return decode_frame(ftype, payload)
    return payload.hex(" ")


# ---------------------------------------------------------------------------
# 串口与接收线程
# ---------------------------------------------------------------------------
class SerialLink:
    def __init__(self, port: str, baud: int):
        self.ser = serial.Serial(
            port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0.1, write_timeout=1.0,
        )

    def send(self, frame: bytes) -> int:
        return self.ser.write(frame)


class RxThread(threading.Thread):
    """只读串口、只往 queue 放事件，绝不操作 curses。"""

    def __init__(self, link: SerialLink, q: queue.Queue):
        super().__init__(name="serial-rx", daemon=True)
        self.link = link
        self.q = q
        self.stop_evt = threading.Event()

    def run(self):
        parser = FrameParser()
        noise = 0
        last_flush = time.monotonic()
        while not self.stop_evt.is_set():
            try:
                n = self.link.ser.in_waiting
                data = self.link.ser.read(n or 1)
            except (serial.SerialException, OSError, ValueError) as exc:
                if not self.stop_evt.is_set():
                    self.q.put(("err", str(exc)))
                return
            if data:
                for ftype, payload, raw in parser.feed(data):
                    self.q.put(("rx", ftype, payload, raw))
                noise += parser.take_dropped()
            now = time.monotonic()
            if noise and now - last_flush >= 0.5:
                self.q.put(("noise", noise))
                noise = 0
                last_flush = now
        if noise:
            self.q.put(("noise", noise))


# ---------------------------------------------------------------------------
# 显示宽度（CJK 双宽）
# ---------------------------------------------------------------------------
def cw(ch: str) -> int:
    if unicodedata.combining(ch):
        return 0
    return 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1


def disp_width(text: str) -> int:
    return sum(cw(ch) for ch in text)


def clip(text: str, width: int) -> str:
    if width <= 0:
        return ""
    out, used = [], 0
    for ch in text:
        d = cw(ch)
        if used + d > width:
            break
        out.append(ch)
        used += d
    return "".join(out)


def wrap(text: str, width: int):
    if width < 2:
        width = 2
    lines, cur, used = [], [], 0
    for ch in text:
        d = cw(ch)
        if d > width:
            ch, d = "?", 1
        if used + d > width:
            lines.append("".join(cur))
            cur, used = [], 0
        cur.append(ch)
        used += d
    lines.append("".join(cur))
    return lines


def ts() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


# ---------------------------------------------------------------------------
# 菜单定义
# ---------------------------------------------------------------------------
MENU_ITEMS = [
    {"key": "1", "ftype": 0x01, "name": "电机控制", "dir": "下行",
     "note": "固件忽略", "fields": [
         {"label": "目标线速度", "hint": "int16, mm/s, -32768..32767", "kind": "int16"},
         {"label": "目标角速度", "hint": "int16, mrad/s, -32768..32767", "kind": "int16"},
     ]},
    {"key": "2", "ftype": 0x02, "name": "运动传感", "dir": "上行",
     "note": "固件不发送, 16B", "fields": [
         {"label": "载荷", "hint": "必须 16 字节 hex", "kind": "hex", "expect": 16},
     ]},
    {"key": "3", "ftype": 0x03, "name": "运行状态", "dir": "上行",
     "note": "固件不发送, 8B", "fields": [
         {"label": "载荷", "hint": "必须 8 字节 hex", "kind": "hex", "expect": 8},
     ]},
    {"key": "4", "ftype": 0x04, "name": "查询请求", "dir": "下行",
     "note": "hex 载荷", "fields": [
         {"label": "载荷", "hint": "hex, 可空, 0..255 字节", "kind": "hex"},
     ]},
    {"key": "5", "ftype": 0x05, "name": "查询应答", "dir": "上行",
     "note": "hex 载荷", "fields": [
         {"label": "载荷", "hint": "hex, 可空, 0..255 字节", "kind": "hex"},
     ]},
    {"key": "6", "ftype": 0x06, "name": "参数设置", "dir": "下行",
     "note": "hex 载荷", "fields": [
         {"label": "载荷", "hint": "hex, 可空, 0..255 字节", "kind": "hex"},
     ]},
    {"key": "7", "ftype": 0x07, "name": "点灯测试", "dir": "下行",
     "note": "仅 bit0 生效", "fields": [
         {"label": "LED 掩码", "hint": "0..255 或 0x00..0xFF", "kind": "u8"},
     ],
     "extra": [
         "bit0 Pwr1=0x01(固件生效)  bit1 Pwr2=0x02  bit2 Pwr3=0x04",
         "bit3 UartComm=0x08  bit4 UartSpp=0x10",
         "当前固件仅 bit0 生效(PB9)；bit0=0 会执行 Off() 熄灭",
     ]},
]


def validate_field(field, text):
    kind = field["kind"]
    if kind == "int16":
        s = text.strip()
        if not re.fullmatch(r"[+-]?\d+", s):
            return None, "请输入十进制整数"
        value = int(s)
        if not -32768 <= value <= 32767:
            return None, "范围 -32768..32767"
        return value, None
    if kind == "u8":
        s = text.strip()
        if re.fullmatch(r"0[xX][0-9a-fA-F]{1,2}", s):
            value = int(s, 16)
        elif re.fullmatch(r"\d{1,3}", s):
            value = int(s, 10)
        else:
            return None, "请输入 0..255 或 0x00..0xFF"
        if not 0 <= value <= 255:
            return None, "范围 0..255"
        return value, None
    if kind == "hex":
        t = re.sub(r"[\s,;:_-]", "", text)
        if t[:2].lower() == "0x":
            t = t[2:]
        if len(t) % 2:
            return None, "十六进制位数必须为偶数"
        try:
            value = bytes.fromhex(t)
        except ValueError:
            return None, "含非法十六进制字符"
        if len(value) > MAX_PAYLOAD:
            return None, "载荷不能超过 255 字节"
        expect = field.get("expect")
        if expect is not None and len(value) != expect:
            return None, f"该类型载荷必须是 {expect} 字节（当前 {len(value)}）"
        return value, None
    return None, "未知字段类型"


def build_payload(item, values):
    ftype = item["ftype"]
    if ftype == 0x01:
        return struct.pack("<hh", values[0], values[1])
    if ftype == 0x07:
        return bytes([values[0]])
    return values[0]


# ---------------------------------------------------------------------------
# UI
# ---------------------------------------------------------------------------
class App:
    MIN_H, MIN_W = 14, 44

    def __init__(self, link, rx_thread, q, port, baud):
        self.link = link
        self.rx_thread = rx_thread
        self.q = q
        self.port = port
        self.baud = baud
        self.log = deque(maxlen=500)
        self.rx_count = 0
        self.drop_count = 0
        self.serial_ok = True
        self.running = True

        self.state = "MENU"
        self.item = None
        self.field_idx = 0
        self.values = []
        self.buf = ""
        self.err = ""
        self.last_frame = None
        self.last_desc = None

        self.h = self.w = 0
        self.too_small = False
        self.log_h = 0
        self.bottom_h = 0
        self.sep_y = 0
        self.bottom_y = 0
        self.scr = None

    # ---- 绘制基础 ----
    def put(self, y, x, text, attr=0):
        if y < 0 or y >= self.h or x >= self.w:
            return
        s = clip(text, self.w - 1 - x)
        try:
            self.scr.addstr(y, x, s, attr)
        except curses.error:
            pass

    def layout(self):
        self.h, self.w = self.scr.getmaxyx()
        if self.h < self.MIN_H or self.w < self.MIN_W:
            self.too_small = True
            return
        self.too_small = False
        self.bottom_h = min(12, max(7, self.h // 2))
        if self.h - self.bottom_h - 2 < 3:
            self.bottom_h = self.h - 5
        self.log_h = self.h - self.bottom_h - 2
        self.sep_y = 1 + self.log_h
        self.bottom_y = self.sep_y + 1

    def draw(self):
        self.scr.erase()
        if self.too_small:
            self.put(0, 0, f"终端过小：需要 >= {self.MIN_W}x{self.MIN_H}，"
                           f"当前 {self.w}x{self.h}（q 退出）")
            self.scr.refresh()
            return
        status = (f"{self.port}@{self.baud} 8N1 | RX {self.rx_count} | "
                  f"丢弃 {self.drop_count} | "
                  f"{'串口正常' if self.serial_ok else '串口断开'} | q 退出")
        self.put(0, 0, status, curses.A_REVERSE)
        self.draw_log()
        self.put(self.sep_y, 0, "-" * (self.w - 1))
        self.draw_panel()
        self.scr.refresh()

    def draw_log(self):
        width = self.w - 1
        lines = []
        for entry in reversed(self.log):
            lines = wrap(entry, width) + lines
            if len(lines) >= self.log_h:
                break
        for i, line in enumerate(lines[-self.log_h:] if self.log_h else []):
            self.put(1 + i, 0, line)

    def panel_lines(self):
        if self.state == "MENU":
            lines = ["选择要发送的帧类型（输入数字，0 退出）:"]
            for it in MENU_ITEMS:
                lines.append(f"  {it['key']}) 0x{it['ftype']:02X} {it['name']}  "
                             f"[{it['dir']}]  {it['note']}")
            lines.append("r 重发上一帧    q 退出")
            return lines, None
        if self.state == "INPUT":
            it = self.item
            field = it["fields"][self.field_idx]
            lines = [f"0x{it['ftype']:02X} {it['name']}  "
                     f"({self.field_idx + 1}/{len(it['fields'])})"]
            for i, val in enumerate(self.values):
                label = it["fields"][i]["label"]
                shown = val.hex(" ").upper() if isinstance(val, bytes) else str(val)
                lines.append(f"  已完成: {label} = {shown}")
            prefix = f"  {field['label']} ({field['hint']}): "
            cursor_row = len(lines)
            lines.append(prefix + self.buf)
            lines.extend("  " + s for s in it.get("extra", []))
            if self.err:
                lines.append("  ! " + self.err)
            lines.append("Enter 确认 / 下一项    Esc 返回    退格 删除")
            return lines, (cursor_row, disp_width(prefix) + disp_width(self.buf))
        lines = []
        if self.last_frame:
            lines.append("已发送: " + self.last_frame.hex(" ").upper())
            if self.last_desc:
                lines.append("  " + self.last_desc)
        lines.append("Enter 重发同一帧    Esc 返回菜单    q 退出")
        return lines, None

    def draw_panel(self):
        lines, cursor = self.panel_lines()
        if len(lines) > self.bottom_h:
            lines = lines[:self.bottom_h]
            if cursor is not None:
                cursor = (min(cursor[0], self.bottom_h - 1), cursor[1])
        for i, line in enumerate(lines):
            self.put(self.bottom_y + i, 0, line)
        if cursor is not None:
            row, col = cursor
            try:
                self.scr.move(self.bottom_y + row, min(col, self.w - 2))
            except curses.error:
                pass

    # ---- 事件与按键 ----
    def pump_queue(self):
        while True:
            try:
                ev = self.q.get_nowait()
            except queue.Empty:
                break
            kind = ev[0]
            if kind == "rx":
                _, ftype, payload, raw = ev
                self.rx_count += 1
                name = FRAME_NAMES.get(ftype, "Unknown")
                self.log.append(f"{ts()} RX 0x{ftype:02X} {name} "
                                f"len={len(payload)} "
                                f"{decode_frame(ftype, payload)} | "
                                f"{raw.hex(' ').upper()}")
            elif kind == "noise":
                self.drop_count += ev[1]
                self.log.append(f"{ts()} 丢弃 {ev[1]} 字节（噪声/坏帧）")
            elif kind == "err":
                self.serial_ok = False
                self.log.append(f"{ts()} ERR {ev[1]}")

    def start_item(self, idx):
        self.item = MENU_ITEMS[idx]
        self.field_idx = 0
        self.values = []
        self.buf = ""
        self.err = ""
        self.state = "INPUT"

    def on_key(self, ch):
        if ch in (ord("q"), 3):
            self.running = False
            return
        if self.state == "MENU":
            if ch == ord("0"):
                self.running = False
            elif ch == ord("r") and self.last_frame is not None:
                self.send_frame(self.last_frame, self.last_desc)
            elif ord("1") <= ch <= ord("7"):
                self.start_item(ch - ord("1"))
        elif self.state == "INPUT":
            self.on_input_key(ch)
        else:  # RESULT
            if ch in (10, 13, curses.KEY_ENTER):
                if self.last_frame is not None:
                    self.send_frame(self.last_frame, self.last_desc)
            elif ch == 27:
                self.state = "MENU"

    def on_input_key(self, ch):
        if ch == 27:
            self.state = "MENU"
            return
        if ch in (curses.KEY_BACKSPACE, 8, 127):
            self.buf = self.buf[:-1]
            return
        if ch in (10, 13, curses.KEY_ENTER):
            field = self.item["fields"][self.field_idx]
            value, err = validate_field(field, self.buf)
            if err:
                self.err = err
                return
            self.values.append(value)
            self.field_idx += 1
            self.buf = ""
            self.err = ""
            if self.field_idx >= len(self.item["fields"]):
                self.send_current()
            return
        if 32 <= ch <= 126 and len(self.buf) < 96:
            self.buf += chr(ch)

    def send_current(self):
        payload = build_payload(self.item, self.values)
        frame = build_frame(self.item["ftype"], payload)
        desc = (f"0x{self.item['ftype']:02X} {FRAME_NAMES.get(self.item['ftype'], '?')} "
                f"payload={payload.hex(' ').upper()}")
        if self.send_frame(frame, desc):
            self.state = "RESULT"

    def send_frame(self, frame, desc):
        try:
            self.link.send(frame)
            self.serial_ok = True
        except (serial.SerialException, OSError) as exc:
            self.serial_ok = False
            self.err = f"发送失败: {exc}"
            self.state = "MENU"
            return False
        self.log.append(f"{ts()} TX {desc} | {frame.hex(' ').upper()}")
        self.last_frame = frame
        self.last_desc = desc
        return True

    # ---- 主循环 ----
    def run(self, scr):
        self.scr = scr
        scr.keypad(True)
        scr.timeout(100)
        try:
            curses.curs_set(1)
        except curses.error:
            pass
        while self.running:
            self.pump_queue()
            self.layout()
            self.draw()
            ch = scr.getch()
            if ch == -1 or ch == curses.KEY_RESIZE:
                continue
            self.on_key(ch)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="车上下位机串口调试工具（pyserial + curses）")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="串口设备，默认 /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    args = parser.parse_args(argv)

    locale.setlocale(locale.LC_ALL, "")
    os.environ.setdefault("ESCDELAY", "25")

    try:
        link = SerialLink(args.port, args.baud)
    except (serial.SerialException, OSError, ValueError) as exc:
        print(f"打开串口 {args.port} 失败: {exc}", file=sys.stderr)
        print("请确认设备存在、当前用户在 dialout 组、且 TX/RX/GND 接线正确。",
              file=sys.stderr)
        return 1

    q = queue.Queue()
    rx_thread = RxThread(link, q)
    rx_thread.start()
    app = App(link, rx_thread, q, args.port, args.baud)
    try:
        curses.wrapper(app.run)
    except KeyboardInterrupt:
        pass
    finally:
        rx_thread.stop_evt.set()
        try:
            link.ser.cancel_read()
        except Exception:
            pass
        rx_thread.join(1.0)
        try:
            link.ser.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
