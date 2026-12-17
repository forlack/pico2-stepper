#!/usr/bin/env python3
"""Motion Protocol v1 client library: JSON control/telemetry + C1 Binary Cartesian streaming
over WebSocket (ws://motion.local/ws) or USB serial (/dev/ttyUSB0, /dev/ttyACM0).

Zero extra dependencies beyond pyserial (stdlib RFC 6455 WebSocket + struct + zlib CRC32).
Used by host/dashboard.py, host/send.py, host/wifi_setup.py, and host/tests/protocol_test.py."""
import base64
import json
import os
import queue
import re
import select
import socket
import struct
import threading
import time
import zlib

import serial
import serial.tools.list_ports

MAGIC = b"\x02M"
KIND_CARTESIAN = 2
FLAG_END = 0x01
CANCEL_BYTE = b"\x18"
MAX_OPS_PER_FRAME = 64  # 64 * 16 = 1024 bytes (well under firmware's 1536-byte frame cap)

BOARD_USB_IDS = {0x2E8A, 0x10C4, 0x1A86, 0x0403, 0x303A}
PICO_USB_ID = 0x2E8A

_WORD_RE = re.compile(r"([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))\s*")


def find_port():
    found = [p for p in serial.tools.list_ports.comports() if p.vid in BOARD_USB_IDS]
    if len(found) == 1:
        return found[0].device
    if found:
        raise RuntimeError(f"several boards found ({', '.join(p.device for p in found)}); pass --port")
    raise RuntimeError("no USB board found; pass --port ws://motion.local/ws or /dev/ttyUSB0")


def pack_c1_op(op: int, x: float = 0.0, y: float = 0.0, feed: float = 0.0, has_feed: bool = False) -> bytes:
    flags = 1 if has_feed else 0
    return struct.pack("<BBHfff", op, flags, 0, float(x), float(y), float(feed))


def pack_c1_frame(seq: int, payload: bytes, end: bool = False, kind: int = KIND_CARTESIAN) -> bytes:
    flags = FLAG_END if end else 0
    hdr = struct.pack("<BBBBHH", 0x02, ord("M"), kind, flags, seq & 0xFFFF, len(payload))
    crc = zlib.crc32(hdr[2:] + payload) & 0xFFFFFFFF
    return hdr + payload + struct.pack("<I", crc)


def gcode_to_c1_ops(text: str, start_xy=(0.0, 0.0), start_pen_down: bool = False):
    """Compiles a G-code program into a list of packed 16-byte C1 BinCartesianOp records.
    Converts G91 relative moves into absolute coordinates so every C1 record is self-contained."""
    ops = []
    pos = [float(start_xy[0]), float(start_xy[1])]
    offset = [0.0, 0.0]
    relative = False
    motion = None  # 0=G0, 1=G1
    z = 0.0
    pen_down = bool(start_pen_down)

    def emit_pen(down: bool):
        nonlocal pen_down
        if down != pen_down:
            pen_down = down
            ops.append(pack_c1_op(3, 1.0 if down else 0.0))

    for lineno, raw in enumerate(text.splitlines(), 1):
        line = re.sub(r"\([^()]*\)", " ", raw.split(";")[0])
        line = line.split("*")[0].strip().upper()
        if not line or line == "%":
            continue
        words, at = [], 0
        while at < len(line):
            m = _WORD_RE.match(line, at)
            if not m:
                raise ValueError(f"line {lineno}: can't read {line[at:at + 20]!r}")
            words.append((m[1], float(m[2])))
            at = m.end()
        if words and words[0][0] == "N":
            words.pop(0)
        cmds = [(k, v) for k, v in words if k in "GM"]
        vals = {}
        for k, v in words:
            if k not in "GM":
                vals[k] = v

        action = None
        for k, v in cmds:
            code = f"{k}{v:g}"
            if k == "G" and v in (0, 1):
                motion = int(v)
                action = "move"
            elif code == "G90":
                relative = False
            elif code == "G91":
                relative = True
            elif code == "G21":
                pass
            elif code == "G92" or (code == "G10" and vals.get("L") == 20):
                action = "set"
            elif code == "G4":
                action = "pause"
            elif code in ("M2", "M30"):
                action = "end"
            elif code in ("M3", "M4"):
                action = "pen_down"
            elif code == "M5":
                action = "pen_up"
            else:
                raise ValueError(f"line {lineno}: {code} isn't supported")
        if not cmds and vals:
            action = "move"

        if action == "end":
            ops.append(pack_c1_op(6))
            break
        elif action == "pen_down":
            emit_pen(not ("S" in vals and vals["S"] == 0))
        elif action == "pen_up":
            emit_pen(False)
        elif action == "pause":
            sec = vals["P"] / 1000.0 if "P" in vals else vals.get("S", 0.0)
            ops.append(pack_c1_op(4, sec))
        elif action == "set":
            nx = vals.get("X", pos[0] - offset[0])
            ny = vals.get("Y", pos[1] - offset[1])
            offset[0] = pos[0] - nx
            offset[1] = pos[1] - ny
            if "Z" in vals:
                z = vals["Z"]
            ops.append(pack_c1_op(5, nx, ny))
        elif action == "move":
            if "Z" in vals:
                z = z + vals["Z"] if relative else vals["Z"]
                emit_pen(z <= 0)
            has_f = "F" in vals
            feed = vals["F"] if has_f else 0.0
            if "X" in vals or "Y" in vals:
                if motion is None:
                    raise ValueError(f"line {lineno}: no G0 or G1 yet")
                if "X" in vals:
                    pos[0] = pos[0] + vals["X"] if relative else vals["X"] + offset[0]
                if "Y" in vals:
                    pos[1] = pos[1] + vals["Y"] if relative else vals["Y"] + offset[1]
                # C1 MoveAbs uses program coordinates (board adds offset_), so subtract offset_
                ops.append(pack_c1_op(2 if motion == 0 else 1, pos[0] - offset[0], pos[1] - offset[1], feed, has_f))
            elif has_f:
                # Feed-only line: record on next move or zero-length G1 to set feed
                ops.append(pack_c1_op(1, pos[0] - offset[0], pos[1] - offset[1], feed, True))
    return ops


def batch_c1_ops(ops, max_ops: int = MAX_OPS_PER_FRAME):
    if not ops:
        return []
    return [b"".join(ops[i:i + max_ops]) for i in range(0, len(ops), max_ops)]


class SerialChannel:
    def __init__(self, port: str, pico: bool = False, exclusive: bool = True):
        self.port = serial.Serial(None, 115200, timeout=0.05, write_timeout=1, exclusive=exclusive)
        self.port.port = port
        if not pico:
            self.port.dtr = self.port.rts = False
        self.port.open()
        self.name = port
        self.lock = threading.Lock()

    def read(self) -> bytes:
        return self.port.read(self.port.in_waiting or 1)

    def write(self, data: bytes):
        with self.lock:
            self.port.write(data)

    def write_binary(self, data: bytes):
        self.write(data)

    def close(self):
        try:
            self.port.close()
        except Exception:
            pass


class WebSocketChannel:
    """Minimal RFC 6455 WebSocket client (text + binary frames, no external packages)."""

    def __init__(self, url: str, timeout: float = 5.0):
        host_port, _, path = url.removeprefix("ws://").partition("/")
        host, _, port = host_port.partition(":")
        self.sock = socket.create_connection((host, int(port or 80)), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall(
            (f"GET /{path} HTTP/1.1\r\nHost: {host_port}\r\nUpgrade: websocket\r\n"
             f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
             "Sec-WebSocket-Version: 13\r\n\r\n").encode()
        )
        reply = b""
        while b"\r\n\r\n" not in reply:
            chunk = self.sock.recv(1024)
            if not chunk:
                raise OSError("no WebSocket handshake")
            reply += chunk
        head, _, self.pending = reply.partition(b"\r\n\r\n")
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise OSError(f"WebSocket refused: {head.split(b'\r\n')[0].decode(errors='replace')}")
        self.sock.settimeout(0.05)
        self.name = url
        self.lock = threading.Lock()

    def _take(self, n: int, first: bool = False):
        while len(self.pending) < n:
            try:
                chunk = self.sock.recv(4096)
            except TimeoutError:
                if first and not self.pending:
                    return None
                continue
            if not chunk:
                raise OSError("the board closed the WebSocket")
            self.pending += chunk
        data, self.pending = self.pending[:n], self.pending[n:]
        return data

    def read(self) -> bytes:
        data = self._frame()
        while self.pending or select.select([self.sock], [], [], 0)[0]:
            data += self._frame()
        return data

    def _frame(self) -> bytes:
        head = self._take(2, first=True)
        if head is None:
            return b""
        opcode, length = head[0] & 0x0F, head[1] & 0x7F
        if length == 126:
            length = struct.unpack(">H", self._take(2))[0]
        elif length == 127:
            length = struct.unpack(">Q", self._take(8))[0]
        payload = self._take(length) if length else b""
        if opcode == 8:
            raise OSError("the board closed the WebSocket")
        if opcode == 9:  # ping -> pong
            self._send(0xA, payload)
            return b""
        return payload if opcode in (0, 1, 2) else b""

    def _send(self, opcode: int, data: bytes):
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x80 | opcode]) + (
            bytes([0x80 | n]) if n < 126 else
            bytes([0xFE]) + struct.pack(">H", n) if n < 65536 else
            bytes([0xFF]) + struct.pack(">Q", n)
        )
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
        with self.lock:
            self.sock.sendall(head + mask + masked)

    def write(self, data: bytes):
        self._send(0x1, data)

    def write_binary(self, data: bytes):
        self._send(0x2, data)

    def close(self):
        try:
            self._send(0x8, b"")
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


def open_channel(target: str, pico: bool = False):
    if target.startswith("ws://"):
        return WebSocketChannel(target)
    return SerialChannel(target, pico=pico)


class MotionLink:
    """High-level Motion Protocol v1 client with background reader thread."""

    def __init__(self, target: str):
        self.ch = open_channel(target)
        self.name = self.ch.name
        self.events = queue.Queue()  # unsolicited events (ack, stream_done, finished, wifi_event, lost)
        self.replies = queue.Queue()
        self.closing = False
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.sync()

    def _reader(self):
        buf = b""
        try:
            while not self.closing:
                chunk = self.ch.read()
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    try:
                        msg = json.loads(raw)
                    except ValueError:
                        continue
                    if not isinstance(msg, dict):
                        continue
                    t = msg.get("type")
                    if t in ("ack", "stream_done", "gcode_done", "finished", "wifi_event", "stopped",
                             "telemetry_status"):
                        self.events.put(msg)
                    else:
                        self.replies.put(msg)
        except Exception as e:
            if not self.closing:
                self.events.put({"type": "lost", "message": str(e)})
                self.replies.put({"type": "lost", "message": str(e)})

    def sync(self, timeout: float = 3.0):
        # Clear any partial line and confirm protocol/board via `hello`
        self.ch.write(b"\nhello\n")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                msg = self.replies.get(timeout=0.1)
            except queue.Empty:
                continue
            if msg.get("type") == "lost":
                raise OSError(msg.get("message", "connection lost"))
            if msg.get("type") == "hello":
                self.hello = msg
                return msg
        raise TimeoutError(f"no hello reply from {self.name}")

    def command(self, text: str, timeout: float = 5.0) -> dict:
        self.ch.write((text + "\n").encode())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                msg = self.replies.get(timeout=0.1)
            except queue.Empty:
                continue
            if msg.get("type") == "lost":
                raise OSError(msg.get("message", "connection lost"))
            return msg
        raise TimeoutError(f"timeout waiting for reply to {text!r}")

    def status(self) -> dict:
        return self.command("status")

    def wifi(self, subcmd: str = "") -> dict:
        return self.command(f"wifi {subcmd}".strip())

    def perf(self) -> dict:
        return self.command("perf")

    def cancel_now(self):
        self.ch.write(CANCEL_BYTE)

    def drain_events(self):
        out = []
        while True:
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                return out

    def stream_c1(self, ops, max_ops: int = MAX_OPS_PER_FRAME, max_in_flight: int = 2,
                  on_progress=None, timeout: float = 300.0):
        """Streams packed C1 BinCartesianOp records with credit flow and CRC32.
        Returns (stream_done_msg, total_wire_bytes)."""
        batches = batch_c1_ops(ops, max_ops=max_ops)
        if not batches:
            return {"type": "stream_done", "result": "complete", "ops": 0, "seq": 0}, 0
        self.drain_events()
        res = self.command("stream begin")
        if res.get("type") != "stream":
            raise RuntimeError(f"stream begin failed: {res}")
        room = res["room"]
        in_flight = {}
        idx = 0
        wire_bytes = 0
        done_msg = None
        deadline = time.monotonic() + timeout

        while (idx < len(batches) or in_flight or done_msg is None) and time.monotonic() < deadline:
            while idx < len(batches) and len(in_flight) < max_in_flight and (len(in_flight) == 0 or room >= 160):
                seq = (idx + 1) & 0xFFFF
                is_last = idx == len(batches) - 1
                frame = pack_c1_frame(seq, batches[idx], end=is_last)
                self.ch.write_binary(frame)
                wire_bytes += len(frame)
                in_flight[seq] = idx + 1
                idx += 1
            try:
                ev = self.events.get(timeout=0.05)
            except queue.Empty:
                continue
            t = ev.get("type")
            if t == "lost":
                raise OSError(ev.get("message", "connection lost"))
            elif t == "ack":
                seq = ev["seq"]
                in_flight.pop(seq, None)
                if "error" in ev:
                    raise RuntimeError(f"batch seq={seq} error: {ev['error']}")
                room = ev.get("room", room)
                if on_progress:
                    on_progress(ev.get("ops", 0), len(ops), seq, len(batches))
            elif t == "stream_done":
                done_msg = ev
        if done_msg is None:
            raise TimeoutError("timeout waiting for stream_done")
        return done_msg, wire_bytes

    def wait_idle(self, timeout: float = 60.0) -> dict:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            st = self.status()
            if st.get("state") == "idle" and not st.get("moving"):
                return st
            time.sleep(0.05)
        raise TimeoutError("timeout waiting for idle")

    def close(self):
        self.closing = True
        self.ch.close()
