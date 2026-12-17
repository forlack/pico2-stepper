#!/usr/bin/env python3
"""Streams a G-code file to a board that speaks Grbl (this firmware, Grbl or FluidNC), the way
G-code senders do: character counting, with `?` status reports. Also a small library for tests
(GrblLink). The bytes waiting in the board are kept under its input buffer, read from `$I`
(`[OPT:...,4096]` here; 128 on stock Grbl, used when `$I` doesn't say). `--rx 127` counts as
UGS does.

  python3 grbl_send.py FILE [--port /dev/ttyUSB0 | ws://motion.local/ws | tcp://motion.local:23] [--rx BYTES]

While it runs: Ctrl-C holds (feed hold, `!`); then Enter resumes (`~`), or Ctrl-C again resets
the board (Ctrl-X) and quits.
"""
import argparse
import base64
import os
import queue
import select
import socket
import struct
import signal
import sys
import threading
import time

import serial
import serial.tools.list_ports

RX_BUFFER = 127  # bytes waiting in the board when $I doesn't say: Grbl's 128 less one
RESET, JOG_CANCEL = b"\x18", b"\x85"


class SerialChannel:
    def __init__(self, port):
        # ESP32 dev boards reset on DTR/RTS, so they stay off; Ctrl-X resets it instead.
        self.port = serial.Serial(None, 115200, timeout=0.05)
        self.port.port = port
        self.port.dtr = self.port.rts = False
        self.port.open()
        self.name = port

    def read(self):
        return self.port.read(self.port.in_waiting or 1)

    def write(self, data):
        self.port.write(data)

    def close(self):
        self.port.close()


class TcpChannel:
    """Raw TCP, as the board's port 23 (FluidNC's telnet port): the serial line's bytes."""

    def __init__(self, url):
        host, _, port = url.removeprefix("tcp://").partition(":")
        self.sock = socket.create_connection((host, int(port or 23)), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.05)
        self.name = url

    def read(self):
        try:
            data = self.sock.recv(4096)
        except TimeoutError:
            return b""
        if not data:
            raise OSError("the board closed the connection")
        return data

    def write(self, data):
        self.sock.sendall(data)

    def close(self):
        self.sock.close()


class WebSocketChannel:
    """A WebSocket (the board's ws://<board>/ws): the serial line's bytes in text frames.
    Just enough of RFC 6455 for this, with no extra packages."""

    def __init__(self, url):
        host_port, _, path = url.removeprefix("ws://").partition("/")
        host, _, port = host_port.partition(":")
        self.sock = socket.create_connection((host, int(port or 80)), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET /{path} HTTP/1.1\r\nHost: {host_port}\r\nUpgrade: websocket\r\n"
                           f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                           "Sec-WebSocket-Version: 13\r\n\r\n").encode())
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

    def _take(self, n, first=False):
        """n bytes of a frame. Only a frame's first bytes may be missing (None): the rest of a
        frame that has started always comes."""
        while len(self.pending) < n:
            try:
                chunk = self.sock.recv(4096)
            except TimeoutError:
                if first and not self.pending:
                    return None
                continue
            if not chunk:
                raise OSError("the board closed the connection")
            self.pending += chunk
        data, self.pending = self.pending[:n], self.pending[n:]
        return data

    def read(self):
        """Every frame that has come (or waits up to the timeout for one)."""
        data = self._frame()
        while self.pending or select.select([self.sock], [], [], 0)[0]:
            data += self._frame()
        return data

    def _frame(self):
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
        if opcode == 9:  # ping: pong
            self._send(0xA, payload)
            return b""
        return payload if opcode in (0, 1, 2) else b""

    def _send(self, opcode, data):
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x80 | opcode]) + (bytes([0x80 | n]) if n < 126 else
                                         bytes([0xFE]) + struct.pack(">H", n) if n < 65536 else
                                         bytes([0xFF]) + struct.pack(">Q", n))
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
        with self.lock:
            self.sock.sendall(head + mask + masked)

    def write(self, data):
        self._send(0x1, data)

    def close(self):
        try:
            self._send(0x8, b"")
        except OSError:
            pass
        self.sock.close()


def open_channel(port):
    if port.startswith("ws://"):
        return WebSocketChannel(port)
    if port.startswith("tcp://"):
        return TcpChannel(port)
    return SerialChannel(port)


class GrblLink:
    """A link to a Grbl board: a serial port, ws://host/ws or tcp://host:23. A thread reads
    lines; replies (ok, error:N), status reports (<...>) and messages ([...]) come out in order."""

    def __init__(self, port, reset=True):
        self.channel = open_channel(port)
        self.lines = queue.Queue()
        self.closing = False
        self.status = None
        self.messages = []
        self.rx_buffer = RX_BUFFER
        threading.Thread(target=self._read, daemon=True).start()
        if reset:
            self.reset()

    def _read(self):
        buffer = b""
        while not self.closing:
            try:
                buffer += self.channel.read()
            except (serial.SerialException, OSError):
                return
            except Exception:  # close() while reading: pyserial and sockets can raise anything
                if self.closing:
                    return
                raise
            *lines, buffer = buffer.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if line.startswith("<") and line.endswith(">"):
                    self.status = parse_status(line)
                elif line:
                    self.lines.put(line)

    def write(self, data):
        self.channel.write(data)

    def reset(self, timeout=3):
        """Ctrl-X, then wait for the banner."""
        self.write(RESET)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            if line.startswith("Grbl"):
                self.drain(0.2)
                self.rx_buffer = self.read_rx_buffer()
                return line
        raise TimeoutError("no Grbl banner: is this a Grbl board?")

    def read_rx_buffer(self):
        """The board's input buffer less one, from $I's [OPT:codes,blocks,bytes]."""
        reply, before = self.command("$I")
        for line in before:
            if line.startswith("[OPT:"):
                fields = line[5:-1].split(",")
                if len(fields) >= 3 and fields[2].isdigit() and int(fields[2]) > 1:
                    return int(fields[2]) - 1
        return RX_BUFFER

    def drain(self, seconds):
        """Lines that come within this time (messages after the banner)."""
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                out.append(self.lines.get(timeout=0.05))
            except queue.Empty:
                pass
        return out

    def command(self, line, timeout=5):
        """Sends one line and waits for its ok or error. Returns (reply, lines before it)."""
        self.write((line + "\n").encode())
        before, end = [], time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                reply = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            if reply == "ok" or reply.startswith("error:"):
                return reply, before
            before.append(reply)
        raise TimeoutError(f"no reply to {line!r}")

    def query(self, timeout=2):
        """A status report: `?`, then the next one that comes."""
        self.status = None
        self.write(b"?")
        end = time.monotonic() + timeout
        while self.status is None and time.monotonic() < end:
            time.sleep(0.01)
        if self.status is None:
            raise TimeoutError("no status report")
        return self.status

    def wait_idle(self, timeout=120):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.query()["state"] == "Idle":
                return self.status
            time.sleep(0.1)
        raise TimeoutError(f"not idle: {self.status}")

    def stream(self, lines, progress=None, poll=0.2, rx_buffer=None):
        """Sends lines with character counting, at most rx_buffer bytes waiting in the board (the
        board's own size by default). Returns [(line number, error)]. progress(sent,
        acknowledged, status) is called now and then."""
        rx_buffer = rx_buffer or self.rx_buffer
        pending, errors = [], []  # bytes of each line not yet acknowledged
        sent = acknowledged = 0
        last_poll = 0.0
        while acknowledged < len(lines):
            batch = []  # every line that fits, in one write: one WebSocket frame or TCP send
            while sent < len(lines) and sum(pending) + len(lines[sent]) + 1 <= rx_buffer:
                batch.append(lines[sent] + "\n")
                pending.append(len(lines[sent]) + 1)
                sent += 1
            if batch:
                self.write("".join(batch).encode())
            try:
                reply = self.lines.get(timeout=0.02)
            except queue.Empty:
                reply = None
            if reply == "ok" or (reply and reply.startswith("error:")):
                if reply != "ok":
                    errors.append((acknowledged + 1, reply))
                pending.pop(0)
                acknowledged += 1
            elif reply:
                self.messages.append(reply)
            if time.monotonic() - last_poll > poll:
                last_poll = time.monotonic()
                self.write(b"?")
                if progress:
                    progress(sent, acknowledged, self.status)
        return errors

    def close(self):
        self.closing = True
        self.channel.close()


def parse_status(line):
    """<Idle|MPos:1.000,2.000,0.000|FS:0,0|WCO:...> -> dict(state=..., mpos=[...], ...)"""
    fields = line[1:-1].split("|")
    out = {"state": fields[0]}
    for field in fields[1:]:
        name, _, value = field.partition(":")
        out[name.lower()] = [float(v) for v in value.split(",")] if name in ("MPos", "WPos", "WCO", "FS") else value
    return out


def find_port():
    ports = [p.device for p in serial.tools.list_ports.comports() if "USB" in p.device or "ACM" in p.device]
    if len(ports) != 1:
        sys.exit(f"give --port: found {ports or 'no USB serial ports'}")
    return ports[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("file")
    parser.add_argument("--port")
    parser.add_argument("--rx", type=int, help="bytes waiting in the board (default: what $I says)")
    args = parser.parse_args()
    lines = [line.rstrip("\r\n") for line in open(args.file, errors="replace")]
    link = GrblLink(args.port or find_port())
    rx = args.rx or link.rx_buffer
    print(f"{link.channel.name}: streaming {len(lines)} lines from {args.file}, up to {rx} bytes waiting")
    held = [False]

    def interrupt(*_):
        if held[0]:
            raise KeyboardInterrupt  # a second Ctrl-C: reset and quit
        held[0] = True
        link.write(b"!")

    def show(sent, done, status):
        state = status["state"] if status else "?"
        pos = ", ".join(f"{v:.2f}" for v in status["mpos"][:2]) if status else ""
        print(f"\r{done}/{len(lines)} lines  {state:7} X,Y {pos}      ", end="", flush=True)
        if held[0]:
            print("\nHeld. Enter resumes, Ctrl-C resets and quits.")
            input()
            held[0] = False
            link.write(b"~")

    signal.signal(signal.SIGINT, interrupt)
    try:
        errors = link.stream(lines, show, rx_buffer=rx)
        while link.query()["state"] != "Idle":
            show(len(lines), len(lines), link.status)
            time.sleep(0.2)
    except KeyboardInterrupt:
        link.write(RESET)
        print("\nReset.")
        link.close()
        return 1
    print()
    for number, error in errors:
        print(f"line {number}: {error}")
    print(f"Done: {len(errors)} errors. {link.query()}")
    link.close()
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
