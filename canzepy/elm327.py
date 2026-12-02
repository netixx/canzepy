"""ELM327 access to the car's CAN bus, following CanZE's ``ELM327.java``.

The dongle is driven in raw CAN mode (``atcaf0``): diagnostic queries are sent
as hand-built ISO-TP single frames and the answer's ISO-TP frames are
reassembled here, while the ELM itself emits the flow control frame. Frames the
car broadcasts on its own ("free frames") are captured with ``atma`` behind an
``atcra`` receive filter.
"""

from __future__ import annotations

import logging
import time

log = logging.getLogger(__name__)

PROMPT = b">"

# Same sequence as CanZE: echo off, no spaces, no headers, no linefeeds, allow
# long messages, no automatic ISO-TP formatting, user-defined flow control
# (clear to send, no block limit, no separation time), CAN 11 bit 500 kbit/s.
INIT_COMMANDS = (
    "ate0", "ats0", "ath0", "atl0", "atal", "atcaf0",
    "atfcsh77b", "atfcsd300000", "atfcsm1", "atsp6",
)  # fmt: skip

NEGATIVE_RESPONSE_CODES = {
    0x10: "general reject",
    0x11: "service not supported",
    0x12: "sub-function not supported",
    0x13: "incorrect message length or invalid format",
    0x21: "busy, repeat request",
    0x22: "conditions not correct",
    0x31: "request out of range",
    0x33: "security access denied",
    0x78: "response pending",
    0x7E: "sub-function not supported in active session",
    0x7F: "service not supported in active session",
}


class ElmError(Exception):
    """The dongle or the car did not deliver a usable answer."""


class Elm327:
    def __init__(self, transport, timeout: float = 3.0):
        """``transport`` is a pyserial-like object: read(), write(), in_waiting."""
        self.transport = transport
        self.timeout = timeout
        self.version = ""
        self._addressed_ecu = None  # (to_id, from_id) the header and filter are set for
        self._filter_is_free_frame = False

    @classmethod
    def open(cls, port: str, baudrate: int = 38400, timeout: float = 3.0) -> Elm327:
        import serial  # imported here so the register tables are usable without pyserial

        try:
            transport = serial.Serial(port, baudrate=baudrate, timeout=0.05)
        except serial.SerialException as e:
            raise ElmError(f"cannot open {port}: {e}") from e
        return cls(transport, timeout)

    def close(self) -> None:
        self.transport.close()

    # --- low level -----------------------------------------------------------

    def _write(self, text: str) -> None:
        log.debug("> %s", text.strip() or repr(text))
        self.transport.write(text.encode("ascii"))

    def _read_until(self, terminators: bytes, timeout: float) -> bytes:
        """Read until one of the terminator bytes follows some data; raise on timeout."""
        buffer = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.transport.read(max(1, self.transport.in_waiting))
            if not chunk:
                continue
            buffer += chunk.replace(b"\x00", b"").replace(b"\n", b"\r")
            # Leading line ends are padding some dongles put before the answer.
            if any(t in buffer.lstrip(b"\r") for t in terminators):
                return bytes(buffer)
        raise ElmError(f"timeout, got {bytes(buffer)!r}")

    def _drain(self, quiet: float = 0.2, limit: float = 2.0) -> None:
        """Discard input until the line stays quiet."""
        deadline = time.monotonic() + limit
        last_data = time.monotonic()
        while time.monotonic() < deadline and time.monotonic() - last_data < quiet:
            if self.transport.read(max(1, self.transport.in_waiting)):
                last_data = time.monotonic()

    def _interrupt(self) -> None:
        """Stop whatever the dongle is doing and get it back to its prompt."""
        # Any character stops a running command. If none was running, the
        # second "x" plus return yields a harmless "?" instead of repeating the
        # previous command, which a bare return would do.
        self._write("x")
        self._drain()
        self._write("x\r")
        self._drain()

    def command(self, command: str, timeout: float | None = None) -> list[str]:
        """Send a command and return the non-empty answer lines up to the prompt."""
        self._write(command + "\r")
        try:
            raw = self._read_until(PROMPT, self.timeout if timeout is None else timeout)
        except ElmError as e:
            self._interrupt()
            raise ElmError(f"{command}: {e}") from e
        text = raw.decode("ascii", "replace").replace(">", "")
        lines = [line.strip() for line in text.split("\r") if line.strip()]
        log.debug("< %s", lines)
        return lines

    def _expect_ok(self, command: str) -> None:
        lines = []
        for _ in range(2):
            lines = self.command(command)
            if any("OK" in line.upper() for line in lines):
                return
        raise ElmError(f"{command}: expected OK, got {lines}")

    # --- setup ---------------------------------------------------------------

    def init(self) -> str:
        """Reset and configure the dongle; return its version string."""
        self._interrupt()
        for reset in ("atws", "atz"):
            try:
                lines = self.command(reset, timeout=max(self.timeout, 3.0))
            except ElmError:
                continue
            versions = [line for line in lines if "ELM" in line.upper() or "INNOCAR" in line.upper()]
            if versions:
                self.version = versions[-1]
                break
        else:
            raise ElmError("no ELM327 answering on this port")
        for command in INIT_COMMANDS:
            self._expect_ok(command)
        self._addressed_ecu = None
        self._filter_is_free_frame = False
        return self.version

    # --- free frames ---------------------------------------------------------

    def request_free_frame(self, frame_id: int, interval_ms: int) -> bytes:
        """Capture one occurrence of a frame the car broadcasts periodically."""
        self._expect_ok(f"atcra{frame_id:03x}")
        self._filter_is_free_frame = True
        self._addressed_ecu = None
        self._write("atma\r")
        try:
            # The dongle keeps monitoring until interrupted; one line is enough.
            raw = self._read_until(b"\r>", max(interval_ms * 2 / 1000 + 0.2, 0.5))
        except ElmError:
            raise ElmError("no data") from None
        finally:
            self._write("x")
            try:
                self._read_until(PROMPT, 1.0)
            except ElmError:
                self._interrupt()
        line = raw.decode("ascii", "replace").lstrip("\r").split("\r")[0].strip(" >")
        log.debug("< %s", line)
        return _unhex(line)

    # --- diagnostic queries --------------------------------------------------

    def request_isotp(self, to_id: int, from_id: int, request: str) -> bytes:
        """Send a diagnostic request to an ECU and return its full answer."""
        if len(request) % 2 or not 2 <= len(request) <= 14:
            raise ElmError(f"request {request!r} does not fit an ISO-TP single frame")
        if self._filter_is_free_frame:
            self._expect_ok("atar")  # drop the filter left by the free frame capture
            self._filter_is_free_frame = False
        if self._addressed_ecu != (to_id, from_id):
            self._addressed_ecu = None
            self._expect_ok(f"atsh{to_id:03x}")  # header: who we talk to
            self._expect_ok(f"atcra{from_id:03x}")  # filter: who we listen to
            self._expect_ok(f"atfcsh{to_id:03x}")  # where flow control goes
            self._addressed_ecu = (to_id, from_id)
        data = _reassemble(self.command(f"0{len(request) // 2}{request}"))
        if data[:1] == b"\x7f":
            code = data[2] if len(data) > 2 else 0
            reason = NEGATIVE_RESPONSE_CODES.get(code, "unknown reason")
            raise ElmError(f"negative response {code:02x} ({reason})")
        return data


def _unhex(line: str) -> bytes:
    try:
        data = bytes.fromhex(line)
    except ValueError:
        # "NO DATA", "CAN ERROR", "BUFFER FULL", "?", ...
        raise ElmError(line.lower()) from None
    if not data:
        raise ElmError("empty answer")
    return data


def _reassemble(lines: list[str]) -> bytes:
    """Rebuild an ISO-TP payload from raw CAN frames, one hex line each."""
    total = None
    payload = bytearray()
    sequence = 1
    for line in lines:
        frame = _unhex(line)
        kind = frame[0] >> 4
        if kind == 0:  # single frame
            data = frame[1 : 1 + (frame[0] & 0x0F)]
            if len(data) >= 3 and data[0] == 0x7F and data[2] == 0x78:
                continue  # "response pending": the real answer follows
            return bytes(data)
        if kind == 1 and len(frame) >= 2:  # first frame
            total = ((frame[0] & 0x0F) << 8) | frame[1]
            payload = bytearray(frame[2:])
            sequence = 1
        elif kind == 2 and total is not None:  # consecutive frame
            if frame[0] & 0x0F != sequence:
                raise ElmError("out of sequence ISO-TP frame")
            payload += frame[1:]
            sequence = (sequence + 1) & 0x0F
        else:
            raise ElmError(f"unexpected ISO-TP frame {line}")
    if total is None:
        raise ElmError("empty answer")
    if len(payload) < total:
        raise ElmError(f"incomplete ISO-TP answer, {len(payload)} of {total} bytes")
    return bytes(payload[:total])
