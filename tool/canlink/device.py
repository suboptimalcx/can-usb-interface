"""CanDevice: talks to the board over its USB virtual COM port.

    with CanDevice.find() as dev:
        dev.open_channel(1)
        dev.send(Frame(ch=1, id=0x123, data=b"\\x01\\x02"))
        events = dev.collect(seconds=2)
        bus, stats = dev.status(1)

How it works:
- A background READER THREAD reads the port in big chunks, cuts them into lines,
  parses each line (protocol.py) and sorts it:
    Ok / Error / Version          -> reply queue  (answers to our commands)
    Frame / BusStatus / Stats /
    GenStatus / Info / ParseError -> event queue  (things the board reports by itself)
- Commands run one at a time: write the line, wait for the next reply.

The Nucleo traffic generator speaks the same protocol, so it is a CanDevice too:

    with CanDevice.find_generator() as gen:
        gen.open_channel(1)
        result = gen.generate(1, "t", 0x123, dlc=8, count=10_000, rate=1000)
"""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass

import serial
from serial.tools import list_ports

from . import protocol as p
from .protocol import BusStatus, Error, Frame, GenStatus, Info, Ok, Stats, Version

USB_VID = 0x0483            # ST default VID:PID, set in CubeMX
USB_PID = 0x5740
GEN_USB_PID = 0x374E        # COM port of the Nucleo's on-board ST-LINK (STLINK-V3E), same VID
GEN_NAME = "CAN-Generator"  # name in the generator's '# INFO' line
BAUDRATE = 115200           # needed by the Nucleo (real UART); USB CDC ignores it
REPLY_TIMEOUT = 0.5         # s, wait for one command reply
SEND_RETRY_TIMEOUT = 1.0    # s, how long send() keeps retrying on TX_FULL
GEN_EXTRA_TIME = 2.0        # s, added to the calculated length of a generation
EVENT_QUEUE_SIZE = 1_000_000


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------

class CanLinkError(Exception):
    """Base class of all errors raised here."""


class DeviceNotFound(CanLinkError):
    """No board answered."""


class DeviceTimeout(CanLinkError, TimeoutError):
    """The board did not answer in time."""


class ConnectionLost(CanLinkError):
    """The reader thread stopped (USB cable pulled, port closed, ...)."""


class CommandError(CanLinkError):
    """The board answered a command with an error, e.g. reason='TX_FULL'."""

    def __init__(self, command: str, reason: str):
        super().__init__(f"{command!r} failed: {reason}")
        self.command = command
        self.reason = reason


@dataclass(slots=True)
class DeviceInfo:
    """One board found by CanDevice.list_devices()."""
    port: str
    name: str
    fw: str
    channels: int
    serial_number: str | None


# ---------------------------------------------------------------------------
# Timestamp wrap-around
# ---------------------------------------------------------------------------

class TimeUnwrapper:
    """Turns the board's 32-bit µs timestamps (wrap every ~71.6 min) into a time
    that never jumps back.

    Both channels share one reference (both stamps come from the same TIM2 timer).
    The PC clock says roughly what time it should be on the board now: newest stamp +
    PC time passed since then. The result is the time closest to that whose lower 32 bits
    are the new stamp. So a wrap (FFFFFFF0 -> 00000010) is +32, a slightly older stamp from
    the other channel (CAN1/CAN2 lines take turns) is a small step back, and any number of
    wraps during a quiet time is found. The PC time only has to be right to ~35 min (half a wrap).
    """

    def __init__(self) -> None:
        self._last_full: int | None = None     # newest board time ...
        self._last_pc = 0.0                    # ... and the PC time (s) it arrived

    def unwrap(self, raw: int, pc_time: float = 0.0) -> int:
        if self._last_full is None:
            self._last_full, self._last_pc = raw, pc_time
            return raw
        expected = self._last_full + int((pc_time - self._last_pc) * 1e6)
        delta = (raw - expected) & 0xFFFFFFFF
        if delta >= 0x80000000:
            delta -= 0x100000000               # closer from below
        full = expected + delta
        if full > self._last_full:             # reference = newest stamp
            self._last_full, self._last_pc = full, pc_time
        return full


# ---------------------------------------------------------------------------
# The device
# ---------------------------------------------------------------------------

class CanDevice:
    """One connected board. Use as a context manager (or call close())."""

    # ----- finding the board -----------------------------------------------

    @staticmethod
    def list_devices(timeout: float = 1.0) -> list[DeviceInfo]:
        """All boards: ports with our VID:PID that answer 'I' with '# INFO'.
        Ports another program has open are skipped."""
        return _search(USB_PID, timeout)

    @classmethod
    def find(cls, serial_number: str | None = None, **kwargs) -> CanDevice:
        """Open the first board found (or the one with this USB serial number)."""
        for d in cls.list_devices():
            if serial_number is None or d.serial_number == serial_number:
                return cls(d.port, **kwargs)
        raise DeviceNotFound("no CAN-USB board found (plugged in? port used by another program?)")

    @classmethod
    def find_generator(cls, serial_number: str | None = None, **kwargs) -> CanDevice:
        """Open the Nucleo traffic generator. Other Nucleo boards have the same
        VID:PID, so the name in the '# INFO' answer must match too."""
        for d in _search(GEN_USB_PID, timeout=1.0):
            if d.name == GEN_NAME and (serial_number is None or d.serial_number == serial_number):
                return cls(d.port, **kwargs)
        raise DeviceNotFound("no traffic generator found (Nucleo plugged in? port used by another program?)")

    # ----- connect / disconnect --------------------------------------------

    def __init__(self, port: str | None = None, *, ser=None, baudrate: int = BAUDRATE,
                 event_queue_size: int = EVENT_QUEUE_SIZE):
        """Open the port, start the reader, close both channels (known state).
        ser: an already open serial-like object instead of a port name (used by tests)."""
        if ser is None:
            if port is None:
                raise ValueError("give a port name, or use CanDevice.find()")
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baudrate
            ser.timeout = 0.1              # read() returns after 0.1 s without data
            ser.write_timeout = 1.0
            ser.dtr = True                 # board sends '# INFO' when DTR goes high
            ser.open()
        self._ser = ser
        self._ser.reset_input_buffer()

        self._replies: queue.Queue = queue.Queue()
        self._events: queue.Queue = queue.Queue(maxsize=event_queue_size)
        self.events_dropped = 0            # events thrown away because nobody read them

        self._unwrapper = TimeUnwrapper()
        self._cmd_lock = threading.Lock()  # one command at a time

        # Latest status lines + how many arrived (status()/info() wait for a NEW one).
        self._cond = threading.Condition()
        self._bus: dict[int, BusStatus] = {}
        self._stats: dict[int, Stats] = {}
        self._bus_count = {ch: 0 for ch in p.CHANNELS}
        self._stats_count = {ch: 0 for ch in p.CHANNELS}
        self._gen: dict[int, GenStatus] = {}
        self._gen_count = {ch: 0 for ch in p.CHANNELS}
        self._gen_count_at_reply = dict(self._gen_count)   # its value when the last reply came
        self._info: Info | None = None
        self._info_count = 0

        self._closed = False
        self._stop = threading.Event()
        self._reader_done = False
        self._reader_error: BaseException | None = None
        self._thread = threading.Thread(target=self._reader_loop, name="canlink-reader", daemon=True)
        self._thread.start()

        try:
            # The board may still hold an unfinished line (noise, a program that was killed).
            # A bare '\r' ends it, so it cannot get glued to our first command. Its error
            # reply arrives during the short wait and is dropped by the next command().
            self._write("")
            time.sleep(0.05)
            for ch in p.CHANNELS:
                self.close_channel(ch)
            time.sleep(0.05)               # let frames left over from an earlier session arrive...
            self.drain()                   # ...and throw them away (also the '# INFO' from DTR)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Close both channels (errors ignored), stop the reader, close the port."""
        if self._closed:
            return
        try:
            if not self._reader_done:
                for ch in p.CHANNELS:
                    try:
                        self.close_channel(ch)
                    except CanLinkError:
                        pass
        finally:                           # whatever happened: never leave the port open
            self._closed = True
            self._stop.set()
            try:
                self._thread.join(timeout=1.0)
            finally:
                self._ser.close()

    def __enter__(self) -> CanDevice:
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ----- commands -----------------------------------------------------------

    def command(self, line: str, timeout: float = REPLY_TIMEOUT) -> Ok | Version:
        """Send one raw command line (without '\\r') and return its reply.
        Raises CommandError on an error reply, DeviceTimeout if none comes."""
        with self._cmd_lock:
            return self._command_locked(line, timeout)

    def _command_locked(self, line: str, timeout: float = REPLY_TIMEOUT) -> Ok | Version:
        """command() for callers that already hold _cmd_lock."""
        self._check_alive()
        while True:                        # drop late replies of an earlier timed-out command
            try:
                self._replies.get_nowait()
            except queue.Empty:
                break
        self._write(line)
        try:
            reply = self._replies.get(timeout=timeout)
        except queue.Empty:
            self._check_alive()
            raise DeviceTimeout(f"no reply to {line!r}") from None
        if reply is None:                  # reader stopped while we waited
            self._check_alive()
        if isinstance(reply, Error):
            raise CommandError(line, reply.reason)
        return reply

    def open_channel(self, ch: int) -> None:
        self.command(p.cmd_open(ch))

    def close_channel(self, ch: int) -> None:
        self.command(p.cmd_close(ch))

    def set_bitrate(self, ch: int, bitrate: int) -> None:
        """Nominal bit rate in bit/s, e.g. 500_000. Channel must be closed."""
        code = p.NOMINAL_BITRATE_CODES.get(bitrate)
        if code is None:
            raise ValueError(f"no S code for {bitrate} bit/s")
        self.command(p.cmd_bitrate(ch, code))

    def set_data_bitrate(self, ch: int, bitrate: int) -> None:
        """FD data bit rate in bit/s, e.g. 2_000_000. Channel must be closed."""
        code = p.DATA_BITRATE_CODES.get(bitrate)
        if code is None:
            raise ValueError(f"no Y code for {bitrate} bit/s")
        self.command(p.cmd_data_bitrate(ch, code))

    def set_silent(self, ch: int, on: bool) -> None:
        """Listen-only mode. Channel must be closed."""
        self.command(p.cmd_silent(ch, on))

    def set_auto_retx(self, ch: int, on: bool) -> None:
        """Automatic retransmission. Channel must be closed."""
        self.command(p.cmd_auto_retx(ch, on))

    def send(self, frame: Frame, retry_timeout: float = SEND_RETRY_TIMEOUT) -> None:
        """Queue a frame for sending. On TX_FULL, retry every ~1 ms until retry_timeout.
        OK only means 'queued in the TX FIFO', not 'delivered' (see # BUS lines).
        Note: the board's tx_full counter (# STAT) counts every rejected try, retries included."""
        line = p.frame_to_command(frame)   # ValueError for a bad frame, before sending anything
        deadline = time.monotonic() + retry_timeout
        while True:
            try:
                self.command(line)
                return
            except CommandError as e:
                if e.reason != "TX_FULL" or time.monotonic() >= deadline:
                    raise
            time.sleep(0.001)

    def version(self) -> str:
        """Firmware version text, e.g. '0.1.0'."""
        reply = self.command(p.cmd_version())
        if not isinstance(reply, Version):
            raise CanLinkError(f"expected a version reply, got {reply!r}")
        return reply.text

    def info(self, timeout: float = REPLY_TIMEOUT) -> Info:
        """Ask for '# INFO'. The line also stays in the event queue."""
        with self._cmd_lock:
            self._check_alive()
            with self._cond:
                before = self._info_count
            self._write(p.cmd_info())
            self._wait_for(lambda: self._info_count > before, timeout, "'# INFO' line")
        return self._info

    def status(self, ch: int, timeout: float = REPLY_TIMEOUT) -> tuple[BusStatus, Stats]:
        """Send '<ch>E', wait for the '# BUS' + '# STAT' lines it causes.
        They are taken from the reader's 'latest status' memory, NOT out of the
        event queue, so no frames or status lines are swallowed."""
        line = p.cmd_status(ch)
        with self._cmd_lock:
            self._check_alive()
            with self._cond:
                bus_before = self._bus_count[ch]
                stats_before = self._stats_count[ch]
            self._write(line)
            self._wait_for(lambda: self._bus_count[ch] > bus_before and self._stats_count[ch] > stats_before,
                           timeout, f"status reply to {line!r}")
        with self._cond:
            return self._bus[ch], self._stats[ch]

    # ----- traffic generator (Nucleo only, spec section 9) -------------------------

    def generate(self, ch: int, frame_type: str, id: int, dlc: int, count: int, rate: int,
                 wait: bool = True, timeout: float | None = None) -> GenStatus | None:
        """Let the Nucleo send `count` numbered frames at `rate` frames/s (0 = maximum).
        frame_type: t T d D b B. The channel must be open.
        wait=True:  returns the final GenStatus (state DONE, or STOPPED if someone stopped it).
                    After `timeout` s (default: calculated from count and rate) the generation
                    is stopped and DeviceTimeout raised, e.g. when nobody ACKs the frames.
        wait=False: returns None at once. Needed for count=0 (endless); end it with gen_stop()."""
        line = p.cmd_gen(ch, frame_type, id, dlc, count, rate)   # ValueError before sending anything
        if wait and count == 0:
            raise ValueError("an endless generation (count=0) needs wait=False")
        with self._cmd_lock:
            self._command_locked(line)
            # '# GEN' lines that came BEFORE the OK belong to an earlier generation
            before = self._gen_count_at_reply[ch]
        if not wait:
            return None
        if timeout is None:
            timeout = _gen_seconds(dlc, count, rate) + GEN_EXTRA_TIME
        try:
            self._wait_for(lambda: self._gen_count[ch] > before
                           and self._gen[ch].state in ("DONE", "STOPPED"),
                           timeout, "end of the generation")
        except DeviceTimeout:
            bus, _ = self.status(ch)           # before the stop: stopping may restart the channel
            result = self.gen_stop(ch)
            raise DeviceTimeout(f"generation on CAN{ch} not finished after {timeout:.1f} s, stopped it: "
                                f"{result.sent} of {count} frames sent, bus state {bus.state}, "
                                f"last error {bus.lec}") from None
        with self._cond:
            return self._gen[ch]

    def gen_stop(self, ch: int) -> GenStatus:
        """Stop the generation and return its result (the last result if none was running)."""
        self.command(p.cmd_gen_stop(ch))
        return self.gen_status(ch)

    def gen_status(self, ch: int, timeout: float = REPLY_TIMEOUT) -> GenStatus:
        """Ask for the current '# GEN' line, e.g. to see `sent` of a running generation."""
        line = p.cmd_status(ch)
        with self._cmd_lock:
            self._check_alive()
            with self._cond:
                before = self._gen_count[ch]
            self._write(line)
            self._wait_for(lambda: self._gen_count[ch] > before, timeout, f"'# GEN' reply to {line!r}")
        with self._cond:
            return self._gen[ch]

    # ----- events ----------------------------------------------------------------

    def recv(self, timeout: float | None = None):
        """Next event (Frame, BusStatus, Stats, GenStatus, Info, ParseError), or None after timeout.
        timeout=None waits forever."""
        end = None if timeout is None else time.monotonic() + timeout
        while True:
            wait = 0.1 if end is None else min(0.1, end - time.monotonic())
            if wait <= 0:
                return None
            try:
                return self._events.get(timeout=wait)
            except queue.Empty:
                self._check_alive()        # reader gone -> raise instead of waiting forever

    def collect(self, seconds: float) -> list:
        """All events that arrive during the next `seconds`."""
        out = []
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            ev = self.recv(left)
            if ev is not None:
                out.append(ev)
        return out

    def drain(self) -> list:
        """All events already waiting, without waiting for more."""
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out

    # ----- internals ------------------------------------------------------------

    def _write(self, line: str) -> None:
        try:
            self._ser.write((line + "\r").encode("ascii"))
        except serial.SerialTimeoutException:   # the board does not take any data (hangs, halted)
            raise DeviceTimeout(f"could not send {line!r}, the board does not respond") from None
        except serial.SerialException as e:     # e.g. cable pulled
            raise ConnectionLost(f"connection to the board lost: {e}") from e

    def _check_alive(self) -> None:
        if self._closed:
            raise CanLinkError("device is closed")
        if self._reader_done:
            raise ConnectionLost(f"connection to the board lost: {self._reader_error!r}")

    def _wait_for(self, predicate, timeout: float, what: str) -> None:
        """Wait until predicate() is true (checked whenever a status line arrives)."""
        end = time.monotonic() + timeout
        with self._cond:
            while not (ok := predicate()) and not self._reader_done:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._cond.wait(min(left, 0.2))   # short waits: on Windows Ctrl+C only works in between
        self._check_alive()
        if not ok:
            raise DeviceTimeout(f"no {what}")

    def _reader_loop(self) -> None:
        """Background thread: bytes -> lines -> objects -> queues."""
        buf = b""
        try:
            while not self._stop.is_set():
                chunk = self._ser.read(self._ser.in_waiting or 1)
                if not chunk:
                    continue
                now = time.perf_counter()      # all lines of one chunk share this PC time
                buf += chunk
                if b"\n" not in chunk:
                    continue
                *lines, buf = buf.split(b"\n")  # the last piece is an unfinished line
                for raw in lines:
                    self._handle_line(raw.decode("ascii", "replace"), now)
        except Exception as e:                  # e.g. SerialException when the cable is pulled
            self._reader_error = e
        finally:
            with self._cond:
                self._reader_done = True
                self._cond.notify_all()
            self._replies.put(None)             # wake a command waiting for a reply

    def _handle_line(self, text: str, now: float) -> None:
        msg = p.parse_line(text)
        if isinstance(msg, Frame):              # most common first
            msg.time_us = self._unwrapper.unwrap(msg.time_us, now)
            msg.pc_time = now
        elif isinstance(msg, (Ok, Error, Version)):
            self._gen_count_at_reply = dict(self._gen_count)
            self._replies.put(msg)
            return
        elif isinstance(msg, (BusStatus, Stats, GenStatus, Info)):
            with self._cond:
                if isinstance(msg, BusStatus):
                    self._bus[msg.ch] = msg
                    self._bus_count[msg.ch] += 1
                elif isinstance(msg, Stats):
                    self._stats[msg.ch] = msg
                    self._stats_count[msg.ch] += 1
                elif isinstance(msg, GenStatus):
                    self._gen[msg.ch] = msg
                    self._gen_count[msg.ch] += 1
                else:
                    self._info = msg
                    self._info_count += 1
                self._cond.notify_all()
        try:
            self._events.put_nowait(msg)
        except queue.Full:
            self.events_dropped += 1


def _gen_seconds(dlc: int, count: int, rate: int) -> float:
    """Upper estimate of how long a generation takes at 500 kbit/s (the only bit rate for now).
    100 bits per frame + 10 per data byte is a bit more than the longest real frame
    (extended ID, all stuff bits). A slow bus can take longer than count / rate."""
    bus_time = count * (100 + 10 * p.dlc_to_len(dlc)) / 500_000
    return max(bus_time, count / rate if rate else 0.0)


def _search(pid: int, timeout: float) -> list[DeviceInfo]:
    """All ports with VID:PID USB_VID:pid that answer 'I' with '# INFO'."""
    found = []
    for port in sorted(list_ports.comports(), key=lambda x: x.device):
        if port.vid != USB_VID or port.pid != pid:
            continue
        info = _probe(port.device, timeout)
        if info is not None:
            found.append(DeviceInfo(port.device, info.name, info.fw, info.ch, port.serial_number))
    return found


def _probe(port: str, timeout: float) -> Info | None:
    """Open the port, send 'I', return the '# INFO' answer (or None)."""
    try:
        with serial.Serial(port, BAUDRATE, timeout=0.05, write_timeout=0.5) as s:
            s.reset_input_buffer()
            s.write(b"\rI\r")                   # first '\r' ends an unfinished line, see __init__
            buf = b""
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                buf += s.read(s.in_waiting or 1)
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    msg = p.parse_line(raw.decode("ascii", "replace"))
                    if isinstance(msg, Info):
                        return msg
    except (serial.SerialException, OSError):
        return None                             # busy or not ours
    return None
