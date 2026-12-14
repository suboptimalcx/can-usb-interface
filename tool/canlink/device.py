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
    Info / ParseError             -> event queue  (things the board reports by itself)
- Commands run one at a time: write the line, wait for the next reply.
"""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass

import serial
from serial.tools import list_ports

from . import protocol as p
from .protocol import BusStatus, Error, Frame, Info, Ok, Stats, Version

USB_VID = 0x0483            # ST default VID:PID, set in CubeMX
USB_PID = 0x5740
REPLY_TIMEOUT = 0.5         # s, wait for one command reply
SEND_RETRY_TIMEOUT = 1.0    # s, how long send() keeps retrying on TX_FULL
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
    Each new stamp is compared with the newest one as a SIGNED 32-bit difference, so:
    a wrap (FFFFFFF0 -> 00000010) is +32, and a slightly older stamp from the other
    channel (CAN1/CAN2 lines take turns) is a small negative step, not a wrap.
    Only fails if no frame at all arrives for more than ~35 min (half a wrap).
    """

    def __init__(self) -> None:
        self._last_raw: int | None = None
        self._last_full = 0

    def unwrap(self, raw: int) -> int:
        if self._last_raw is None:
            self._last_raw = self._last_full = raw
            return raw
        delta = (raw - self._last_raw) & 0xFFFFFFFF
        if delta >= 0x80000000:
            delta -= 0x100000000          # negative step
        full = self._last_full + delta
        if delta > 0:                     # reference = newest stamp
            self._last_raw, self._last_full = raw, full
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
        found = []
        for port in sorted(list_ports.comports(), key=lambda x: x.device):
            if port.vid != USB_VID or port.pid != USB_PID:
                continue
            info = _probe(port.device, timeout)
            if info is not None:
                found.append(DeviceInfo(port.device, info.name, info.fw, info.ch, port.serial_number))
        return found

    @classmethod
    def find(cls, serial_number: str | None = None, **kwargs) -> CanDevice:
        """Open the first board found (or the one with this USB serial number)."""
        for d in cls.list_devices():
            if serial_number is None or d.serial_number == serial_number:
                return cls(d.port, **kwargs)
        raise DeviceNotFound("no CAN-USB board found (plugged in? port used by another program?)")

    # ----- connect / disconnect --------------------------------------------

    def __init__(self, port: str | None = None, *, ser=None,
                 event_queue_size: int = EVENT_QUEUE_SIZE):
        """Open the port, start the reader, close both channels (known state).
        ser: an already open serial-like object instead of a port name (used by tests)."""
        if ser is None:
            if port is None:
                raise ValueError("give a port name, or use CanDevice.find()")
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = 115200          # ignored by USB CDC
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
        self._info: Info | None = None
        self._info_count = 0

        self._closed = False
        self._stop = threading.Event()
        self._reader_done = False
        self._reader_error: BaseException | None = None
        self._thread = threading.Thread(target=self._reader_loop, name="canlink-reader", daemon=True)
        self._thread.start()

        try:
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
        if not self._reader_done:
            for ch in p.CHANNELS:
                try:
                    self.close_channel(ch)
                except CanLinkError:
                    pass
        self._closed = True
        self._stop.set()
        self._thread.join(timeout=1.0)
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
            self._check_alive()
            while True:                    # drop late replies of an earlier timed-out command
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
            if reply is None:              # reader stopped while we waited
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

    # ----- events ----------------------------------------------------------------

    def recv(self, timeout: float | None = None):
        """Next event (Frame, BusStatus, Stats, Info, ParseError), or None after timeout.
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
        self._ser.write((line + "\r").encode("ascii"))

    def _check_alive(self) -> None:
        if self._closed:
            raise CanLinkError("device is closed")
        if self._reader_done:
            raise ConnectionLost(f"connection to the board lost: {self._reader_error!r}")

    def _wait_for(self, predicate, timeout: float, what: str) -> None:
        """Wait until predicate() is true (checked whenever a status line arrives)."""
        with self._cond:
            ok = self._cond.wait_for(lambda: predicate() or self._reader_done, timeout)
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
            msg.time_us = self._unwrapper.unwrap(msg.time_us)
            msg.pc_time = now
        elif isinstance(msg, (Ok, Error, Version)):
            self._replies.put(msg)
            return
        elif isinstance(msg, (BusStatus, Stats, Info)):
            with self._cond:
                if isinstance(msg, BusStatus):
                    self._bus[msg.ch] = msg
                    self._bus_count[msg.ch] += 1
                elif isinstance(msg, Stats):
                    self._stats[msg.ch] = msg
                    self._stats_count[msg.ch] += 1
                else:
                    self._info = msg
                    self._info_count += 1
                self._cond.notify_all()
        try:
            self._events.put_nowait(msg)
        except queue.Full:
            self.events_dropped += 1


def _probe(port: str, timeout: float) -> Info | None:
    """Open the port, send 'I', return the '# INFO' answer (or None)."""
    try:
        with serial.Serial(port, timeout=0.05, write_timeout=0.5) as s:
            s.reset_input_buffer()
            s.write(b"I\r")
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
