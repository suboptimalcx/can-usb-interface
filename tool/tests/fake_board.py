"""FakeBoard: stands in for the serial port in tests (no hardware needed)."""

import threading

import serial

INFO_LINE = "# INFO name=CAN-USB-Interface fw=0.1.0 ch=2"


class FakeBoard:
    """Behaves like an open serial.Serial connected to the board.

    write() records each command line and puts the board's answer into the read
    buffer. Default answers: V -> version, I -> # INFO, <ch>E -> # BUS + # STAT,
    anything else -> OK. `script[line]` overrides that: a list of answers (each a list
    of lines), used one per call; when used up, the default answer is back.
    """

    def __init__(self):
        self.written = []
        self.script = {}
        self.fail_read = False
        self.fail_write = None         # exception that write() raises
        self.closed = False
        self._rx = bytearray()
        self._partial = ""             # unfinished command line, like on the real board
        self._cond = threading.Condition()

    # --- serial.Serial interface used by CanDevice ---
    @property
    def in_waiting(self):
        return len(self._rx)

    def read(self, n):
        with self._cond:
            if self.fail_read:
                raise serial.SerialException("cable pulled")
            if not self._rx:
                self._cond.wait(0.01)
            data = bytes(self._rx[:n])
            del self._rx[:n]
            return data

    def write(self, data):
        if self.fail_write:
            raise self.fail_write
        *lines, self._partial = (self._partial + data.decode("ascii")).split("\r")
        for line in lines:
            if line:
                self.written.append(line)
                for answer in self._answer(line):
                    self.feed(answer + "\r\n")

    def reset_input_buffer(self):
        with self._cond:
            self._rx.clear()

    def close(self):
        self.closed = True

    # --- test helpers ---
    def feed(self, text):
        """Bytes the board 'sends' to the PC."""
        with self._cond:
            self._rx += text.encode("ascii")
            self._cond.notify_all()

    def _answer(self, line):
        if self.script.get(line):
            return self.script[line].pop(0)
        if line == "V":
            return ["V0.1.0"]
        if line == "I":
            return [INFO_LINE]
        if line in ("1E", "2E"):
            ch = line[0]
            return [f"# BUS {ch} state=ACTIVE tec=0 rec=0 lec=NONE",
                    f"# STAT {ch} hw_lost=0 ring_drop=0 tx_full=0"]
        return [""]
