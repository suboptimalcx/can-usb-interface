"""Hardware test 6: what happens when the PC stops reading for a moment?

    python tests/hil/overload.py                  measure (about 2 minutes) and draw the graph
    python tests/hil/overload.py --plot FILE.csv  only draw the graph again, no boards needed

Needs matplotlib. Every measurement gets its own CSV + PNG in tests/hil/results/.

The Nucleo sends classic 8-byte frames at full speed, the PCB reads them on BOTH channels. In the
middle of every run the PC does not read the USB port for 10 ... 500 ms. The frames must wait in
the buffers (PCB and Windows). When these are full, frames get lost. Every run is OK if
- the board counted every lost frame (lost == ring_drop) and nothing else went wrong,
- afterwards everything arrives again (none of the last 1000 frames is missing).
Known: in about 1 of 20 pauses that fill the Windows buffer (50 ms and more), one USB packet (64
bytes = one frame per channel) disappears without being counted. Probably Windows loses it. Such a
run is NOT OK on purpose, and the table shows these frames as "not counted".
Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus.
"""

import argparse
import csv
import sys
import time
from collections import defaultdict
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")                    # draw into a file, open no window
import matplotlib.pyplot as plt
import serial

from canlink import CanDevice, CanLinkError, DeviceNotFound
from canlink.device import BAUDRATE
from rig import Result, Rig, RigError, save_csv
from sweep_load import GRAY, GRID, INK, RESULTS, SERIES, line_bytes

PAUSES = (10, 20, 50, 80, 90, 100, 200, 500)    # ms
REPEATS = 10
COUNT = 5000                             # frames per run, about 1.2 s
PAUSE_AT = 1000                          # the pause starts when this frame arrives
TAIL = 1000                              # the last frames of a run: all of them must arrive
LINE = line_bytes("t", 8)                # bytes per frame on USB


# ---------------------------------------------------------------------------
# Measure
# ---------------------------------------------------------------------------

class PausableSerial(serial.Serial):
    """The PCB's port, but the next read() after setting `pause` waits that long first.
    canlink reads the port in its own thread, so waiting here stops all reading."""
    pause = 0.0                          # s, set by us; 0 again once the pause is over
    paused = 0.0                         # s, how long the last pause really was
    held = 0                             # bytes that Windows had collected at the end of the pause

    def read(self, size=1):
        if self.pause:
            start = time.perf_counter()
            time.sleep(self.pause)
            self.paused = time.perf_counter() - start
            self.held = self.in_waiting
            self.pause = 0.0
        return super().read(size)


@dataclass
class PauseResult(Result):
    """A normal Result plus the CSV columns of this test."""
    pause_ms: int = 0                    # ordered pause
    real_pause_ms: float = 0.0           # measured pause
    pc_bytes: int = 0                    # held by Windows at the end of the pause (both channels)
    uncounted: int = 0                   # lost, but not counted by the board
    tail_lost: int = 0                   # how many of the last frames are missing


def open_rig(build):
    """Like Rig.open(), but with a PausableSerial for the PCB. Returns (rig, port)."""
    boards = CanDevice.list_devices()
    if not boards:
        raise DeviceNotFound("no CAN-USB board found (plugged in? port used by another program?)")
    port = PausableSerial()              # same settings as in CanDevice
    port.port = boards[0].port
    port.baudrate = BAUDRATE
    port.timeout = 0.1
    port.write_timeout = 1.0
    port.dtr = True
    port.open()
    pcb = CanDevice(ser=port)            # closes the port itself if something goes wrong
    try:
        return Rig(pcb, CanDevice.find_generator(), build), port
    except BaseException:
        pcb.close()
        raise


def run_with_pause(rig, port, pause_ms):
    """One run with one pause. Returns one PauseResult per channel."""
    tail = {1: set(), 2: set()}          # numbers of the last frames that arrived
    port.paused, port.held = 0.0, 0

    def on_frame(f):
        number = int.from_bytes(f.data[:4], "big")
        if number == PAUSE_AT and f.ch == 1:
            port.pause = pause_ms / 1000
        elif number >= COUNT - TAIL:
            tail[f.ch].add(number)

    results = rig.run("t", 0x123, 8, COUNT, 0, on_frame=on_frame)
    return [PauseResult(**vars(r), pause_ms=pause_ms, real_pause_ms=round(1000 * port.paused, 2),
                        pc_bytes=port.held, uncounted=r.lost - r.ring_drop,
                        tail_lost=TAIL - len(tail[r.ch])) for r in results]


def errors_of(r):
    """What is wrong with this run, apart from losses that the board counted itself."""
    errors = []
    expected = 2 if r.lost else 0        # "... lost" and "ring_drop ..."
    if r.uncounted or len(r.problems) != expected:
        errors += r.problems
    if r.tail_lost:
        errors.append(f"{r.tail_lost} of the last {TAIL} frames are missing")
    if r.real_pause_ms < r.pause_ms:
        errors.append(f"the pause was only {r.real_pause_ms} ms")
    return errors


def measure(rig, port, csv_file):
    """All pauses, all repeats. True if every run was OK."""
    all_ok = True
    for repeat in range(1, REPEATS + 1):
        for pause_ms in PAUSES:
            results = run_with_pause(rig, port, pause_ms)
            save_csv(csv_file, results)
            lost = "  ".join(f"CAN{r.ch} lost {r.lost:>5}" for r in results)
            print(f"{repeat:>2}/{REPEATS}  pause {pause_ms:>3} ms  {lost}", flush=True)
            for r in results:
                for error in errors_of(r):
                    all_ok = False
                    print(f"       NOT OK, CAN{r.ch}: {error}", flush=True)
    return all_ok


# ---------------------------------------------------------------------------
# Evaluate
# ---------------------------------------------------------------------------

def load_points(csv_file):
    """One dict per run and channel. bridged = how much of the pause cost no frames, in ms.
    board = the part of it that the board bridged alone, after Windows had stopped receiving.
    The rest was the Windows buffer, whose size is not always the same."""
    points = []
    with open(csv_file, newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            lost, rate, pause = int(row["lost"]), float(row["gen_rate"]), float(row["real_pause_ms"])
            bridged = pause - 1000 * lost / rate
            in_windows = int(row["pc_bytes"]) / LINE / 2 / rate * 1000       # ms of traffic, 2 channels
            points.append({"ch": int(row["ch"]), "ordered": int(row["pause_ms"]), "pause": pause,
                           "lost": lost, "rate": rate, "uncounted": int(row["uncounted"]),
                           "counted": int(row["ring_drop"]), "pc_bytes": int(row["pc_bytes"]),
                           "bridged": bridged, "board": bridged - in_windows})
    return points


def steps_of(points, ch):
    """The runs of one channel with the same pause together, shortest pause first."""
    steps = defaultdict(list)
    for p in points:
        if p["ch"] == ch:
            steps[p["ordered"]].append(p)
    return [steps[pause] for pause in sorted(steps)]


def print_table(points):
    """bridged and board only make sense where frames were lost: otherwise nothing got full."""
    print(f"\n{'pause ms':>8} {'ch':>5} {'runs':>5} {'lost mean':>10} {'min':>6} {'max':>6} {'not counted':>12} "
          f"{'bridged ms':>11} {'by the board':>13} {'Windows bytes':>16}")
    for steps in zip(steps_of(points, 1), steps_of(points, 2)):
        for step in steps:
            lost = [p["lost"] for p in step]
            full = [p for p in step if p["counted"]]          # runs in which the ring buffer was full
            bridged = f"{mean(p['bridged'] for p in full):.1f}" if full else "all"
            board = f"{mean(p['board'] for p in full):.1f}" if full else "-"
            held = f"{min(p['pc_bytes'] for p in step)}-{max(p['pc_bytes'] for p in step)}"
            print(f"{step[0]['ordered']:>8}  CAN{step[0]['ch']} {len(step):>5} {mean(lost):>10.1f} {min(lost):>6} "
                  f"{max(lost):>6} {sum(p['uncounted'] for p in step):>12} {bridged:>11} {board:>13} {held:>16}")


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

def plot(points, png_file):
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": GRAY, "ytick.color": GRAY})
    fig, (whole, zoom) = plt.subplots(1, 2, figsize=(6.7, 3.2), layout="constrained")
    rate = mean(p["rate"] for p in points)
    longest = max(p["pause"] for p in points)
    for ax in (whole, zoom):
        ax.grid(color=GRID, linewidth=0.75)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color(GRID)
        ax.tick_params(length=0)
        ax.plot([0, longest], [0, longest * rate / 1000], color=GRAY, linewidth=1.1, dashes=(6, 4),
                zorder=1, label="without buffers")
        for ch, (name, color, marker, size) in SERIES.items():
            steps = steps_of(points, ch)
            ax.plot([mean(p["pause"] for p in s) for s in steps], [mean(p["lost"] for p in s) for s in steps],
                    color=color, linewidth=1.5, zorder=2)                        # line = average
            ax.plot([p["pause"] for s in steps for p in s], [p["lost"] for s in steps for p in s], marker,
                    color=color, markersize=size, markeredgecolor="white", markeredgewidth=0.8,
                    linestyle="none", zorder=3, label=name)                      # dot = one run
    zoom.set_xlim(0, 120)
    zoom.set_ylim(-0.04 * 0.12 * rate, 0.12 * rate)
    whole.set_xlim(0, longest * 1.04)
    whole.set_ylim(bottom=-0.04 * whole.get_ylim()[1])   # room for the dots at 0
    whole.set_title("Whole range", loc="left", fontsize=9, color=GRAY)
    zoom.set_title("Close-up of short pauses", loc="left", fontsize=9, color=GRAY)
    whole.set_ylabel("Lost frames per channel")
    fig.supxlabel("Time the PC did not read (ms)", fontsize=9)
    handles, names = whole.get_legend_handles_labels()
    order = [names.index(n) for n in ("CAN1", "CAN2", "without buffers")]
    whole.legend([handles[i] for i in order], [names[i] for i in order], loc="upper left", frameon=False)
    fig.savefig(png_file, dpi=300)
    plt.close(fig)


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Test 6: what happens when the PC stops reading?")
    parser.add_argument("--build", choices=("Release", "Debug"), default="Release",
                        help="build type flashed on the boards, only stored in the results")
    parser.add_argument("--plot", metavar="FILE.csv", type=Path, help="only draw the graph of this file")
    args = parser.parse_args()

    ok = True
    csv_file = args.plot or RESULTS / f"overload_{datetime.now():%Y-%m-%d_%H%M}.csv"
    if not args.plot:
        try:
            rig, port = open_rig(args.build)
            with rig:
                ok = measure(rig, port, csv_file)
        except (CanLinkError, RigError) as e:
            print(f"error: {e}")
            return 1
    points = load_points(csv_file)
    print_table(points)
    plot(points, csv_file.with_suffix(".png"))
    print(f"\n{'all runs OK' if ok else 'SOME RUNS ARE NOT OK, see above'}" if not args.plot else "")
    print(f"saved: {csv_file}\n       {csv_file.with_suffix('.png')}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
