"""Hardware test 8: how long does a frame take through the board and back?

    python tests/hil/latency.py                  measure (a few seconds) and draw the histogram
    python tests/hil/latency.py --plot FILE.csv  only draw the histogram again, no board needed

Needs matplotlib. Every measurement gets its own CSV + PNG in tests/hil/results/.

Only the PCB is used: it sends 1000 classic 8-byte frames on CAN1, one at a time, and receives
them on CAN2. The time goes from just before send() until canlink has read the frame:
    PC -> USB -> board -> CAN1 -> CAN2 -> board -> USB -> PC
So it contains both directions: an upper limit for the time the board needs to report a frame.
No pass/fail for the times. Only missing or damaged frames are a problem.
Wiring: PCB CAN1 and CAN2 on one bus. The Nucleo may stay connected, it is not used.
"""

import argparse
import csv
import math
import random
import sys
import time
from datetime import datetime
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use("Agg")                    # draw into a file, open no window
import matplotlib.pyplot as plt

from canlink import BusStatus, CanDevice, CanLinkError, Frame, ParseError
from rig import BITRATE
from sweep_load import GRAY, GRID, INK, RESULTS, SERIES

SEND_CH, READ_CH = 1, 2
CAN_ID = 0x123
COUNT = 1000
TIMEOUT = 1.0                            # s, a frame that needs longer counts as never arrived
MAX_WAIT = 0.005                         # s, random wait of 1 ... 5 ms before every frame


# ---------------------------------------------------------------------------
# Measure
# ---------------------------------------------------------------------------

def open_channels(pcb):
    """Same settings on both channels. CAN2 opens first: it has to ACK the first frame."""
    for ch in (SEND_CH, READ_CH):
        pcb.close_channel(ch)            # settings can only be changed while closed
        pcb.set_bitrate(ch, BITRATE)
        pcb.set_silent(ch, False)
        pcb.set_auto_retx(ch, True)
    pcb.open_channel(READ_CH)
    pcb.open_channel(SEND_CH)


def one_frame(pcb, number, problems):
    """Send frame `number` and wait for it. Returns its time in ms, None = never arrived."""
    data = number.to_bytes(4, "big") + bytes(range(4, 8))
    start = time.perf_counter()
    pcb.send(Frame(ch=SEND_CH, id=CAN_ID, data=data))
    while (left := start + TIMEOUT - time.perf_counter()) > 0:
        ev = pcb.recv(timeout=left)
        if isinstance(ev, Frame):
            if ev.ch == READ_CH and ev.data[:4] == data[:4]:      # ours, not a late older one
                if (ev.id, ev.ext, ev.rtr, ev.fd, ev.data) != (CAN_ID, False, False, False, data):
                    problems.append(f"frame {number} is damaged: id={ev.id:X} data={ev.data.hex(' ')}")
                return 1000 * (ev.pc_time - start)                # pc_time = when canlink read it
            problems.append(f"unexpected frame while waiting for {number}: CAN{ev.ch} id={ev.id:X} "
                            f"data={ev.data.hex(' ')}")
        elif isinstance(ev, ParseError):
            problems.append(f"unreadable line while waiting for {number}: {ev.line[:40]!r}")
        elif isinstance(ev, BusStatus) and ev.state != "ACTIVE":
            problems.append(f"CAN{ev.ch} went {ev.state} at frame {number} (lec={ev.lec})")
    return None


def measure(pcb):
    """All frames. Returns (times in ms with None = never arrived, problems)."""
    problems, times = [], []
    try:
        open_channels(pcb)
        before = {ch: pcb.status(ch)[1] for ch in (SEND_CH, READ_CH)}
        pcb.drain()
        for number in range(COUNT):
            # Without a random wait every frame would start right after the one before arrived,
            # so always at a similar point of the 1 ms USB frame.
            time.sleep(random.uniform(0.001, MAX_WAIT))
            times.append(one_frame(pcb, number, problems))
        for ch, old in before.items():
            bus, new = pcb.status(ch)
            if bus.state != "ACTIVE":
                problems.append(f"CAN{ch} is {bus.state} at the end (tec={bus.tec} rec={bus.rec})")
            for name in ("hw_lost", "ring_drop", "tx_full"):
                if getattr(new, name) != getattr(old, name):
                    problems.append(f"CAN{ch} {name} +{getattr(new, name) - getattr(old, name)}")
        if pcb.events_dropped:
            problems.append(f"{pcb.events_dropped} events dropped, the PC was too slow")
    finally:
        for ch in (SEND_CH, READ_CH):
            try:
                pcb.close_channel(ch)
            except CanLinkError:
                pass                     # do not hide the error that got us here
    return times, problems


def save_times(path, times, pcb_fw, build):
    """One row per frame. An empty latency_ms = never arrived."""
    path.parent.mkdir(parents=True, exist_ok=True)
    date = datetime.now().isoformat(timespec="seconds")
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["date", "pcb_fw", "build", "frame_type", "id", "dlc", "count", "number", "latency_ms"])
        for number, ms in enumerate(times):
            writer.writerow([date, pcb_fw, build, "t", CAN_ID, 8, len(times), number,
                             "" if ms is None else f"{ms:.4f}"])


def load_times(path):
    with path.open(newline="", encoding="utf-8") as file:
        return [float(r["latency_ms"]) if r["latency_ms"] else None for r in csv.DictReader(file)]


# ---------------------------------------------------------------------------
# Evaluate
# ---------------------------------------------------------------------------

def percentile(values, percent):
    """The smallest value that is not exceeded by `percent` % of the frames."""
    return sorted(values)[math.ceil(len(values) * percent / 100) - 1]


def print_table(times):
    arrived = [t for t in times if t is not None]
    print(f"\nframes sent:     {len(times)}\nnever arrived:   {len(times) - len(arrived)}")
    if arrived:
        print(f"fastest:         {min(arrived):.2f} ms\n"
              f"median:          {median(arrived):.2f} ms\n"
              f"99th percentile: {percentile(arrived, 99):.2f} ms\n"
              f"worst:           {max(arrived):.2f} ms (frame {times.index(max(arrived))})")


# ---------------------------------------------------------------------------
# Histogram
# ---------------------------------------------------------------------------

BIN = 0.05                               # ms per bar


def plot(times, png_file):
    arrived = [t for t in times if t is not None]
    middle, p99 = median(arrived), percentile(arrived, 99)
    right = BIN * math.ceil(2 * p99 / BIN)             # a few very slow frames must not squeeze the rest
    outside = sum(t > right for t in arrived)

    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": GRAY, "ytick.color": GRAY})
    fig, ax = plt.subplots(figsize=(6.7, 3.2), layout="constrained")
    ax.grid(axis="y", color=GRID, linewidth=0.75)
    ax.set_axisbelow(True)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(length=0)
    ax.hist([t for t in arrived if t <= right], bins=[i * BIN for i in range(round(right / BIN) + 1)],
            rwidth=0.85, color=SERIES[1][1])
    ax.set_xlim(0, right)
    top = ax.get_ylim()[1] * 1.12                        # room for the two labels
    ax.set_ylim(0, top)
    for value, name, side in ((middle, "median", "right"), (p99, "99 % within", "left")):
        ax.axvline(value, color=GRAY, linewidth=1.1, dashes=(6, 4))
        ax.annotate(f"{name}\n{value:.2f} ms", (value, top), xytext=(-4 if side == "right" else 4, -2),
                    textcoords="offset points", ha=side, va="top", color=GRAY,
                    bbox={"facecolor": "white", "edgecolor": "none", "pad": 1})
    if outside:
        ax.annotate(f"{outside} slower, worst {max(arrived):.1f} ms →", (right, 0), xytext=(-2, 12),
                    textcoords="offset points", ha="right", va="bottom", color=GRAY)
    ax.set_xlabel("Time from send on CAN1 until received on CAN2, both ways over USB (ms)")
    ax.set_ylabel("Frames")
    fig.savefig(png_file, dpi=300)
    plt.close(fig)


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Test 8: time of a frame through the board and back.")
    parser.add_argument("--build", choices=("Release", "Debug"), default="Release",
                        help="build type flashed on the board, only stored in the results")
    parser.add_argument("--plot", metavar="FILE.csv", type=Path, help="only draw the histogram of this file")
    args = parser.parse_args()

    problems = []
    csv_file = args.plot or RESULTS / f"latency_{datetime.now():%Y-%m-%d_%H%M}.csv"
    if args.plot:
        times = load_times(csv_file)
    else:
        print(f"sending {COUNT} frames one at a time ...", flush=True)
        try:
            with CanDevice.find() as pcb:
                pcb_fw = pcb.version()
                times, problems = measure(pcb)
        except CanLinkError as e:
            print(f"error: {e}")
            return 1
        save_times(csv_file, times, pcb_fw, args.build)

    print_table(times)
    missing = times.count(None)
    for problem in problems[:10]:
        print(f"PROBLEM: {problem}")
    if len(problems) > 10:
        print(f"... and {len(problems) - 10} more problems")
    print(f"\nsaved: {csv_file}")
    if missing < len(times):
        plot(times, csv_file.with_suffix(".png"))
        print(f"       {csv_file.with_suffix('.png')}")
    return 1 if problems or missing else 0


if __name__ == "__main__":
    sys.exit(main())
