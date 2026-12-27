"""Hardware test 7: the long run. Does the board stay stable, and does its time stay correct?

    python tests/hil/soak.py                  80 minutes
    python tests/hil/soak.py --minutes 1      short try
    python tests/hil/soak.py --plot FILE.csv  only draw the graph again, no boards needed

Needs matplotlib. Every run gets three files in tests/hil/results/:
    soak_<date>.csv           the result (same columns as the other tests)
    soak_<date>_minutes.csv   progress, one row per minute (the file for --plot)
    soak_<date>_minutes.png   the graph

The Nucleo sends classic 8-byte frames at full speed, the PCB reads them on BOTH channels.
The PCB's 32-bit clock starts again from 0 every 71.6 minutes, so 80 minutes surely contain that.
OK if no frame is lost or damaged, the time never goes back, and it still agrees with the PC clock.
Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus. Both boards must stay plugged in.
"""

import argparse
import csv
import ctypes
import sys
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg")                    # draw into a file, open no window
import matplotlib.pyplot as plt

from canlink import CanLinkError
from rig import Rig, RigError, save_csv
from sweep_load import GRAY, GRID, INK, RESULTS, SERIES

RATE = 4182                              # frames/s at full speed, only to calculate the count
WRAP_US = 2**32                          # the PCB's clock starts again after this many us
MAX_PPM = 200                            # allowed difference PCB clock - PC clock (normal: below 100) ...
MAX_DELAY_US = 50_000                    # ... plus this: frames reach the PC a little later or earlier
LONG_PAUSE_MS = 50                       # if the PC read nothing for longer than this, print it with the time of day


# ---------------------------------------------------------------------------
# Measure
# ---------------------------------------------------------------------------

def keep_pc_awake(on):
    """Windows does not go to sleep by itself while this is on. Changes no Windows setting."""
    if sys.platform == "win32":
        continuous, system_required = 0x80000000, 0x00000001
        ctypes.windll.kernel32.SetThreadExecutionState(continuous | (system_required if on else 0))


class Progress:
    """Gets every frame. Prints and saves one row per step, so a run that breaks off is not
    completely lost. The real check is done by the Checker in rig.py."""

    def __init__(self, file, step):
        self.file = file
        self.writer = csv.writer(file)
        self.writer.writerow(["minutes", "can1_per_s", "can2_per_s", "missing", "clock_diff_ms", "restarts",
                              "longest_pause_ms"])
        self.step = step                 # s
        self.first = None                # first frame of the run
        self.last = {}                   # channel -> last frame number
        self.count = {1: 0, 2: 0}        # frames since the last row
        self.missing = 0                 # gaps in the numbers, both channels
        self.restarts = 0                # how often the PCB's clock started again from 0
        self.diff_us = 0.0               # PCB time - PC time since the first frame
        self.newest_us = 0
        self.pause_ms = 0.0              # longest time without new data from the port since the last row ...
        self.longest_ms = 0.0            # ... and in the whole run

    def feed(self, f):
        if self.first is None:
            self.first, self.newest_us, self.row_time = f, f.time_us, f.pc_time
            self.read_time = f.pc_time   # when the PC last got data
        if f.pc_time != self.read_time:
            pause = 1000 * (f.pc_time - self.read_time)
            self.read_time = f.pc_time
            self.pause_ms = max(self.pause_ms, pause)
            self.longest_ms = max(self.longest_ms, pause)
            if pause > LONG_PAUSE_MS:
                print(f"         {datetime.now():%H:%M:%S} the PC got no data for {pause:.0f} ms", flush=True)
        number = int.from_bytes(f.data[:4], "big")
        self.missing += number - self.last.get(f.ch, -1) - 1
        self.last[f.ch] = number
        self.count[f.ch] += 1
        if f.time_us // WRAP_US > self.newest_us // WRAP_US:
            self.restarts += 1
            print(f"         the PCB's clock started again from 0 (restart {self.restarts})", flush=True)
        self.newest_us = max(self.newest_us, f.time_us)
        self.diff_us = (f.time_us - self.first.time_us) - 1e6 * (f.pc_time - self.first.pc_time)
        if f.pc_time - self.row_time >= self.step:
            self.row(f)

    def row(self, f):
        seconds = f.pc_time - self.row_time
        per_s = [self.count[ch] / seconds for ch in (1, 2)]
        minutes = (f.pc_time - self.first.pc_time) / 60
        self.writer.writerow([f"{minutes:.3f}", *(f"{r:.1f}" for r in per_s), self.missing,
                              f"{self.diff_us / 1000:.2f}", self.restarts, f"{self.pause_ms:.1f}"])
        self.file.flush()
        print(f"{minutes:6.1f} min  CAN1 {per_s[0]:.0f}/s  CAN2 {per_s[1]:.0f}/s  missing {self.missing}  "
              f"PCB clock - PC clock {self.diff_us / 1000:+.1f} ms  longest pause {self.pause_ms:.0f} ms", flush=True)
        self.pause_ms = 0.0
        self.count = {1: 0, 2: 0}
        self.row_time = f.pc_time


def evaluate(results, progress, minutes):
    """Print the result. True if everything is OK."""
    print()
    for r in results:
        print(f"CAN{r.ch}: sent {r.sent}, received {r.received}, lost {r.lost}, damaged {r.damaged}, "
              f"time errors {r.time_errors}  {'OK' if r.ok else 'FAIL'}")
        for problem in r.problems:
            print(f"  - {problem}")
    if progress.first is None:
        return False
    length_us = progress.newest_us - progress.first.time_us
    ppm = 1e6 * progress.diff_us / length_us
    time_ok = abs(progress.diff_us) <= MAX_DELAY_US + length_us * MAX_PPM / 1e6
    print(f"clock: {progress.restarts} restarts, PCB - PC {progress.diff_us / 1000:+.1f} ms = {ppm:+.1f} ppm  "
          f"{'OK' if time_ok else 'FAIL'}")
    print(f"longest time without new data: {progress.longest_ms:.0f} ms")
    restart_ok = progress.restarts > 0 or minutes * 60e6 < WRAP_US
    if not restart_ok:
        print("  - the clock should have started again from 0 at least once")
    return all(r.ok for r in results) and time_ok and restart_ok


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

def plot(csv_file, png_file):
    with csv_file.open(newline="", encoding="utf-8") as file:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file)]
    if not rows:
        return False
    minutes = [r["minutes"] for r in rows]
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": GRAY, "ytick.color": GRAY})
    fig, (left, right) = plt.subplots(1, 2, figsize=(6.7, 3.2), layout="constrained")
    for ax in (left, right):
        ax.grid(color=GRID, linewidth=0.75)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color(GRID)
        ax.tick_params(length=0)
        ax.set_xlim(0, max(minutes) * 1.02)
    for ch, (name, color, _, _) in SERIES.items():       # CAN1 thin on top of CAN2, both stay visible
        left.plot(minutes, [r[f"can{ch}_per_s"] for r in rows], color=color, linewidth=4 if ch == 2 else 1.5,
                  label=name)
    left.set_ylim(0, 1.3 * max(r["can1_per_s"] for r in rows))
    handles, names = left.get_legend_handles_labels()
    left.legend(handles[::-1], names[::-1], loc="lower left", frameon=False)
    left.set_title(f"Received frames per second ({rows[-1]['missing']:.0f} missing)", loc="left",
                   fontsize=9, color=GRAY)
    right.plot(minutes, [r["clock_diff_ms"] for r in rows], color=SERIES[1][1], linewidth=1.5)
    right.set_title("PCB clock − PC clock (ms)", loc="left", fontsize=9, color=GRAY)
    for before, after in zip(rows, rows[1:]):
        if after["restarts"] > before["restarts"]:
            right.axvline(after["minutes"], color=GRAY, linewidth=1.1, dashes=(6, 4))
            late = after["minutes"] > max(minutes) / 2   # label on the side with more room
            right.annotate("clock starts\nagain from 0", (after["minutes"], 0.04), xytext=(-4 if late else 4, 0),
                           xycoords=("data", "axes fraction"), textcoords="offset points",
                           ha="right" if late else "left", va="bottom", color=GRAY,
                           bbox={"facecolor": "white", "edgecolor": "none", "pad": 1})
    fig.supxlabel("Time (minutes)", fontsize=9)
    fig.savefig(png_file, dpi=300)
    plt.close(fig)
    return True


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Test 7: long run at full speed on both channels.")
    parser.add_argument("--minutes", type=float, default=80, help="length of the run (default 80)")
    parser.add_argument("--build", choices=("Release", "Debug"), default="Release",
                        help="build type flashed on the boards, only stored in the results")
    parser.add_argument("--plot", metavar="FILE.csv", type=Path, help="only draw the graph of this file")
    args = parser.parse_args()
    if args.plot:
        plot(args.plot, args.plot.with_suffix(".png"))
        print(f"saved: {args.plot.with_suffix('.png')}")
        return 0

    count = round(args.minutes * 60 * RATE)
    run_file = RESULTS / f"soak_{datetime.now():%Y-%m-%d_%H%M}.csv"
    minutes_file = run_file.with_name(f"{run_file.stem}_minutes.csv")
    RESULTS.mkdir(parents=True, exist_ok=True)
    print(f"{datetime.now():%H:%M} reading {count} frames per channel, about {args.minutes:g} minutes "
          "(Ctrl+C stops) ...", flush=True)
    keep_pc_awake(True)
    try:
        with minutes_file.open("w", newline="", encoding="utf-8") as file:
            progress = Progress(file, step=60 if args.minutes >= 10 else 5)
            with Rig.open(build=args.build) as rig:
                results = rig.run("t", 0x123, 8, count, 0, on_frame=progress.feed)
    except (CanLinkError, RigError) as e:
        print(f"error: {e}\nprogress until then: {minutes_file}")
        return 1
    except KeyboardInterrupt:
        print(f"stopped, no result. Progress until then: {minutes_file}")
        return 1
    finally:
        keep_pc_awake(False)

    if args.minutes * 60e6 > 0.95 * WRAP_US:
        for r in results:
            r.gen_rate = None            # the Nucleo's own 32-bit time cannot measure such a long run
    save_csv(run_file, results)
    ok = evaluate(results, progress, args.minutes)
    drawn = plot(minutes_file, minutes_file.with_suffix(".png"))
    print(f"\n{'OK' if ok else 'NOT OK'}\nsaved: {run_file}\n       {minutes_file}")
    if drawn:
        print(f"       {minutes_file.with_suffix('.png')}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
