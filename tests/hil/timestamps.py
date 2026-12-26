"""Hardware test 5: how exact are the PCB's timestamps?

    python tests/hil/timestamps.py                  measure (about 1 minute) and draw the graph
    python tests/hil/timestamps.py --plot FILE.csv  only draw the graph again, no boards needed

Needs matplotlib. Every measurement gets three files in tests/hil/results/:
    timestamps_<date>.csv         the run itself (same columns as the other tests)
    timestamps_<date>_times.csv   both timestamps of every frame (the file for --plot)
    timestamps_<date>_times.png   the graph

The Nucleo sends one frame every 1000 us, the PCB reads it on BOTH channels.
1. The same frame on CAN1 and CAN2: both channels see it at the same moment, so both timestamps
   must be the same. This is the real test: OK if they never differ by more than 1 us.
2. The time between two frames: should be 1000 us. No OK/FAIL, because it also contains the
   Nucleo's own inaccuracy (it starts a frame a few us early or late, and its crystal runs
   slightly faster or slower than the PCB's).
Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus.
"""

import argparse
import csv
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from statistics import mean, pstdev

import matplotlib
matplotlib.use("Agg")                    # draw into a file, open no window
import matplotlib.pyplot as plt

from canlink import CanLinkError
from rig import Rig, RigError, save_csv

RESULTS = Path(__file__).parent / "results"

COUNT = 60_000                           # one minute
RATE = 1000                              # frames/s
INTERVAL = 1_000_000 // RATE             # us
MAX_DIFFERENCE = 1                       # us, the resolution of the timestamps


# ---------------------------------------------------------------------------
# Measure
# ---------------------------------------------------------------------------

def measure(rig):
    """One run. Returns its Results and the times: {1: [us of frame 0, 1, ...], 2: [...]}."""
    times = {1: [], 2: []}
    results = rig.run("t", 0x123, 8, COUNT, RATE, on_frame=lambda f: times[f.ch].append(f.time_us))
    return results, times


def save_times(path, times):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["number", "can1_us", "can2_us"])
        writer.writerows((n, t1, t2) for n, (t1, t2) in enumerate(zip(times[1], times[2], strict=True)))


def load_times(path):
    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    return {1: [int(r["can1_us"]) for r in rows], 2: [int(r["can2_us"]) for r in rows]}


# ---------------------------------------------------------------------------
# Evaluate
# ---------------------------------------------------------------------------

def differences(times):
    """Same frame, CAN2 time - CAN1 time, in us."""
    return [t2 - t1 for t1, t2 in zip(times[1], times[2])]


def intervals(times, ch):
    """Time from each frame to the next one, in us."""
    return [b - a for a, b in zip(times[ch], times[ch][1:])]


def print_table(times):
    """Print everything the thesis needs. True if the timestamps of both channels agree."""
    diffs = differences(times)
    print(f"\nThe same frame, CAN2 time - CAN1 time ({len(diffs)} frames):")
    for value, frames in sorted(Counter(diffs).items()):
        print(f"  {value:4d} us  {frames:>7} frames  {100 * frames / len(diffs):7.3f} %")
    worst = max(abs(d) for d in diffs)
    ok = worst <= MAX_DIFFERENCE
    print(f"  largest difference: {worst} us -> {'OK' if ok else 'NOT OK'} (allowed: {MAX_DIFFERENCE} us)")

    print("\nTime between two frames:")
    print(f"{'':>6} {'mean us':>10} {'std dev':>8} {'min':>6} {'max':>6} {'within +-10 us':>15}")
    for ch in (1, 2):
        gaps = intervals(times, ch)
        close = sum(abs(g - INTERVAL) <= 10 for g in gaps)
        print(f"  CAN{ch} {mean(gaps):>10.4f} {pstdev(gaps):>8.3f} {min(gaps):>6} {max(gaps):>6} "
              f"{100 * close / len(gaps):>13.3f} %")
    print(f"  the clocks of the two boards differ by {(mean(gaps) / INTERVAL - 1) * 1e6:+.1f} ppm")
    return ok


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

INK, GRAY, GRID, BLUE = "#191919", "#666666", "#e4e4e4", "#257de0"


def plot(times, png_file):
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": GRAY, "ytick.color": GRAY})
    fig, (left, right) = plt.subplots(1, 2, figsize=(6.7, 3.2), layout="constrained")
    for ax, values, title, label in (
            (left, differences(times), "The same frame on both channels", "CAN2 time − CAN1 time (µs)"),
            (right, intervals(times, 1), "Time between two frames (CAN1)", "Interval (µs)")):
        ax.grid(axis="y", color=GRID, linewidth=0.75)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(length=0)
        counts = Counter(values)                         # one bar per us, the smallest step there is
        ax.bar(counts.keys(), [100 * n / len(values) for n in counts.values()], width=0.8, color=BLUE)
        ax.set_title(title, loc="left", fontsize=9, color=GRAY)
        ax.set_xlabel(label)
    left.set_ylabel("Frames (%)")
    reach = max(3, *(abs(d) for d in differences(times)))
    left.set_xlim(-reach - 0.5, reach + 0.5)
    for value, n in Counter(differences(times)).items():
        left.annotate(f"{100 * n / len(times[1]):.2f} %", (value, 100 * n / len(times[1])), xytext=(0, 2),
                      textcoords="offset points", ha="center", va="bottom", fontsize=8)
    fig.savefig(png_file, dpi=300)
    plt.close(fig)


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Test 5: how exact are the PCB's timestamps?")
    parser.add_argument("--build", choices=("Release", "Debug"), default="Release",
                        help="build type flashed on the boards, only stored in the results")
    parser.add_argument("--plot", metavar="FILE.csv", type=Path, help="only draw the graph of this file")
    args = parser.parse_args()

    if args.plot:
        times_file = args.plot
        times = load_times(times_file)
    else:
        run_file = RESULTS / f"timestamps_{datetime.now():%Y-%m-%d_%H%M}.csv"
        times_file = run_file.with_name(f"{run_file.stem}_times.csv")
        print(f"reading {COUNT} frames at {RATE}/s ...", flush=True)
        try:
            with Rig.open(build=args.build) as rig:
                results, times = measure(rig)
        except (CanLinkError, RigError) as e:
            print(f"error: {e}")
            return 1
        save_csv(run_file, results)
        for r in results:
            print(f"CAN{r.ch}: sent {r.sent}, received {r.received}, lost {r.lost}  {'OK' if r.ok else 'FAIL'}")
            for problem in r.problems:
                print(f"  - {problem}")
        if not all(r.ok for r in results):
            # With a missing or doubled frame the n-th time of CAN1 and CAN2 is not the same frame.
            print("the run had problems, so the times are not evaluated")
            return 1
        save_times(times_file, times)

    ok = print_table(times)
    plot(times, times_file.with_suffix(".png"))
    print(f"\nsaved: {times_file}\n       {times_file.with_suffix('.png')}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
