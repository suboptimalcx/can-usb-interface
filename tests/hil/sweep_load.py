"""Hardware test 4: at which USB load do losses start? A measurement, so no PASS/FAIL.

    python tests/hil/sweep_load.py                  measure (about 10 minutes) and draw the graph
    python tests/hil/sweep_load.py --plot FILE.csv  only draw the graph again, no boards needed

Needs matplotlib. Every sweep gets its own CSV + PNG in tests/hil/results/.

The Nucleo sends FD+BRS frames with 64 bytes, the PCB reads them on BOTH channels. This is the
most data the board can get. The rate goes up step by step, all steps are repeated 3 times.
Wiring: Nucleo -> PCB CAN1 and CAN2 on one bus.
"""

import argparse
import csv
import sys
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")                    # draw into a file, open no window
import matplotlib.pyplot as plt

from canlink import CanLinkError, dlc_to_len
from rig import Rig, RigError, save_csv

RESULTS = Path(__file__).parent / "results"

SECONDS = 15                             # per step: long enough to fill the ring buffer near the limit
REPEATS = 3
RATES = (500, 1000, 1500, 2000, 2500, 2750, 2800, 2825, 2850, 2875, 0)    # frames/s, 0 = maximum
MAX_RATE_64B = 2900                      # about what the bus can carry, only to calculate the count
MAX_RATE_8B = 9000


# ---------------------------------------------------------------------------
# Measure
# ---------------------------------------------------------------------------

def measure(rig, csv_file):
    steps = [(15, rate, SECONDS * (rate or MAX_RATE_64B)) for rate in RATES]
    steps.append((8, 0, SECONDS * MAX_RATE_8B))          # 8-byte frames: most lines per second
    for repeat in range(1, REPEATS + 1):                 # whole sweep again, not 3x the same step
        for dlc, rate, count in steps:
            results = rig.run("b", 0x123, dlc, count, rate)
            save_csv(csv_file, results)
            lost = "  ".join(f"CAN{r.ch} lost {r.lost:>5}" for r in results)
            print(f"{repeat}/{REPEATS}  {dlc_to_len(dlc):>2} B  {rate or 'max':>5}/s  {lost}", flush=True)
            for r in results:
                # Lost frames are expected here, but only if the board counted every one of them.
                expected = 2 if r.lost else 0            # "... lost" and "ring_drop ..."
                if r.lost != r.ring_drop or len(r.problems) != expected:
                    print(f"      LOOK AT THIS, CAN{r.ch}: {r.problems}", flush=True)


# ---------------------------------------------------------------------------
# Evaluate: CSV rows -> one point per run
# ---------------------------------------------------------------------------

def line_bytes(frame_type, dlc):
    """Length of one text line on USB: channel, type, ID, DLC, data, time, \\r\\n."""
    return 2 + (8 if frame_type.isupper() else 3) + 1 + 2 * dlc_to_len(dlc) + 8 + 2


def load_points(csv_file):
    """One dict per run: ordered rate, needed and arrived kB/s, lost % per channel."""
    runs = defaultdict(list)
    with open(csv_file, newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            runs[row["date"], row["dlc"]].append(row)    # the rows of one run share the date
    points = []
    for rows in runs.values():
        first = rows[0]
        dlc, sent, rate = int(first["dlc"]), int(first["sent"]), float(first["gen_rate"])
        line = line_bytes(first["frame_type"], dlc)
        received = sum(int(r["received"]) for r in rows)
        points.append({
            "dlc": dlc,
            "rate": int(first["rate"]),
            "real_rate": rate,
            "needed": len(rows) * rate * line / 1000,    # kB/s, if nothing got lost
            "arrived": received * line / (sent / rate) / 1000,
            "lost": {int(r["ch"]): 100 * int(r["lost"]) / sent for r in rows},
        })
    return points


def steps_of(points):
    """The runs of the same step together, slowest step first."""
    steps = defaultdict(list)
    for p in points:
        steps[p["dlc"], p["rate"]].append(p)
    return sorted(steps.values(), key=lambda step: mean(p["needed"] for p in step))


def limits_of(steps):
    """(highest load up to which NO run lost anything, what USB carries when it is overloaded).
    In kB/s, None if the sweep did not find it."""
    loss_free = None
    for step in steps:
        if any(sum(p["lost"].values()) > 0 for p in step):
            break
        loss_free = mean(p["needed"] for p in step)
    # Only the fastest step surely keeps USB busy all the time.
    top = steps[-1]
    overloaded = all(sum(p["lost"].values()) > 0 for p in top)
    return loss_free, mean(p["arrived"] for p in top) if overloaded else None


def print_table(points):
    print(f"\n{'frames':>7} {'frames/s':>9} {'needed kB/s':>12} {'arrived kB/s':>13} "
          f"{'CAN1 lost %':>12} {'CAN2 lost %':>12} {'runs':>5}")
    for step in steps_of(points):
        print(f"{dlc_to_len(step[0]['dlc']):>5} B {mean(p['real_rate'] for p in step):>9.0f} "
              f"{mean(p['needed'] for p in step):>12.1f} {mean(p['arrived'] for p in step):>13.1f} "
              f"{mean(p['lost'][1] for p in step):>12.3f} {mean(p['lost'][2] for p in step):>12.3f} "
              f"{len(step):>5}")


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

INK, GRAY, GRID = "#191919", "#666666", "#e4e4e4"
# name, colour, shape (readable in black and white too), size: CAN1's small dot on CAN2's big one,
# so both can be seen where both are 0 %
SERIES = {2: ("CAN2", "#f47230", "s", 8.5), 1: ("CAN1", "#257de0", "o", 5)}


def plot(points, png_file):
    points = [p for p in points if p["dlc"] == 15]
    steps = steps_of(points)
    loss_free, limit = limits_of(steps)

    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": GRAY, "ytick.color": GRAY})
    fig, (whole, zoom) = plt.subplots(1, 2, figsize=(6.7, 3.2), sharey=True, layout="constrained")
    for ax in (whole, zoom):
        ax.grid(color=GRID, linewidth=0.75)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color(GRID)
        ax.tick_params(length=0)
        if limit:
            ax.axvline(limit, color=GRAY, linewidth=1.1, dashes=(6, 4), zorder=1)
        for ch, (name, color, marker, size) in SERIES.items():
            ax.plot([mean(p["needed"] for p in s) for s in steps],
                    [mean(p["lost"][ch] for p in s) for s in steps],
                    color=color, linewidth=1.5, zorder=2)                        # line = average
            ax.plot([p["needed"] for p in points], [p["lost"][ch] for p in points], marker,
                    color=color, markersize=size, markeredgecolor="white", markeredgewidth=0.8,
                    zorder=3, label=name)                                        # dot = one run

    needed = [p["needed"] for p in points]
    whole.set_xlim(0, max(needed) * 1.03)
    whole.set_ylim(bottom=-0.04 * whole.get_ylim()[1])   # room for the dots at 0 %
    zoom.set_xlim(max(needed) - 50, max(needed) + 3)
    whole.set_title("Whole range", loc="left", fontsize=9, color=GRAY)
    zoom.set_title("Close-up of the limit", loc="left", fontsize=9, color=GRAY)
    whole.set_ylabel("Lost frames (%)")
    fig.supxlabel("USB data needed for both channels (kB/s)", fontsize=9)
    top = zoom.get_ylim()[1]
    if limit:
        zoom.annotate(f"USB limit\n{limit:.0f} kB/s", (limit, top), xytext=(-4, -2),
                      textcoords="offset points", ha="right", va="top", color=GRAY)
    if limit and loss_free:                              # below the limit single frames can get lost already
        zoom.axvline(loss_free, color=GRAY, linewidth=1.1, dashes=(6, 4), zorder=1)
        zoom.annotate(f"no losses up to\n{loss_free:.0f} kB/s", (loss_free, top), xytext=(4, -2),
                      textcoords="offset points", ha="left", va="top", color=GRAY)
    handles, names = whole.get_legend_handles_labels()
    whole.legend(handles[::-1], names[::-1], loc="upper left", frameon=False)
    fig.savefig(png_file, dpi=300)
    plt.close(fig)


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Test 4: find the USB load at which losses start.")
    parser.add_argument("--build", choices=("Release", "Debug"), default="Release",
                        help="build type flashed on the boards, only stored in the results")
    parser.add_argument("--plot", metavar="FILE.csv", type=Path, help="only draw the graph of this file")
    args = parser.parse_args()

    csv_file = args.plot or RESULTS / f"sweep_load_{datetime.now():%Y-%m-%d_%H%M}.csv"
    if not args.plot:
        try:
            with Rig.open(build=args.build) as rig:
                measure(rig, csv_file)
        except (CanLinkError, RigError) as e:
            print(f"error: {e}")
            return 1
    points = load_points(csv_file)
    print_table(points)
    plot(points, csv_file.with_suffix(".png"))
    print(f"\nsaved: {csv_file}\n       {csv_file.with_suffix('.png')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
