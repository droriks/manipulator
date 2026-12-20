"""Plot the turning runs of 2026-12-20 for the report. Needs matplotlib, which isn't in venv/:

    /usr/bin/python3 plot_turns.py      # reads runs/*/track.csv, writes figures/*.png and *.pdf

turn_paths   path and heading change of one run per gait, from release to the slowdown at the end
turn_rates   steady turn rate of every usable run with the same tail bias, grouped by gait

Speeds are recomputed here from the commanded beat period, because track.py's own speeds depend on
its tail-beat estimate (wrong in run10, see its notes). "Steady" is the longest stretch at 80% or
more of the run's top speed (90th percentile of the one-beat speed); the turn rate is the slope of
a line fitted to the heading there. Both cuts also leave out fish that were stopped by hand.
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from session import SESSIONS

RUNS = SESSIONS / "2026-12-20" / "runs"
OUT = Path(__file__).resolve().parent / "figures"
INK, MUTED, GRID = "#191919", "#666666", "#e4e4e4"
GAITS = [("0.5 s beat,\neven", ["run04"]),
         ("0.7 s beat,\neven", ["run09"]),
         ("0.7 s beat,\nuneven (0.35)", ["run06", "run07"]),
         ("0.8 s beat,\nuneven (0.3)", ["run10", "run11"])]
PATHS = [("run04", "#257de0", "Even 0.5 s beat"), ("run11", "#f47230", "Uneven 0.8 s beat")]


def longest(ok):
    """(first, last + 1) of the longest run of True."""
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    return max(zip(edges[::2], edges[1::2]), key=lambda p: p[1] - p[0])


def load(run):
    meta = json.loads((RUNS / run / "meta.json").read_text())
    T = meta["gait"]["period_s"]
    with open(RUNS / run / "track.csv") as f:
        rows = [r for r in csv.DictReader(f) if r["method"] == "bands"]
    t, x, y, h = (np.array([float(r[k]) for r in rows])
                  for k in ("t_s", "x_mm", "y_mm", "heading_deg"))
    h = np.degrees(np.unwrap(np.radians(h)))
    v = np.zeros(len(t))
    smooth = np.array([h[abs(t - u) <= T / 2].mean() for u in t])    # one-beat mean: no wobble
    for j in range(len(t)):
        a = np.searchsorted(t, t[j] - T / 2)
        b = np.searchsorted(t, t[j] + T / 2, side="right") - 1
        if t[b] - t[a] > 0.8 * T:
            v[j] = np.hypot(x[b] - x[a], y[b] - y[a]) / (t[b] - t[a])
    # Runs started without m begin with the fish being placed by hand: skip that for the top speed
    placed = t > (0 if meta["video"]["started_by"] == "m" else 5)
    top = np.percentile(v[placed & (v > 0)], 90)
    a, b = longest(v >= 0.8 * top)
    rate = np.polyfit(t[a:b], h[a:b], 1)[0]
    speed = v[a:b].mean()
    return {"t": t, "x": x, "y": y, "h": h, "smooth": smooth, "steady": (a, b), "swim": longest(v >= 0.5 * top),
            "rate": rate, "speed": speed, "radius_m": speed / np.radians(rate) / 1000}


def style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color("#b5b5b5")
    ax.tick_params(colors=MUTED, length=0)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def save(fig, name):
    OUT.mkdir(exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(OUT / f"{name}.{ext}", dpi=200, facecolor="white")


def main():
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 10, "text.color": INK,
                         "axes.labelcolor": MUTED, "axes.titlesize": 11,
                         "axes.titlelocation": "left", "lines.solid_capstyle": "round"})
    d = {r: load(r) for _, runs in GAITS for r in runs}
    print("run    steady part (s)  turn rate (deg/s)  speed (mm/s)  radius (m)  heading change "
          "while swimming")
    for r, q in d.items():
        a, b = q["steady"]
        s, e = q["swim"]
        print(f"{r}  {q['t'][a]:5.1f}-{q['t'][b-1]:4.1f}       {q['rate']:5.1f}         "
              f"{q['speed']:6.0f}       {q['radius_m']:5.1f}       {q['smooth'][e-1]-q['smooth'][s]:5.0f} deg "
              f"in {q['t'][e-1]-q['t'][s]:.1f} s")

    fig, (p, q) = plt.subplots(1, 2, figsize=(9.6, 4.3), layout="constrained")
    for run, color, label in PATHS:
        r = d[run]
        s, e = r["swim"]
        h0 = np.radians(r["smooth"][s])
        dx, dy = (r["x"][s:e] - r["x"][s]) / 10, (r["y"][s:e] - r["y"][s]) / 10
        fwd, side = dx * np.cos(h0) + dy * np.sin(h0), -dx * np.sin(h0) + dy * np.cos(h0)
        p.plot(fwd, side, color=color, lw=2, label=label)
        p.plot(fwd[-1], side[-1], "o", color=color, ms=8, mec="white", mew=1.5)
        t, h = r["t"][s:e] - r["t"][s], r["smooth"][s:e] - r["smooth"][s]
        q.plot(t, r["h"][s:e] - r["smooth"][s], color=color, lw=1, alpha=0.35)
        q.plot(t, h, color=color, lw=2)
        q.plot(t[-1], h[-1], "o", color=color, ms=8, mec="white", mew=1.5)
        q.annotate(f"{h[-1]:.0f}°", (t[-1], h[-1]), (8, 0), textcoords="offset points",
                   va="center")
    p.plot(0, 0, "o", color=INK, ms=6)
    p.annotate("start", (0, 0), (0, 9), textcoords="offset points", ha="center", color=MUTED)
    p.set_aspect("equal", adjustable="datalim")
    p.invert_yaxis()      # as the camera sees it: the turn is clockwise
    p.set(title="Path of the body center, seen from above", xlabel="Along the starting heading (cm)",
          ylabel="Sideways (cm)")
    q.set(title="Change in heading (bold: averaged over one beat)", xlabel="Time since getting under way (s)", ylabel="Degrees")
    q.set_xlim(-0.3, 10.2)
    for ax in (p, q):
        style(ax)
    p.legend(loc="lower left", frameon=False)
    save(fig, "turn_paths")

    fig, ax = plt.subplots(figsize=(7, 3.8), layout="constrained")
    for i, (name, runs) in enumerate(GAITS):
        for run in runs:
            ax.plot(i, d[run]["rate"], "o", color="#257de0", ms=10, mec="white", mew=1.5)
            ax.annotate(f"{d[run]['rate']:.1f}", (i, d[run]["rate"]), (10, 0),
                        textcoords="offset points", va="center")
    ax.set_xticks(range(len(GAITS)), [g[0] for g in GAITS])
    ax.set(xlim=(-0.5, len(GAITS) - 0.5), ylim=(0, 7.5), ylabel="Turn rate (deg/s)",
           title="Steady turn rate by tail beat (one dot per run, same tail bias and stroke)")
    style(ax)
    ax.grid(False, axis="x")
    save(fig, "turn_rates")
    print(f"Wrote {OUT.name}/: turn_paths, turn_rates (.png, .pdf)")


if __name__ == "__main__":
    main()
