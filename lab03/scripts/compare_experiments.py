#!/usr/bin/env python3
"""Summarize and compare the runs written by run_experiments.py.

Usage: python3 compare_experiments.py <experiments dir>
Writes summary.md and one comparison figure per experiment group into that folder.

The position deviation is split into
  cross-track: distance from the actual position to the planned straight line
  along-track: signed distance ahead (+) or behind (-) the planned position
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {key: [float(r[key]) for r in rows] for key in rows[0]}


def deviations(d):
    start = [d[f"plan_{a}"][0] for a in "xyz"]
    end = [d[f"plan_{a}"][-1] for a in "xyz"]
    length = math.dist(start, end)
    direction = [(e - s) / length for s, e in zip(start, end)]
    cross, along = [], []
    for i in range(len(d["t"])):
        act = [d[f"act_{a}"][i] for a in "xyz"]
        plan = [d[f"plan_{a}"][i] for a in "xyz"]
        if any(math.isnan(v) for v in act):
            cross.append(math.nan)
            along.append(math.nan)
            continue
        rel = [a - s for a, s in zip(act, start)]
        proj = sum(r * u for r, u in zip(rel, direction))
        foot = [s + proj * u for s, u in zip(start, direction)]
        cross.append(math.dist(act, foot))
        along.append(sum((a - p) * u for a, p, u in zip(act, plan, direction)))
    return cross, along, length


def joint_names(d):
    return [k[2:] for k in d if k.startswith("q_")]


def stats(name, d):
    cross, along, length = deviations(d)
    valid = [i for i, c in enumerate(cross) if not math.isnan(c)]
    moving = [i for i in valid if any(d[f"cmd_v{a}"][i] != 0.0 for a in "xyz")] or valid
    peak_dq = max(abs(d[f"dq_{j}"][i]) for j in joint_names(d) for i in valid
                  if not math.isnan(d[f"dq_{j}"][i]))
    return {
        "run": name,
        "length (m)": length,
        "duration (s)": d["t"][moving[-1]],
        "max |error| (mm)": 1000 * max(d["pos_error"][i] for i in valid),
        "mean |error| (mm)": 1000 * sum(d["pos_error"][i] for i in moving) / len(moving),
        "max cross-track (mm)": 1000 * max(cross[i] for i in valid),
        "max along-track (mm)": 1000 * max(abs(along[i]) for i in valid),
        "final |error| (mm)": 1000 * d["pos_error"][valid[-1]],
        "peak |dq| (rad/s)": peak_dq,
    }


def compare(group, runs, out):
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    for name, d in runs:
        cross, along, _ = deviations(d)
        label = name.split("_", 1)[1]
        axes[0].plot(d["t"], [1000 * c for c in cross], label=label)
        axes[1].plot(d["t"], [1000 * a for a in along], label=label)
        dq = [max(abs(d[f"dq_{j}"][i]) for j in joint_names(d)) for i in range(len(d["t"]))]
        axes[2].plot(d["t"], dq, label=label)
    axes[0].set(ylabel="cross-track (mm)", title=f"{group}: distance from the line")
    axes[1].set(ylabel="along-track (mm)", title="ahead (+) / behind (-) the planned position")
    axes[2].set(xlabel="time (s)", ylabel="max |dq| (rad/s)", title="Largest joint speed")
    for ax in axes:
        ax.legend(fontsize=8, ncol=4)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


folder = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
logs = sorted(folder.glob("*.csv"))
runs = [(p.stem, load(p)) for p in logs]

groups = {}
for name, d in runs:
    groups.setdefault(name.split("_", 1)[0], []).append((name, d))

table = [stats(name, d) for name, d in runs]
keys = list(table[0])
lines = ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
for row in table:
    lines.append("| " + " | ".join(
        row[k] if isinstance(row[k], str) else f"{row[k]:.2f}" for k in keys) + " |")
(folder / "summary.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines))

for group, members in groups.items():
    compare(group, members, folder / f"compare_{group}.png")
print(f"\nWrote summary.md and compare_*.png to {folder}")
