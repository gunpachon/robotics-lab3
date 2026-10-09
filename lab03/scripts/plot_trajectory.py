#!/usr/bin/env python3
"""Plot a line_planner log: Cartesian and joint-space trajectories.

Usage: python3 plot_trajectory.py <log.csv> [<log.csv> ...]
Writes <log>_cartesian.png and <log>_joints.png next to each CSV and prints
summary numbers for the report.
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


def valid(values):
    return [v for v in values if not math.isnan(v)]


def plot_cartesian(d, out):
    t = d["t"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5))

    ax = axes[0, 0]
    for axis, color in zip("xyz", ["tab:red", "tab:green", "tab:blue"]):
        ax.plot(t, d[f"plan_{axis}"], "--", color=color, label=f"{axis} planned")
        ax.plot(t, d[f"act_{axis}"], color=color, alpha=0.7, label=f"{axis} actual")
    ax.set(xlabel="time (s)", ylabel="position (m)", title="End-effector position")
    ax.legend(fontsize=8, ncol=3)

    # Path in the plane where the position changes the most
    ax = axes[0, 1]
    spans = {a: max(d[f"plan_{a}"]) - min(d[f"plan_{a}"]) for a in "xyz"}
    a1, a2 = sorted(spans, key=spans.get, reverse=True)[:2]
    a1, a2 = sorted([a1, a2])
    ax.plot(d[f"plan_{a1}"], d[f"plan_{a2}"], "k--", label="planned")
    ax.plot(d[f"act_{a1}"], d[f"act_{a2}"], color="tab:orange", label="actual")
    ax.set(xlabel=f"{a1} (m)", ylabel=f"{a2} (m)", title=f"Path in the {a1}–{a2} plane")
    ax.axis("equal")
    ax.legend(fontsize=8)

    ax = axes[1, 0]
    speed = [math.sqrt(d["cmd_vx"][i] ** 2 + d["cmd_vy"][i] ** 2 + d["cmd_vz"][i] ** 2)
             for i in range(len(t))]
    planned = [0.0] + [
        math.dist([d[f"plan_{a}"][i] for a in "xyz"], [d[f"plan_{a}"][i - 1] for a in "xyz"])
        / (t[i] - t[i - 1]) for i in range(1, len(t))]
    ax.plot(t, planned, "k--", label="trapezoidal profile")
    ax.plot(t, speed, drawstyle="steps-post", label="commanded |v|")
    ax.set(xlabel="time (s)", ylabel="linear speed (m/s)", title="Velocity profile")
    ax.legend(fontsize=8)

    ax = axes[1, 1]
    ax.plot(t, [e * 1000 for e in d["pos_error"]], color="tab:purple", label="position (mm)")
    ax.set(xlabel="time (s)", ylabel="position deviation (mm)", title="Deviation from plan")
    ax2 = ax.twinx()
    ax2.plot(t, [math.degrees(e) for e in d["rot_error"]], color="tab:gray", alpha=0.7,
             label="orientation (deg)")
    ax2.set_ylabel("orientation deviation (deg)")
    lines = ax.get_legend_handles_labels()
    lines2 = ax2.get_legend_handles_labels()
    ax.legend(lines[0] + lines2[0], lines[1] + lines2[1], fontsize=8)

    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_joints(d, out):
    t = d["t"]
    joints = [k[2:] for k in d if k.startswith("q_")]
    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    for j in joints:
        axes[0].plot(t, d[f"q_{j}"], label=j)
        if valid(d[f"dq_{j}"]):
            axes[1].plot(t, d[f"dq_{j}"], label=j)
    axes[0].set(ylabel="position (rad)", title="Joint positions")
    axes[1].set(xlabel="time (s)", ylabel="velocity (rad/s)", title="Joint velocities")
    for ax in axes:
        ax.legend(fontsize=8, ncol=min(len(joints), 4))
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def summarize(d):
    pos = valid(d["pos_error"])
    rot = valid(d["rot_error"])
    if not pos:
        print("  no actual pose was logged (tf lookup failed during the run)")
        return
    print(f"  max position deviation:    {max(pos) * 1000:.2f} mm")
    print(f"  mean position deviation:   {sum(pos) / len(pos) * 1000:.2f} mm")
    print(f"  final position deviation:  {pos[-1] * 1000:.2f} mm")
    print(f"  max orientation deviation: {math.degrees(max(rot)):.2f} deg")
    print(f"  final orientation dev.:    {math.degrees(rot[-1]):.2f} deg")


for arg in sys.argv[1:]:
    path = Path(arg)
    data = load(path)
    plot_cartesian(data, path.with_name(path.stem + "_cartesian.png"))
    plot_joints(data, path.with_name(path.stem + "_joints.png"))
    print(f"{path.name}: {len(data['t'])} samples over {data['t'][-1]:.2f} s")
    summarize(data)
