#!/usr/bin/env python3
"""Plot the trapezoidal time scaling used by line_planner (report figure).

Usage: python3 plot_profile.py [output.png]
Shows position, speed and acceleration along the line for the 0.72 m move used in
the experiments (trapezoidal) and a 0.15 m move (too short to reach the cruise
speed, so the profile is triangular). Limits: 0.2 m/s and 0.1 m/s^2.
"""
import math
import sys

import matplotlib.pyplot as plt

V_MAX, A_MAX = 0.2, 0.1


def profile(length):
    """Same formulas as include/lab03/trapezoidal_profile.hpp, on s in [0, 1]."""
    a = A_MAX / length
    v = V_MAX / length
    if v * v / a > 1.0:
        v = math.sqrt(a)
        t_acc = v / a
        duration = 2.0 * t_acc
    else:
        t_acc = v / a
        duration = 1.0 / v + t_acc

    def at(t):
        if t >= duration:
            return 1.0, 0.0, 0.0
        if t < t_acc:
            return 0.5 * a * t * t, a * t, a
        if t <= duration - t_acc:
            return v * (t - 0.5 * t_acc), v, 0.0
        r = duration - t
        return 1.0 - 0.5 * a * r * r, a * r, -a

    return at, t_acc, duration


fig, axes = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True)
for length, style, label in ((0.72, "-", "L = 0.72 m (trapezoidal)"),
                             (0.15, "--", "L = 0.15 m (triangular)")):
    at, t_acc, duration = profile(length)
    t = [(duration + 0.5) * i / 1000 for i in range(1001)]
    values = [at(x) for x in t]
    for k, ax in enumerate(axes):
        y = [length * v[k] for v in values]
        ax.plot(t, y, style, color="tab:blue" if length > 0.5 else "tab:orange",
                label=label, drawstyle="steps-post" if k == 2 else "default")
    if length > 0.5:
        for ax in axes:
            for x in (t_acc, duration - t_acc, duration):
                ax.axvline(x, color="gray", lw=0.6, ls=":")
        axes[0].annotate(r"$t_a$", (t_acc, 0.0), xytext=(4, 4), textcoords="offset points")
        axes[0].annotate(r"$T - t_a$", (duration - t_acc, 0.0), xytext=(4, 4),
                         textcoords="offset points")
        axes[0].annotate(r"$T$", (duration, 0.0), xytext=(4, 4), textcoords="offset points")

axes[0].set(ylabel="distance along line (m)", title="Trapezoidal velocity profile "
            f"(v_max = {V_MAX} m/s, a_max = {A_MAX} m/s²)")
axes[1].set(ylabel="speed (m/s)")
axes[2].set(ylabel="acceleration (m/s²)", xlabel="time (s)")
for ax in axes:
    ax.grid(alpha=0.3)
axes[0].legend(fontsize=9, loc="center right")
fig.tight_layout()
out = sys.argv[1] if len(sys.argv) > 1 else "trapezoidal_profile.png"
fig.savefig(out, dpi=150)
print(f"Wrote {out}")
