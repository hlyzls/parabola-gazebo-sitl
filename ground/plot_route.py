#!/usr/bin/env python3
"""Plot the five-leg fixed-wing circuit used by the SITL demo."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch

# Local metres: x = north, y = east.  Runway is the east-west line y=0.
home = (0.0, 0.0)
upwind = (150.0, 0.0)
crosswind = (150.0, 120.0)
target = (60.0, 120.0)
downwind_end = (0.0, 120.0)
base = (0.0, 300.0)

fig, ax = plt.subplots(figsize=(12, 8), facecolor="#0b1018")
ax.set_facecolor("#0e1520")
legs = [
    ("1  UPWIND / TAKEOFF", home, upwind, "#4fc3f7"),
    ("2  CROSSWIND", upwind, crosswind, "#81c784"),
    ("3  DOWNWIND / TARGET", crosswind, downwind_end, "#ffb74d"),
    ("4  BASE", downwind_end, base, "#ba68c8"),
    ("5  FINAL / LANDING", base, home, "#ef5350"),
]
for label, p0, p1, color in legs:
    ax.annotate("", xy=p1, xytext=p0,
                arrowprops=dict(arrowstyle="-|>", lw=3, color=color,
                                shrinkA=0, shrinkB=0, mutation_scale=22))
    mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)
    ax.text(mid[0] + 4, mid[1] + 5, label, color=color, fontsize=11, weight="bold")

ax.plot([home[0], upwind[0]], [home[1], upwind[1]], color="#90a4ae", lw=8, alpha=0.35)
ax.text(75, -16, "RUNWAY", color="#b0bec5", fontsize=10, ha="center")
ax.scatter([target[0]], [target[1]], marker="*", s=420, color="#00e676",
           edgecolor="white", linewidth=1.2, zorder=5)
ax.annotate("ArUco ID 0\n(60, 120)", xy=target, xytext=(72, 150),
            color="#00e676", fontsize=11, weight="bold",
            arrowprops=dict(arrowstyle="->", color="#00e676", lw=1.5))
ax.scatter([home[0]], [home[1]], marker="o", s=90, color="#ffeb3b", edgecolor="black", zorder=5)
ax.text(4, 6, "HOME / LAND", color="#ffeb3b", fontsize=10, weight="bold")

ax.set_xlim(-40, 200)
ax.set_ylim(-40, 350)
ax.set_aspect("equal", adjustable="box")
ax.set_xlabel("North / runway axis (m)", color="#cfd8dc")
ax.set_ylabel("East / cross-track (m)", color="#cfd8dc")
ax.set_title("PARABOLA FIXED-WING FIVE-LEG CIRCUIT", color="#e3f2fd",
             fontsize=18, weight="bold", pad=16)
ax.tick_params(colors="#90a4ae")
for spine in ax.spines.values():
    spine.set_color("#37474f")
ax.grid(True, color="#263238", alpha=0.8)
ax.text(0.02, 0.02, "Takeoff east -> crosswind north -> downwind west over target -> base north -> final south, landing opposite the takeoff direction",
        transform=ax.transAxes, color="#90a4ae", fontsize=9)
fig.tight_layout()
fig.savefig("/mnt/d/parabola/gazebo_sitl_ros2/docs/demo/06_five_leg_route.png", dpi=150,
            facecolor=fig.get_facecolor())
print("SAVED 06_five_leg_route.png")
