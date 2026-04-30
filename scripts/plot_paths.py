#!/usr/bin/env python3
"""Read C++-generated PPM and add legend, save as PNG."""

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np
from pathlib import Path

BASE = Path(__file__).parent.parent

RESOLUTION = 0.05
ORIGIN_X = 0.0
ORIGIN_Y = -5.0

# Read C++ PPM
with open(BASE / "maps" / "combined.ppm", 'rb') as f:
    assert f.readline().strip() == b'P6'
    line = f.readline()
    while line.startswith(b'#'): line = f.readline()
    w, h = map(int, line.split())
    f.readline()  # maxval
    img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w, 3)

fig, ax = plt.subplots(figsize=(18, 7))
ax.imshow(img, extent=[ORIGIN_X, ORIGIN_X + w * RESOLUTION,
                        ORIGIN_Y, ORIGIN_Y + h * RESOLUTION])

# Legend
legend_items = [
    mpatches.Patch(color='#ffffff', label='FREE (0)'),
    mpatches.Patch(color='#d3d3d3', label='Inflated (1-252)'),
    mpatches.Patch(color='#505050', label='Inscribed (253)'),
    mpatches.Patch(color='#000000', label='Lethal (254)'),
    mpatches.Patch(color='#e74c3c', label='SmacPlanner2D'),
    mpatches.Patch(color='#3498db', label='SmacPlannerLattice'),
    mpatches.Patch(color='#2ecc71', label='SmacPlannerHybrid'),
]
start_xy = (2.5, -3.5)
goal_xy = (37.0, 2.5)
ax.scatter(*start_xy, c='yellow', s=80, marker='o', edgecolors='black',
           linewidth=1.2, zorder=5, label='Start (2.5, -3.5)')
ax.scatter(*goal_xy, c='orange', s=100, marker='*', edgecolors='black',
           linewidth=1.2, zorder=5, label='Goal (37.0, 2.5)')

# Add start/goal to legend
from matplotlib.lines import Line2D
legend_items.append(Line2D([0], [0], marker='o', color='w', markerfacecolor='yellow',
                            markeredgecolor='black', markersize=8, label='Start (2.5, -3.5)'))
legend_items.append(Line2D([0], [0], marker='*', color='w', markerfacecolor='orange',
                            markeredgecolor='black', markersize=10, label='Goal (37.0, 2.5)'))

ax.legend(handles=legend_items, loc='upper left', fontsize=8,
          title='Costmap + Paths', title_fontsize=9)

ax.set_xlabel('X [m]')
ax.set_ylabel('Y [m]')
ax.set_title('SMAC Planners — Path Comparison with Inflation (C++ costmap)')
ax.set_xlim(ORIGIN_X, ORIGIN_X + w * RESOLUTION)
ax.set_ylim(ORIGIN_Y, ORIGIN_Y + h * RESOLUTION)
ax.set_aspect('equal')

out = BASE / "paths_comparison.png"
fig.savefig(out, dpi=150, bbox_inches='tight')
plt.close(fig)
print(f"Saved: {out}")
