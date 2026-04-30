#!/usr/bin/env python3
"""Generate a corridor PGM map for SMAC planner testing.

Map covers x[-2, 40], y[-8, 8] at 0.05 m/cell -> 840 x 320 pixels.
Start: (2.5, -3.5), Goal: (37, 2.5)

Design: a corridor with walls on sides and a few internal obstacles
to make the planning non-trivial but still solvable.
"""

import numpy as np
import os

RESOLUTION = 0.05  # m/cell
ORIGIN_X = -2.0
ORIGIN_Y = -8.0
MAP_WIDTH = 840   # 42m at 0.05 res
MAP_HEIGHT = 320  # 16m at 0.05 res

def world_to_map(wx, wy):
    mx = int((wx - ORIGIN_X) / RESOLUTION)
    my = int((wy - ORIGIN_Y) / RESOLUTION)
    return mx, my

def draw_rect(pgm, x1, y1, x2, y2, value):
    mx1, my1 = world_to_map(x1, y1)
    mx2, my2 = world_to_map(x2, y2)
    mx1 = max(0, min(MAP_WIDTH - 1, mx1))
    mx2 = max(0, min(MAP_WIDTH - 1, mx2))
    my1 = max(0, min(MAP_HEIGHT - 1, my1))
    my2 = max(0, min(MAP_HEIGHT - 1, my2))
    if mx1 > mx2: mx1, mx2 = mx2, mx1
    if my1 > my2: my1, my2 = my2, my1
    pgm[my1:my2+1, mx1:mx2+1] = value

FREE = 0
OCCUPIED = 254


pgm = np.full((MAP_HEIGHT, MAP_WIDTH), FREE, dtype=np.uint8)

# Outer walls
draw_rect(pgm, -2, -8, 40, -7.5, OCCUPIED)      # bottom wall
draw_rect(pgm, -2, 7.5, 40, 8, OCCUPIED)         # top wall
draw_rect(pgm, -2, -8, -1.5, 8, OCCUPIED)        # left wall
draw_rect(pgm, 39.5, -8, 40, 8, OCCUPIED)        # right wall

# Internal walls creating a corridor:
# - A central pillar that the path needs to go around
draw_rect(pgm, 15, 0.5, 15.3, 5.5, OCCUPIED)     # vertical wall in middle

# - Horizontal wall creating a choke point
draw_rect(pgm, 8, -1.5, 22, -1.2, OCCUPIED)       # lower horizontal wall
draw_rect(pgm, 18, 2.5, 32, 2.8, OCCUPIED)        # upper horizontal wall

# - Small block
draw_rect(pgm, 28, -3.5, 28.3, 0.5, OCCUPIED)

print(f"Map generated: {MAP_WIDTH}x{MAP_HEIGHT} pixels, resolution={RESOLUTION} m/cell")
print(f"Origin: ({ORIGIN_X}, {ORIGIN_Y})")
print(f"Start world: (2.5, -3.5) -> map cell: {world_to_map(2.5, -3.5)}")
print(f"Goal world:  (37, 2.5) -> map cell: {world_to_map(37, 2.5)}")
print(f"Free cells: {np.sum(pgm == FREE)}, Occupied: {np.sum(pgm == OCCUPIED)}")

# Quick connectivity check: flood fill from start
visited = np.zeros((MAP_HEIGHT, MAP_WIDTH), dtype=bool)
sx, sy = world_to_map(2.5, -3.5)
gx, gy = world_to_map(37, 2.5)
stack = [(sx, sy)]
count = 0
while stack:
    x, y = stack.pop()
    if x < 0 or x >= MAP_WIDTH or y < 0 or y >= MAP_HEIGHT:
        continue
    if visited[y, x] or pgm[y, x] == OCCUPIED:
        continue
    visited[y, x] = True
    count += 1
    stack.extend([(x+1,y), (x-1,y), (x,y+1), (x,y-1)])
print(f"Reachable from start: {count} cells")
print(f"Goal reachable: {visited[gy, gx]}")

os.makedirs(os.path.join(os.path.dirname(os.path.dirname(__file__)), 'maps'), exist_ok=True)
output_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'maps', 'corridor_map.pgm')

with open(output_path, 'wb') as f:
    f.write(f'P5\n{MAP_WIDTH} {MAP_HEIGHT}\n255\n'.encode())
    f.write(pgm.tobytes())

print(f"Saved to: {output_path}")
