#!/usr/bin/env python3
"""Independent offline A* reference, not the teacher's original planner.

Produces an OPEN grid-cell route for learning and comparison only.
Not an approved racing trajectory; does not publish ROS commands.
Run from the repository root with python3 -m path_planning.reference_astar.
"""
import argparse
import csv
import heapq
import math
from pathlib import Path

import numpy as np
from mapping.occupancy_grid import MapCheck


def world_to_cell(grid, x, y):
    return (grid.h - 1 - math.floor((y-grid.oy)/grid.res),
            math.floor((x-grid.ox)/grid.res))


def cell_to_world(grid, cell):
    r, c = cell
    return (grid.ox + (c+0.5)*grid.res,
            grid.oy + (grid.h-r-0.5)*grid.res)


def astar(free, start, goal):
    """Eight-connected grid A* with Euclidean heuristic and no corner cutting."""
    h, w = free.shape

    def valid(cell):
        r, c = cell
        return 0 <= r < h and 0 <= c < w and bool(free[r, c])

    if not valid(start) or not valid(goal):
        raise ValueError("Start or goal is outside the traversable grid")

    def heuristic(cell):
        return math.hypot(cell[0]-goal[0], cell[1]-goal[1])

    costs = {start: 0.0}
    parents = {}
    queue = [(heuristic(start), 0.0, start)]
    steps = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1)
             if dr or dc]
    while queue:
        _, g, cell = heapq.heappop(queue)
        if g > costs[cell]:
            continue
        if cell == goal:
            route = [cell]
            while route[-1] != start:
                route.append(parents[route[-1]])
            return route[::-1]
        r, c = cell
        for dr, dc in steps:
            nxt = (r+dr, c+dc)
            if not valid(nxt):
                continue
            if dr and dc and not (valid((r+dr, c)) and valid((r, c+dc))):
                continue
            candidate = g + math.hypot(dr, dc)
            if candidate < costs.get(nxt, math.inf):
                costs[nxt] = candidate
                parents[nxt] = cell
                heapq.heappush(queue, (candidate+heuristic(nxt), candidate, nxt))
    raise ValueError("No route between start and goal")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map", type=Path, required=True)
    p.add_argument("--start", nargs=2, type=float, required=True)
    p.add_argument("--goal", nargs=2, type=float, required=True)
    p.add_argument("--clearance", type=float, default=0.30)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    if not math.isfinite(args.clearance) or args.clearance < 0:
        p.error("Clearance must be finite and nonnegative")
    grid = MapCheck(args.map.expanduser())
    # Conservative cell-center screen; not a full vehicle-footprint check.
    margin = args.clearance + grid.res / math.sqrt(2)
    free = (grid.edt > 0) & (grid.edt >= margin)
    route = astar(free, world_to_cell(grid, *args.start),
                  world_to_cell(grid, *args.goal))
    xy = [cell_to_world(grid, cell) for cell in route]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["index", "x", "y"])
        writer.writerows((i, x, y) for i, (x, y) in enumerate(xy))
    length = sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))
    print(f"Open grid route: {len(xy)} points, {length:.3f} m")
    print("Reference only: validate smoothing, closure and footprint before driving.")


if __name__ == "__main__":
    main()
