# Path planning — source code walkthrough

**File:** [reference_astar.py](reference_astar.py). This independently written A* reference demonstrates the algorithm; it is not the teacher's original planner or the exact code used for the reported laps. It reads a map and start/goal coordinates and exports an open grid route (index,x,y). No ROS commands are sent.

### 1. Coordinate conversion

[Source: lines 18–26](reference_astar.py#L18-L26)

```python
def world_to_cell(grid, x, y):
    return (grid.h - 1 - math.floor((y-grid.oy)/grid.res),
            math.floor((x-grid.ox)/grid.res))


def cell_to_world(grid, cell):
    r, c = cell
    return (grid.ox + (c+0.5)*grid.res,
            grid.oy + (grid.h-r-0.5)*grid.res)
```

world_to_cell converts metres into row/column indices; cell_to_world returns each cell's centre in metres. The exported start and goal are snapped to cell centres, not exact vehicle poses.

### 2. Initialize the A* search

[Source: lines 29–47](reference_astar.py#L29-L47)

```python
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
```

valid rejects out-of-bounds and blocked cells. heuristic returns the Euclidean distance to the goal in cell units. costs stores best known accumulated cost g; parents stores the predecessor. queue is a min-heap of (g+h,g,cell). steps enumerates the eight neighboring offsets.

### 3. Expand neighbors and reconstruct the path

[Source: lines 48–69](reference_astar.py#L48-L69)

```python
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
```

The smallest f-score is popped first. Stale entries are skipped. At the goal, parent pointers recover the route in reverse order. Each diagonal step also requires the two adjacent axial cells to be traversable, preventing corner cutting. The candidate cost adds 1 or sqrt(2); a better cost updates the parent and pushes a new queue entry. Exhausting the queue raises a no-route error.

### 4. Apply clearance and export CSV

[Source: lines 80–96](reference_astar.py#L80-L96)

```python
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
```

MapCheck supplies the distance grid. A clearance radius plus half a cell diagonal screens cell centres; this is not full vehicle-footprint validation. The search operates on the resulting mask. The output file is created exclusively (mode x) to avoid overwriting an existing path. The script prints polyline length and warns that smoothing and closure are still required.

## Verification

[test_reference_astar.py](test_reference_astar.py) contains synthetic tests for diagonal routing, a wall with a gap, blocked corners and blocked endpoints. Run from the repository root with `python3 -m unittest path_planning.test_reference_astar`. These tests have not been executed as part of this documentation update. The exact authorized teacher planner and its input/output files remain necessary for experimental provenance.
