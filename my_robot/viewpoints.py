"""Find observation poses on a saved grid without issuing motion commands."""

from collections import deque
from dataclasses import dataclass
from math import ceil, hypot, isfinite

from my_robot.frontiers import FREE, frontier_cells, neighbors
from my_robot.map_report import Grid


@dataclass
class Plan:
    """Each frontier has one outcome. The path ends at the best single viewpoint."""

    reachable: set[int]
    visible: dict[int, set[int]]
    blocked: set[int]
    disconnected: set[int]
    path: list[int]
    # (shortest path length in steps, center index) for each improvement in coverage.
    tradeoffs: list[tuple[int, int]]
    budget_m: float | None


def clear_centers(grid: Grid, radius: float) -> set[int]:
    """Fit a closed disk strictly inside known free space, including at map edges."""
    w, h = grid.width, grid.height
    # OccupancyGrid.resolution is float32. Treat near-tangency as contact.
    r = radius / grid.resolution * (1 + 1e-7)
    if 2 * r >= min(w, h):
        return set()
    extent = ceil(r + 0.5)
    # Distance to the nearest point of a unit square, not to its center.
    offsets = [
        dy * w + dx
        for dy in range(-extent, extent + 1)
        for dx in range(-extent, extent + 1)
        if hypot(max(0, abs(dx) - 0.5), max(0, abs(dy) - 0.5)) <= r
    ]
    return {
        i for i, value in enumerate(grid.data) if value == FREE
        and min(i % w, w - 1 - i % w, i // w, h - 1 - i // w) + 0.5 > r
        and all(grid.data[i + offset] == FREE for offset in offsets)
    }


def line_of_sight(grid: Grid, source: int, target: int) -> bool:
    """Traverse center to center. At a corner, require both side cells to be free."""
    w = grid.width
    dx, dy = target % w - source % w, target // w - source // w
    sx, sy = (1 if dx > 0 else -1), (w if dy > 0 else -w)
    nx, ny = abs(dx), abs(dy)
    # Compare the next half-cell crossing times as integers.
    tx, ty = ny, nx
    i = source
    while i != target:
        if tx == ty:
            if grid.data[i + sx] != FREE or grid.data[i + sy] != FREE:
                return False
            i += sx + sy
            tx += 2 * ny
            ty += 2 * nx
        elif tx < ty:
            i += sx
            tx += 2 * ny
        else:
            i += sy
            ty += 2 * nx
        if i != target and grid.data[i] != FREE:
            return False
    return True


def plan_views(grid: Grid, start: tuple[int, int], radius: float, reach: float,
               budget_m: float | None = None) -> Plan:
    """Score reachable viewpoints by visible frontier count, then travel and index."""
    w, h = grid.width, grid.height
    cells = frontier_cells(grid.data, w, h)
    if budget_m is not None and (not isfinite(budget_m) or budget_m < 0):
        raise ValueError('Path budget must be finite and non-negative')
    x, y = start
    if type(x) is not int or type(y) is not int:
        raise ValueError('Expected two integer cell coordinates')
    if not (0 <= x < w and 0 <= y < h):
        raise ValueError('Start cell lies outside the map')
    if not (isfinite(radius) and radius >= 0 and isfinite(reach) and reach > 0
            and isfinite(grid.resolution) and grid.resolution > 0):
        raise ValueError('Expected finite radius >= 0, range > 0 and resolution > 0')
    usable = clear_centers(grid, radius)
    origin = y * w + x
    if origin not in usable:
        raise ValueError('Start cell lacks clearance for this radius')
    queue = deque([origin])
    parent = {origin: None}
    steps = {origin: 0}
    while queue:
        i = queue.popleft()
        for j in neighbors(i, w, h):
            if j in usable and j not in parent:
                parent[j] = i
                steps[j] = steps[i] + 1
                queue.append(j)

    visible = {}
    blocked, disconnected = set(), set()
    limit = min(hypot(w, h), reach / grid.resolution * (1 + 1e-7))
    span = ceil(limit)
    for cell in sorted(cells):
        cy, cx = divmod(cell, w)
        seen = accessible = False
        for yy in range(max(0, cy - span), min(h, cy + span + 1)):
            for xx in range(max(0, cx - span), min(w, cx + span + 1)):
                i = yy * w + xx
                if i not in usable or hypot(xx - cx, yy - cy) > limit:
                    continue
                if line_of_sight(grid, i, cell):
                    seen = True
                    if i in parent:
                        accessible = True
                        visible.setdefault(i, set()).add(cell)
        if not seen:
            blocked.add(cell)
        elif not accessible:
            disconnected.add(cell)

    # One BFS suffices for all path budgets. Keep only strict coverage improvements.
    tradeoffs = []
    best_count = 0
    for j in sorted(visible, key=lambda k: (steps[k], -len(visible[k]), k)):
        if len(visible[j]) > best_count:
            tradeoffs.append((steps[j], j))
            best_count = len(visible[j])

    path = []
    for distance, i in reversed(tradeoffs):
        # Match the float32 resolution tolerance used in the range and radius tests.
        if budget_m is not None and distance * grid.resolution > budget_m * (1 + 1e-7):
            continue
        while i is not None:
            path.append(i)
            i = parent[i]
        path.reverse()
        break
    return Plan(set(parent), visible, blocked, disconnected, path, tradeoffs, budget_m)
