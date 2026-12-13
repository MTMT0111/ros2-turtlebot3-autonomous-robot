"""Four-connected frontier analysis on row-major ROS occupancy grids."""

from collections.abc import Iterable, Iterator, Sequence

UNKNOWN, FREE, OCCUPIED = -1, 0, 100


def neighbors(index: int, width: int, height: int) -> Iterator[int]:
    """Yield in-bounds cells sharing an edge, without wrapping across rows."""
    y, x = divmod(index, width)
    if x > 0:
        yield index - 1
    if x + 1 < width:
        yield index + 1
    if y > 0:
        yield index - width
    if y + 1 < height:
        yield index + width


def frontier_cells(data: Sequence[int], width: int, height: int) -> set[int]:
    """Find unknown cells touching at least one free cell, including map edges."""
    if width < 1 or height < 1 or len(data) != width * height:
        raise ValueError('Occupancy data must match a nonempty rectangular grid')
    return {
        i for i, cell in enumerate(data)
        if cell == UNKNOWN and any(data[j] == FREE for j in neighbors(i, width, height))
    }


def component_sizes(cells: Iterable[int], width: int, height: int) -> Iterator[int]:
    """Flood-fill adjacent frontier cells and yield the size of each group."""
    remaining = set(cells)
    while remaining:
        stack = [remaining.pop()]
        size = 0
        while stack:
            size += 1
            for j in neighbors(stack.pop(), width, height):
                if j in remaining:
                    remaining.remove(j)
                    stack.append(j)
        yield size
