"""A* on a small graded costmap (pure Python, no ROS dependencies).

Cells are (column, row). The goal can be outside the grid. If the goal
cannot be reached, A* returns a path to the explored cell closest to it.
"""

import heapq
import math

from tp5_navigation.grid import free, traversal_weight


def heuristic(a, b):
    """Straight-line distance between two cells (in cell units)."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def get_neighbors(cell, grid, width, height):
    """Yield (neighbour, movement_cost) for up to eight traversable cells.

    Horizontal/vertical distances are 1; diagonals are sqrt(2). A step
    through a higher-cost cell is more expensive than through free space.
    Diagonal steps cannot cut through an obstacle corner.
    """
    col, row = cell
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = col + dx, row + dy
            if not free(grid, width, height, nx, ny):
                continue
            if dx != 0 and dy != 0:
                if not free(grid, width, height, col + dx, row):
                    continue
                if not free(grid, width, height, col, row + dy):
                    continue
            cost = grid[ny * width + nx]
            yield (nx, ny), math.hypot(dx, dy) * traversal_weight(cost)


def reconstruct_path(parent, current):
    """Rebuild a path using the predecessor dictionary.

    Args:
        parent: Dictionary {cell: previous_cell} filled by A*.
        current: Final cell of the path, as (column, row).

    Returns:
        List of (column, row) cells ordered from start to current.
    """
    path = [current]
    while current in parent:
        current = parent[current]
        path.append(current)
    path.reverse()
    return path


def astar(grid, width, height, start, goal):
    """Find a path from start toward goal using A*.

    Args:
        grid: Flat list: 0=free, 1-99=clearance penalty, 100=forbidden.
        width, height: Grid dimensions in cells.
        start: Robot cell (column, row), inside the map.
        goal: Requested cell; it may be outside the map or occupied.

    Returns:
        List of cells from start to goal if possible, otherwise from start
        to the explored cell closest to the goal. Returns [] if start is not
        free. A one-cell path means no progress is possible with this scan.
    """
    if not free(grid, width, height, *start):
        return []

    # A priority queue retrieves the node with the lowest f = g + h.
    open_set = [(heuristic(start, goal), start)]
    parent = {}
    g_score = {start: 0.0}
    closed_set = set()
    best = start

    while open_set:
        _, current = heapq.heappop(open_set)
        if current in closed_set:
            continue  # Entries can be repeated when we find better paths.
        closed_set.add(current)

        if heuristic(current, goal) < heuristic(best, goal):
            best = current

        if current == goal:
            return reconstruct_path(parent, current)

        for neighbor, step_cost in get_neighbors(current, grid, width, height):
            g = g_score[current] + step_cost
            if g < g_score.get(neighbor, float('inf')):
                g_score[neighbor] = g
                parent[neighbor] = current
                f = g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f, neighbor))

    return reconstruct_path(parent, best)


def line_is_free(grid, width, height, start, end):
    """True if a straight segment avoids forbidden cells (cost 100).

    Cells with costs below 100 are allowed: their extra cost influences A*
    and path simplification, but never causes replanning. At diagonal
    corners, both adjacent cells must be traversable.
    """
    x, y = start
    x1, y1 = end
    dx, dy = abs(x1 - x), abs(y1 - y)
    sx = 1 if x1 > x else -1
    sy = 1 if y1 > y else -1
    nx = ny = 0

    if not free(grid, width, height, x, y):
        return False

    while nx < dx or ny < dy:
        side = (1 + 2 * nx) * dy - (1 + 2 * ny) * dx
        if side == 0:
            # The segment crosses a cell corner: check both adjacent cells.
            if not free(grid, width, height, x + sx, y):
                return False
            if not free(grid, width, height, x, y + sy):
                return False
            x += sx
            y += sy
            nx += 1
            ny += 1
        elif side < 0:
            x += sx
            nx += 1
        else:
            y += sy
            ny += 1
        if not free(grid, width, height, x, y):
            return False
    return True


def line_cost(grid, width, height, start, end):
    """Estimate the weighted cost of a straight segment between two cells.

    Sample the segment every half cell. Each piece costs its length
    multiplied by the cost of the cell it passes through. A segment that
    crosses a forbidden cell has infinite cost.
    """
    if not line_is_free(grid, width, height, start, end):
        return float('inf')

    dx = end[0] - start[0]
    dy = end[1] - start[1]
    steps = 2 * max(abs(dx), abs(dy))
    if steps == 0:
        return 0.0

    length = math.hypot(dx, dy) / steps
    total = 0.0
    for k in range(steps):
        t = (k + 0.5) / steps
        col = math.floor(start[0] + t * dx + 0.5)
        row = math.floor(start[1] + t * dy + 0.5)
        total += length * traversal_weight(grid[row * width + col])
    return total


def simplify_path(path, grid, width, height):
    """Remove waypoints, without losing the clearance chosen by A*.

    A geometric shortcut may pass closer to an obstacle than the A* path.
    Accept a shortcut only if its *weighted* cost is no greater than the
    corresponding portion of the A* path. Forbidden cells are never crossed.
    """
    if len(path) < 3:
        return path

    simplified = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            # Compare the proposed shortcut with the original A* path.
            original_cost = 0.0
            for k in range(i + 1, j + 1):
                a, b = path[k - 1], path[k]
                distance = math.hypot(b[0] - a[0], b[1] - a[1])
                value = grid[b[1] * width + b[0]]
                original_cost += distance * traversal_weight(value)

            shortcut_cost = line_cost(grid, width, height, path[i], path[j])
            if shortcut_cost <= original_cost + 1e-6:
                break
            j -= 1

        simplified.append(path[j])
        i = j
    return simplified
