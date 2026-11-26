"""Small grid helpers shared by the mapper and planner.

Cells are (column, row) pairs. Grid data is a flat list stored row by row:
    grid[row * width + col]

Cell values:
    0    = free space
    1-99 = near an obstacle (traversable, with a higher travel cost)
    100  = forbidden (obstacle plus the robot's safety radius)
"""

import math

import numpy as np


def world_to_cell(x, y, origin_x, origin_y, resolution):
    """Convert a point in odom (metres) to a grid cell (column, row).

    The result can be outside the map. A* needs this for distant goals.
    """
    return (math.floor((x - origin_x) / resolution),
            math.floor((y - origin_y) / resolution))


def cell_to_world(cell, origin_x, origin_y, resolution):
    """Return the centre of a cell as (x, y) in odom, in metres."""
    col, row = cell
    return (origin_x + (col + 0.5) * resolution,
            origin_y + (row + 0.5) * resolution)


def free(grid, width, height, col, row):
    """True if the cell is inside the grid and is not forbidden (100)."""
    return (0 <= col < width and 0 <= row < height
            and grid[row * width + col] < 100)


def traversal_weight(cost):
    """Multiplier applied to the distance of a step in a traversable cell.

    In empty space the multiplier is 1. Higher costs penalize paths that
    pass close to obstacles, so A* prefers a slightly longer, clearer path.
    Do not call this for forbidden cells (100).
    """
    return 1.0 + cost / 10.0


def inflate(grid, width, height, resolution, radius, value=100):
    """Expand occupied cells (100) by a given radius, in metres.

    Args:
        grid: Original obstacle grid, with 0 for free and 100 for a hit.
        width, height: Grid dimensions in cells.
        resolution: Cell size in metres.
        radius: Distance around each obstacle to expand into, in metres.
        value: Value to write in the expanded region (100 by default).

    Returns:
        A new flat grid. The input is not modified. Only original obstacle
        cells (100) are used as centres of the expansion.

    Here we inflate the original obstacle hits into a forbidden safety zone.
    """
    result = grid.copy()
    r = math.ceil(radius / resolution)
    radius_cells = radius / resolution

    for row in range(height):
        for col in range(width):
            if grid[row * width + col] != 100:
                continue
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if dx * dx + dy * dy > radius_cells * radius_cells:
                        continue
                    nx, ny = col + dx, row + dy
                    if 0 <= nx < width and 0 <= ny < height:
                        index = ny * width + nx
                        result[index] = max(result[index], value)
    return result


def gaussian_blur(grid, width, height, sigma):
    """Blur a grid using NumPy (fast operations instead of Python pixel loops).

    Args:
        grid: Flat list of values, stored row by row.
        width, height: Grid size in cells.
        sigma: Gaussian standard deviation in CELLS, not metres.

    Returns:
        A flat list of blurred values (floats), in the original cell order.

    A Gaussian blur can be computed in two passes: horizontally, then
    vertically. Each pass uses NumPy arrays, so Python never loops over
    individual cells. Values beyond the map boundary are treated as zero.
    The input grid is not modified.
    """
    image = np.asarray(grid, dtype=np.float32).reshape(height, width)
    if sigma <= 0:
        return image.ravel().tolist()

    radius = math.ceil(3 * sigma)
    offsets = np.arange(-radius, radius + 1)
    weights = np.exp(-0.5 * (offsets / sigma) ** 2)
    weights /= weights.sum()

    # Horizontal pass: add shifted columns from a zero-padded image.
    padded = np.pad(image, ((0, 0), (radius, radius)))
    temp = np.zeros_like(image)
    for i, weight in enumerate(weights):
        temp += weight * padded[:, i:i + width]

    # Vertical pass: apply the same weights to shifted rows.
    padded = np.pad(temp, ((radius, radius), (0, 0)))
    result = np.zeros_like(image)
    for i, weight in enumerate(weights):
        result += weight * padded[i:i + height, :]

    return result.ravel().tolist()
