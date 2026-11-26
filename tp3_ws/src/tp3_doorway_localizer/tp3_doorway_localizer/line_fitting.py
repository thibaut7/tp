"""
Line fitting helper supplied for the doorway localization exercise.
"""

import math
import random


def ransac_line(points, threshold=0.05, iterations=150):
    """
    Find the dominant straight line in a list of 2-D points using RANSAC.

    RANSAC repeatedly chooses two random points, builds a candidate line,
    and counts how many measured points lie close to it. The best line is
    then refined using its inliers.

    Args:
        points: List of ``(x, y)`` pairs, in metres. All coordinates must
            be expressed in the SAME frame (``odom`` in this practical).
            The points do not need to be sorted for RANSAC.
        threshold: Maximum perpendicular distance, in metres, for a point
            to be considered an inlier (default: 0.05 m).
        iterations: Number of random line candidates to try (default: 150).

    Returns:
        ``((a, b, c), inliers)`` if a line is found:

        - ``a, b, c`` are the coefficients of ``a*x + b*y + c = 0``.
          ``(a, b)`` is a unit normal: ``a*a + b*b = 1``. Thus
          ``abs(a*x + b*y + c)`` is a distance in metres.
        - ``inliers`` is a list of INTEGER INDICES into the original
          ``points`` list (not a list of point coordinates). For example,
          ``points[inliers[0]]`` gives the first inlier point. Indices
          keep their input order, which need not be geometric wall order.

        ``None`` if fewer than 20 points are supplied or if RANSAC cannot
        find a line supported by at least 20 points.

    Example:
        >>> result = ransac_line(points)
        >>> if result is not None:
        ...     (a, b, c), inliers = result

    Note:
        RANSAC uses random sampling, so results may vary slightly between
        calls. This function does not modify ``points``.
    """
    if len(points) < 20:
        return None

    best = []
    for _ in range(iterations):
        i, j = random.sample(range(len(points)), 2)
        x1, y1 = points[i]
        x2, y2 = points[j]
        a, b = y1 - y2, x2 - x1
        norm = math.hypot(a, b)
        if norm < 0.05:
            continue
        a, b = a / norm, b / norm
        c = -a * x1 - b * y1
        inliers = [k for k, (x, y) in enumerate(points)
                   if abs(a * x + b * y + c) < threshold]
        if len(inliers) > len(best):
            best = inliers

    if len(best) < 20:
        return None

    # Refine the line using the inliers (2-D total least squares).
    cx = sum(points[i][0] for i in best) / len(best)
    cy = sum(points[i][1] for i in best) / len(best)
    xx = sum((points[i][0] - cx) ** 2 for i in best)
    yy = sum((points[i][1] - cy) ** 2 for i in best)
    xy = sum((points[i][0] - cx) * (points[i][1] - cy) for i in best)
    direction = 0.5 * math.atan2(2 * xy, xx - yy)
    a, b = -math.sin(direction), math.cos(direction)
    c = -a * cx - b * cy
    inliers = [i for i, (x, y) in enumerate(points)
               if abs(a * x + b * y + c) < threshold]
    return (a, b, c), inliers
