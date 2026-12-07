"""Route post-processing between the lattice planner and MoveIt (no ROS graph side effects).

graph route (lattice vertices) --simplify--> sparse task-space waypoints --to_poses--> top-down TCP
poses that the supervisor feeds to MoveItClient.cartesian_path() (with OMPL as fallback).
"""
import math

import numpy as np


def segment_free(graph, a, b, step=None):
    """True if the straight segment a->b (world points) stays out of every inflated obstacle and
    inside the planning bounds. Sampled at a fraction of the lattice resolution."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    step = step or graph.res / 3.0
    n = max(int(math.ceil(np.linalg.norm(b - a) / step)), 1)
    for i in range(n + 1):
        p = a + (b - a) * (i / n)
        if np.any(p < graph.lo - 1e-9) or np.any(p > graph.hi + 1e-9):
            return False
        r = float(np.linalg.norm(p[:2] - graph.base_xy))
        if r < graph.r_min - 1e-9 or r > graph.r_max + 1e-9:      # keep inside the IK-reachable annulus
            return False
        for box in graph.obstacles.values():
            if box.contains(p, graph.clearance):
                return False
    return True


def simplify(graph, points):
    """Greedy line-of-sight shortcutting: keep a waypoint only where the straight segment from the
    last kept waypoint would hit an inflated obstacle. Removes the lattice 'staircase'."""
    pts = [np.asarray(p, float) for p in points]
    if len(pts) <= 2:
        return pts
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not segment_free(graph, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def attach_endpoints(graph, start, goal, route_points):
    """Join the exact start/goal (generally off-lattice) to the lattice route when that is collision
    free; otherwise the snapped vertices are used as they are."""
    pts = list(route_points)
    if not pts:
        return pts
    if np.linalg.norm(np.asarray(start) - pts[0]) > 1e-6 and segment_free(graph, start, pts[0]):
        pts.insert(0, np.asarray(start, float))
    if np.linalg.norm(np.asarray(goal) - pts[-1]) > 1e-6 and segment_free(graph, pts[-1], goal):
        pts.append(np.asarray(goal, float))
    return pts


def densify(points, max_seg=0.03):
    """Insert points so no segment is longer than max_seg (keeps Cartesian interpolation close to
    the checked route)."""
    out = [np.asarray(points[0], float)]
    for a, b in zip(points, points[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(int(math.ceil(np.linalg.norm(b - a) / max_seg)), 1)
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k / n))
    return out
