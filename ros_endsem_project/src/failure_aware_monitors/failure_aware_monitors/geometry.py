"""Pure geometry for the monitors (no ROS): route corridor vs obstacle boxes, trajectory sampling."""
import math

import numpy as np


def box_distance(p, center, half):
    """Euclidean distance from point p to an axis-aligned box (0 inside)."""
    d = np.maximum(np.abs(np.asarray(p, float) - center) - half, 0.0)
    return float(np.linalg.norm(d))


def remaining_route(route, tcp):
    """Cut the polyline `route` (Nx3) at the point closest to the TCP; returns the part still ahead
    (starting with the projection of the TCP onto the route)."""
    route = np.asarray(route, float)
    if len(route) == 0:
        return route
    if len(route) == 1:
        return np.vstack([tcp, route])
    tcp = np.asarray(tcp, float)
    best, bi, bp = 1e9, 0, route[0]
    for i in range(len(route) - 1):
        a, b = route[i], route[i + 1]
        ab = b - a
        L2 = float(ab @ ab)
        t = 0.0 if L2 < 1e-12 else min(max(float((tcp - a) @ ab) / L2, 0.0), 1.0)
        p = a + t * ab
        d = float(np.linalg.norm(tcp - p))
        if d < best:
            best, bi, bp = d, i, p
    return np.vstack([bp, route[bi + 1:]])


def first_intersection(route, center, size, clearance, step=0.01):
    """Arc length along `route` at which it first enters the obstacle box inflated by `clearance`
    (None if it never does), and the minimum clearance over the whole route."""
    route = np.asarray(route, float)
    half = np.asarray(size, float) / 2.0
    c = np.asarray(center, float)
    s_acc, hit, min_d = 0.0, None, math.inf
    for a, b in zip(route, route[1:]):
        L = float(np.linalg.norm(b - a))
        n = max(int(math.ceil(L / step)), 1)
        for k in range(n + 1):
            p = a + (b - a) * (k / n)
            d = box_distance(p, c, half)
            min_d = min(min_d, d)
            if hit is None and d <= clearance:
                hit = s_acc + L * k / n
        s_acc += L
    if len(route) == 1:
        min_d = box_distance(route[0], c, half)
        hit = 0.0 if min_d <= clearance else None
    return hit, min_d


def interp_trajectory(times, positions, t):
    """Linear interpolation of a joint trajectory at time t (clamped)."""
    times = np.asarray(times, float)
    P = np.asarray(positions, float)
    if t <= times[0]:
        return P[0]
    if t >= times[-1]:
        return P[-1]
    i = int(np.searchsorted(times, t)) - 1
    f = (t - times[i]) / max(times[i + 1] - times[i], 1e-9)
    return P[i] + f * (P[i + 1] - P[i])
