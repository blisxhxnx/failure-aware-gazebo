"""3-D task-space lattice graph for TCP routing (no ROS dependency; unit-testable).

Vertices are integer lattice indices (i, j, k) -> world point origin + res * (i, j, k).
Edges connect each vertex to its 26 neighbours (or 6 with connectivity=6); cost = Euclidean
length in metres, +inf if the edge is blocked.

A vertex is *free* if
  * it lies inside the planning bounds,
  * it is inside the reachable annulus of the arm (radial distance from the base axis in
    [r_min, r_max]) -- keeps routes inside the region where top-down IK exists (see README
    reachability map), and
  * it is outside every obstacle box inflated by `clearance` (arm link radius + held object + margin).
An edge is free if both endpoints are free and its midpoint is not inside an inflated obstacle
(the lattice step is small relative to obstacle size, so midpoint sampling is sufficient; the
final Cartesian path is collision-checked again by MoveIt).

Obstacle updates return the set of vertices whose free/blocked status changed, which is exactly
what an incremental planner (LPA*) needs to repair its search.
"""
import itertools
import math

import numpy as np

INF = float('inf')

OFFSETS_26 = [d for d in itertools.product((-1, 0, 1), repeat=3) if d != (0, 0, 0)]
OFFSETS_6 = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]


class Box:
    """Axis-aligned box (world frame), centre + full size."""
    __slots__ = ('center', 'size')

    def __init__(self, center, size):
        self.center = np.asarray(center, float)
        self.size = np.asarray(size, float)

    def contains(self, p, inflate=0.0):
        c, s = self.center, self.size
        return (abs(p[0] - c[0]) <= s[0] / 2.0 + inflate and abs(p[1] - c[1]) <= s[1] / 2.0 + inflate
                and abs(p[2] - c[2]) <= s[2] / 2.0 + inflate)

    def __repr__(self):
        return f'Box(c={self.center.round(3).tolist()}, s={self.size.round(3).tolist()})'


class LatticeGraph:
    def __init__(self, bounds_min, bounds_max, resolution=0.02, connectivity=26,
                 base_xy=(0.0, 0.0), r_min=0.0, r_max=INF, clearance=0.03):
        self.lo = np.asarray(bounds_min, float)
        self.hi = np.asarray(bounds_max, float)
        self.res = float(resolution)
        self.shape = tuple(int(math.floor((h - l) / self.res + 1e-9)) + 1 for l, h in zip(self.lo, self.hi))
        self.offsets = OFFSETS_26 if connectivity == 26 else OFFSETS_6
        self.base_xy = np.asarray(base_xy, float)
        self.r_min, self.r_max = float(r_min), float(r_max)
        self.clearance = float(clearance)
        self.obstacles = {}                     # id -> Box
        self._cost_cache = {}                   # (u, v) with u < v -> edge cost
        self._blocked = set()                   # vertices blocked by obstacles
        self._unreachable = set()
        for v in self.vertices():
            r = float(np.linalg.norm(self.point(v)[:2] - self.base_xy))
            if r < self.r_min or r > self.r_max:
                self._unreachable.add(v)

    # ------------------------------------------------------------ geometry
    def vertices(self):
        return itertools.product(*(range(n) for n in self.shape))

    def num_vertices(self):
        return int(np.prod(self.shape))

    def in_bounds(self, v):
        n = self.shape
        return 0 <= v[0] < n[0] and 0 <= v[1] < n[1] and 0 <= v[2] < n[2]

    def point(self, v):
        return self.lo + self.res * np.asarray(v, float)

    def nearest_index(self, p):
        idx = np.rint((np.asarray(p, float) - self.lo) / self.res).astype(int)
        idx = np.clip(idx, 0, np.asarray(self.shape) - 1)
        return tuple(int(c) for c in idx)

    def is_free(self, v):
        return self.in_bounds(v) and v not in self._blocked and v not in self._unreachable

    def snap(self, p, max_radius=3, max_dist=INF):
        """Nearest FREE vertex to world point p (searching shells up to max_radius cells).
        Returns None if that vertex is farther than max_dist [m] from p (e.g. p outside bounds or deep
        inside an obstacle): silently relocating a goal would be a wrong answer, not a plan."""
        c = self.nearest_index(p)
        if self.is_free(c):
            return c if float(np.linalg.norm(self.point(c) - np.asarray(p, float))) <= max_dist else None
        best, best_d = None, INF
        for r in range(1, max_radius + 1):
            for d in itertools.product(range(-r, r + 1), repeat=3):
                if max(abs(x) for x in d) != r:
                    continue
                v = (c[0] + d[0], c[1] + d[1], c[2] + d[2])
                if self.is_free(v):
                    dd = float(np.linalg.norm(self.point(v) - np.asarray(p, float)))
                    if dd < best_d:
                        best, best_d = v, dd
            if best is not None:
                return best if best_d <= max_dist else None
        return None

    # ------------------------------------------------------------ graph
    def neighbors(self, v):
        """All in-bounds lattice neighbours (blocked or not: the planner asks cost())."""
        for d in self.offsets:
            u = (v[0] + d[0], v[1] + d[1], v[2] + d[2])
            if self.in_bounds(u):
                yield u

    def cost(self, u, v):
        key = (u, v) if u < v else (v, u)
        c = self._cost_cache.get(key)
        if c is None:
            c = self._cost_uncached(u, v)
            self._cost_cache[key] = c
        return c

    def _cost_uncached(self, u, v):
        if not (self.is_free(u) and self.is_free(v)):
            return INF
        if self.obstacles:
            lo, r = self.lo, self.res
            mid = (lo[0] + r * 0.5 * (u[0] + v[0]), lo[1] + r * 0.5 * (u[1] + v[1]), lo[2] + r * 0.5 * (u[2] + v[2]))
            for b in self.obstacles.values():
                if b.contains(mid, self.clearance):
                    return INF
        return self.res * math.sqrt((u[0] - v[0]) ** 2 + (u[1] - v[1]) ** 2 + (u[2] - v[2]) ** 2)

    def _invalidate(self, vertices):
        """Drop cached costs of all edges incident to `vertices`. Sufficient because every
        vertex whose incident edge cost can change is in the set returned by set/remove_obstacle
        (an edge whose midpoint is inside an inflated box has both endpoints in the 1-cell shell)."""
        for v in vertices:
            for u in self.neighbors(v):
                self._cost_cache.pop((u, v) if u < v else (v, u), None)
        return vertices

    def heuristic(self, u, v):
        """Admissible + consistent: Euclidean distance (edge cost is Euclidean)."""
        return self.res * math.sqrt((u[0] - v[0]) ** 2 + (u[1] - v[1]) ** 2 + (u[2] - v[2]) ** 2)

    # ------------------------------------------------------------ obstacles
    def _box_vertices(self, box):
        lo = self.nearest_index(box.center - box.size / 2 - self.clearance - self.res)
        hi = self.nearest_index(box.center + box.size / 2 + self.clearance + self.res)
        out = set()
        for v in itertools.product(*(range(a, b + 1) for a, b in zip(lo, hi))):
            if box.contains(self.point(v), self.clearance):
                out.add(v)
        return out

    def _recompute_blocked_near(self, region):
        """Recompute blocked status for vertices in `region`; return those that changed."""
        changed = set()
        for v in region:
            now = any(b.contains(self.point(v), self.clearance) for b in self.obstacles.values())
            if now != (v in self._blocked):
                changed.add(v)
                if now:
                    self._blocked.add(v)
                else:
                    self._blocked.discard(v)
        return changed

    def set_obstacle(self, oid, center, size):
        """Add or move obstacle `oid`. Returns vertices whose status changed (incl. those only
        affected through edge midpoints -> the 1-cell shell around the inflated box)."""
        old = self.obstacles.get(oid)
        region = self._box_vertices(old) if old is not None else set()
        new = Box(center, size)
        if old is not None and np.allclose(old.center, new.center, atol=1e-4) and \
                np.allclose(old.size, new.size, atol=1e-4):
            return set()
        self.obstacles[oid] = new
        region |= self._box_vertices(new)
        changed = self._recompute_blocked_near(region)
        return self._invalidate(changed | self._shell(old) | self._shell(new))

    def remove_obstacle(self, oid):
        old = self.obstacles.pop(oid, None)
        if old is None:
            return set()
        changed = self._recompute_blocked_near(self._box_vertices(old))
        return self._invalidate(changed | self._shell(old))

    def _shell(self, box):
        """Vertices whose incident edge costs may change because of `box` (midpoint test)."""
        if box is None:
            return set()
        grown = Box(box.center, box.size + 2 * self.res)
        return {v for v in self._box_vertices(grown) if self.in_bounds(v)}

    def blocked_count(self):
        return len(self._blocked)

    def path_points(self, path):
        return [self.point(v) for v in path]

    @staticmethod
    def path_length(points):
        return float(sum(np.linalg.norm(np.asarray(b) - np.asarray(a)) for a, b in zip(points, points[1:])))
