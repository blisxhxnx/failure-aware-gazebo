"""Lifelong Planning A* (Koenig, Likhachev & Furcy 2004) on a LatticeGraph.

The search is rooted at the GOAL (backward search: g(s) = cost from s to the goal), so that

  * a changed START (the robot was stopped mid-route, or deviated) keeps every g/rhs value valid --
    only the priority keys depend on the start through the heuristic h(start, s), so the open
    queue is re-keyed (O(|open|)) and the search continues from the existing tree;
  * obstacle changes only touch the vertices whose incident edge costs changed
    (LatticeGraph.set_obstacle() returns them) and their neighbours;
  * a changed GOAL invalidates the tree -> full reset (this is a new problem, not a repair).

The lattice is undirected (c(u,v) = c(v,u)), so predecessors == successors == neighbours.
Ties: keys are [min(g,rhs) + h(start,s), min(g,rhs)] compared lexicographically.
"""
import heapq
import itertools
import time

from failure_aware_planning.astar_planner import PlanResult
from failure_aware_planning.workspace_graph import INF


KEY_EPS = 1e-9
# Floating-point robustness (found by the A*-vs-LPA* benchmark): mathematically equal keys can differ by ~1e-17, so
# plain tuple ordering can put the start AHEAD of an equal-k1 vertex with a much smaller k2 and the textbook test
# "TopKey < key(start)" stops one expansion too early, leaving a too-low g(start). We therefore keep expanding while
# the top key's first component is within KEY_EPS of the start's (near-ties are always expanded) or while the start
# is inconsistent beyond KEY_EPS. This only adds expansions at exact ties; it never returns a wrong cost.


def _consistent(g, rhs, eps=KEY_EPS):
    return g == rhs or abs(g - rhs) <= eps


class LPAStarPlanner:
    name = 'lpastar'

    def __init__(self, graph):
        self.graph = graph
        self.goal = None
        self.start = None
        self._reset()

    # ------------------------------------------------------------ internals
    def _reset(self):
        self.g = {}
        self.rhs = {}
        self.open = []            # heap of (k1, k2, tie, s)
        self.open_key = {}        # s -> current key (lazy deletion)
        self._tie = itertools.count()
        self.searches = 0

    def _G(self, s):
        return self.g.get(s, INF)

    def _RHS(self, s):
        return self.rhs.get(s, INF)

    def _key(self, s):
        m = min(self._G(s), self._RHS(s))
        return (m + self.graph.heuristic(self.start, s), m)

    def _push(self, s):
        k = self._key(s)
        self.open_key[s] = k
        heapq.heappush(self.open, (k[0], k[1], next(self._tie), s))

    def _top_key(self):
        while self.open:
            k1, k2, _, s = self.open[0]
            if self.open_key.get(s) == (k1, k2):
                return (k1, k2)
            heapq.heappop(self.open)          # stale entry
        return (INF, INF)

    def _update_vertex(self, u):
        if u != self.goal:
            best = INF
            for v in self.graph.neighbors(u):
                gv = self._G(v)
                if gv == INF:
                    continue
                c = self.graph.cost(u, v)
                if c + gv < best:
                    best = c + gv
            self.rhs[u] = best
        if self._G(u) != self._RHS(u):
            self._push(u)
        else:
            self.open_key.pop(u, None)

    def _compute(self, max_expansions=10 ** 7):
        expanded = 0
        while True:
            top = self._top_key()
            ks = self._key(self.start)
            if top == (INF, INF) or expanded >= max_expansions:
                break
            if top[0] > ks[0] + KEY_EPS and _consistent(self._G(self.start), self._RHS(self.start)):
                break
            _, _, _, u = heapq.heappop(self.open)
            if self.open_key.get(u) != top:
                continue
            del self.open_key[u]
            expanded += 1
            if self._G(u) > self._RHS(u):
                gu = self.g[u] = self._RHS(u)
                # g(u) decreased: rhs(p) = min over succ, so only the u-term can improve -> O(1)
                # per predecessor instead of a full 26-neighbour recomputation.
                for p in self.graph.neighbors(u):
                    if p == self.goal:
                        continue
                    c = self.graph.cost(p, u)
                    if c + gu < self._RHS(p):
                        self.rhs[p] = c + gu
                        if self._G(p) != self.rhs[p]:
                            self._push(p)
                        else:
                            self.open_key.pop(p, None)
            else:
                self.g[u] = INF
                self._update_vertex(u)
                for p in self.graph.neighbors(u):
                    self._update_vertex(p)
        return expanded

    def _rekey(self):
        live = [(s, None) for s in self.open_key]
        self.open = []
        self.open_key = {}
        for s, _ in live:
            self._push(s)

    def _extract(self):
        if self._G(self.start) == INF:
            return [], INF
        path = [self.start]
        s = self.start
        seen = {s}
        limit = self.graph.num_vertices()
        while s != self.goal and len(path) <= limit:
            best, best_v = INF, None
            for v in self.graph.neighbors(s):
                c = self.graph.cost(s, v)
                if c == INF:
                    continue
                val = c + self._G(v)
                if val < best:
                    best, best_v = val, v
            if best_v is None or best_v in seen:
                return [], INF
            path.append(best_v)
            seen.add(best_v)
            s = best_v
        return path, self._G(self.start)

    # ------------------------------------------------------------ API
    def notify_changes(self, vertices):
        """Edge costs around `vertices` changed (from LatticeGraph.set/remove_obstacle).

        The set already contains BOTH endpoints of every edge whose cost changed, and rhs(u) only
        depends on u's incident edges, so updating exactly these vertices is sufficient."""
        if self.goal is None or not vertices:
            return 0
        for u in vertices:
            self._update_vertex(u)
        return len(vertices)

    def plan(self, start, goal, changed_vertices=()):
        g = self.graph
        t0 = time.perf_counter()
        if not (g.is_free(start) and g.is_free(goal)):
            return PlanResult(message='start or goal not free', duration_ms=(time.perf_counter() - t0) * 1e3)
        reused = self.goal == goal and self.searches > 0
        if not reused:
            self._reset()
            self.goal, self.start = goal, start
            self.rhs[goal] = 0.0
            self._push(goal)
            updated = 0
        else:
            if start != self.start:
                self.start = start
                self._rekey()
            updated = self.notify_changes(changed_vertices)
        expanded = self._compute()
        self.searches += 1
        path, cost = self._extract()
        msg = 'ok' if path else 'no path'
        return PlanResult(path, cost, expanded, (time.perf_counter() - t0) * 1e3, msg, reused, updated)
