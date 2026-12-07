"""A* on a LatticeGraph (fresh search every call) -- baseline for the LPA* comparison."""
import heapq
import itertools
import time

from failure_aware_planning.workspace_graph import INF


class PlanResult:
    __slots__ = ('path', 'cost', 'expanded', 'duration_ms', 'success', 'message', 'reused',
                 'vertices_updated')

    def __init__(self, path=None, cost=INF, expanded=0, duration_ms=0.0, message='', reused=False,
                 vertices_updated=0):
        self.path = path or []
        self.cost = cost
        self.expanded = expanded
        self.duration_ms = duration_ms
        self.success = bool(path) and cost < INF
        self.message = message
        self.reused = reused
        self.vertices_updated = vertices_updated

    def __repr__(self):
        return (f'PlanResult(success={self.success}, cost={self.cost:.4f}, len={len(self.path)}, '
                f'expanded={self.expanded}, {self.duration_ms:.1f} ms, reused={self.reused})')


class AStarPlanner:
    name = 'astar'

    def __init__(self, graph):
        self.graph = graph

    def plan(self, start, goal):
        g = self.graph
        t0 = time.perf_counter()
        if not (g.is_free(start) and g.is_free(goal)):
            return PlanResult(message='start or goal not free', duration_ms=(time.perf_counter() - t0) * 1e3)
        tie = itertools.count()
        gs = {start: 0.0}
        parent = {start: None}
        open_ = [(g.heuristic(start, goal), next(tie), start)]
        closed = set()
        expanded = 0
        while open_:
            _, _, u = heapq.heappop(open_)
            if u in closed:
                continue
            if u == goal:
                path = [u]
                while parent[path[-1]] is not None:
                    path.append(parent[path[-1]])
                path.reverse()
                return PlanResult(path, gs[goal], expanded, (time.perf_counter() - t0) * 1e3, 'ok')
            closed.add(u)
            expanded += 1
            for v in g.neighbors(u):
                if v in closed:
                    continue
                c = g.cost(u, v)
                if c == INF:
                    continue
                nv = gs[u] + c
                if nv < gs.get(v, INF):
                    gs[v] = nv
                    parent[v] = u
                    heapq.heappush(open_, (nv + g.heuristic(v, goal), next(tie), v))
        return PlanResult(expanded=expanded, duration_ms=(time.perf_counter() - t0) * 1e3, message='no path')
