"""Unit tests: lattice graph, A*, LPA* (incremental repair must equal a fresh A* search)."""
import heapq
import math
import random

import numpy as np
import pytest

from failure_aware_planning.astar_planner import AStarPlanner
from failure_aware_planning.lpa_star_planner import LPAStarPlanner
from failure_aware_planning.workspace_graph import INF, LatticeGraph


def make_graph(res=0.02, clearance=0.02, **kw):
    # roughly the robot workspace above the bench (table top 0.75)
    return LatticeGraph((0.04, -0.24, 0.78), (0.30, 0.24, 0.94), res, clearance=clearance, **kw)


def dijkstra(g, s, t):
    dist = {s: 0.0}
    pq = [(0.0, s)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == t:
            return d
        if d > dist.get(u, INF):
            continue
        for v in g.neighbors(u):
            c = g.cost(u, v)
            if c < INF and d + c < dist.get(v, INF):
                dist[v] = d + c
                heapq.heappush(pq, (d + c, v))
    return INF


def valid_path(g, path, s, t):
    assert path[0] == s and path[-1] == t
    total = 0.0
    for a, b in zip(path, path[1:]):
        c = g.cost(a, b)
        assert c < INF, f'blocked edge {a}->{b} in path'
        total += c
    return total


PICK = (0.17, -0.10, 0.85)
PLACE = (0.05, 0.20, 0.85)
PILLAR = ((0.155, 0.045, 0.85), (0.04, 0.04, 0.20))   # scene.yaml intrusion_xy, 0.2 m tall


# ------------------------------------------------------------------ graph
def test_graph_shape_and_points():
    g = make_graph()
    assert g.shape == (14, 25, 9)
    p = (0.173, -0.10, 0.85)
    v = g.nearest_index(p)
    assert np.linalg.norm(g.point(v) - p) <= 0.02 * math.sqrt(3) / 2 + 1e-9   # within half a cell diagonal


def test_obstacle_blocks_and_unblocks():
    g = make_graph()
    changed = g.set_obstacle('pillar', *PILLAR)
    assert g.blocked_count() > 0 and changed
    centre = g.nearest_index(PILLAR[0][:2] + (0.86,))
    assert not g.is_free(centre)
    g.remove_obstacle('pillar')
    assert g.blocked_count() == 0 and g.is_free(centre)


def test_reach_annulus_excludes_vertices():
    g = make_graph(r_min=0.09, r_max=0.26)
    near_base = g.nearest_index((0.04, 0.0, 0.85))
    far = g.nearest_index((0.30, 0.24, 0.85))
    assert not g.is_free(near_base) and not g.is_free(far)


def test_snap_moves_out_of_obstacle():
    g = make_graph()
    g.set_obstacle('pillar', *PILLAR)
    v = g.snap(PILLAR[0][:2] + (0.86,), max_radius=5)
    assert v is not None and g.is_free(v)


# ------------------------------------------------------------------ A*
def test_astar_optimal_vs_dijkstra():
    g = make_graph()
    g.set_obstacle('pillar', *PILLAR)
    s, t = g.snap(PICK), g.snap(PLACE)
    r = AStarPlanner(g).plan(s, t)
    assert r.success
    assert valid_path(g, r.path, s, t) == pytest.approx(r.cost)
    assert r.cost == pytest.approx(dijkstra(g, s, t), rel=1e-9)


def test_astar_no_path_when_walled_off():
    g = make_graph()
    s, t = g.snap(PICK), g.snap(PLACE)
    g.set_obstacle('wall', (0.17, 0.05, 0.86), (0.6, 0.02, 0.4))   # full-height wall across y
    r = AStarPlanner(g).plan(s, t)
    assert not r.success


# ------------------------------------------------------------------ LPA*
def test_lpastar_initial_equals_astar():
    g = make_graph()
    s, t = g.snap(PICK), g.snap(PLACE)
    a = AStarPlanner(g).plan(s, t)
    l = LPAStarPlanner(g).plan(s, t)
    assert l.success and not l.reused
    assert l.cost == pytest.approx(a.cost)
    assert valid_path(g, l.path, s, t) == pytest.approx(l.cost)


def test_lpastar_repair_after_obstacle_appears_and_leaves():
    g = make_graph()
    s, t = g.snap(PICK), g.snap(PLACE)
    lpa = LPAStarPlanner(g)
    first = lpa.plan(s, t)
    ch = g.set_obstacle('pillar', *PILLAR)
    rep = lpa.plan(s, t, ch)
    fresh = AStarPlanner(g).plan(s, t)
    assert rep.reused and rep.success
    assert rep.cost == pytest.approx(fresh.cost)
    assert rep.cost >= first.cost - 1e-12
    valid_path(g, rep.path, s, t)
    ch = g.remove_obstacle('pillar')
    back = lpa.plan(s, t, ch)
    assert back.cost == pytest.approx(first.cost)


def test_lpastar_moved_start_rekeys_and_reuses():
    g = make_graph()
    t = g.snap(PLACE)
    lpa = LPAStarPlanner(g)
    lpa.plan(g.snap(PICK), t)
    g.set_obstacle('pillar', *PILLAR)
    ch = g.set_obstacle('pillar', (0.14, 0.06, 0.85), PILLAR[1])   # obstacle moved
    s2 = g.snap((0.15, -0.05, 0.88))                                # robot stopped mid-route
    rep = lpa.plan(s2, t, ch)
    fresh = AStarPlanner(g).plan(s2, t)
    assert rep.reused
    assert rep.cost == pytest.approx(fresh.cost)
    valid_path(g, rep.path, s2, t)


def test_lpastar_goal_change_resets():
    g = make_graph()
    lpa = LPAStarPlanner(g)
    lpa.plan(g.snap(PICK), g.snap(PLACE))
    r = lpa.plan(g.snap(PICK), g.snap((0.24, -0.07, 0.85)))
    assert not r.reused and r.success


def test_lpastar_repair_expands_fewer_than_initial():
    g = make_graph()
    s, t = g.snap(PICK), g.snap(PLACE)
    lpa = LPAStarPlanner(g)
    first = lpa.plan(s, t)
    ch = g.set_obstacle('small', (0.30, 0.24, 0.94), (0.02, 0.02, 0.02))  # far from the route
    rep = lpa.plan(s, t, ch)
    assert rep.expanded < first.expanded
    assert rep.cost == pytest.approx(first.cost)


@pytest.mark.parametrize('seed', range(12))
def test_lpastar_random_sequences_match_astar(seed):
    rnd = random.Random(seed)
    g = make_graph(res=0.03)
    lpa = LPAStarPlanner(g)
    free = [v for v in g.vertices() if g.is_free(v)]
    t = rnd.choice(free)
    s = rnd.choice(free)
    lpa.plan(s, t)
    for step in range(6):
        oid = f'o{rnd.randint(0, 2)}'
        if rnd.random() < 0.3 and oid in g.obstacles:
            ch = g.remove_obstacle(oid)
        else:
            c = (rnd.uniform(0.06, 0.28), rnd.uniform(-0.22, 0.22), rnd.uniform(0.80, 0.92))
            ch = g.set_obstacle(oid, c, (rnd.uniform(0.02, 0.08),) * 2 + (rnd.uniform(0.02, 0.2),))
        if rnd.random() < 0.5:
            s = rnd.choice(free)
        if not (g.is_free(s) and g.is_free(t)):
            lpa.notify_changes(ch)          # keep the tree consistent even when not planning
            continue
        r = lpa.plan(s, t, ch)
        a = AStarPlanner(g).plan(s, t)
        assert r.success == a.success, f'step {step}'
        if a.success:
            assert r.cost == pytest.approx(a.cost, rel=1e-9), f'step {step}'
            valid_path(g, r.path, s, t)


def test_snap_rejects_far_points():
    g = make_graph()
    assert g.snap((0.0, 0.0, 0.85), max_dist=0.03) is None          # outside bounds (robot base)
    assert g.snap((0.17, -0.10, 0.85), max_dist=0.03) is not None
    g.set_obstacle('pillar', *PILLAR)
    assert g.snap(PILLAR[0][:2] + (0.86,), max_radius=2, max_dist=0.03) is None   # deep inside obstacle
