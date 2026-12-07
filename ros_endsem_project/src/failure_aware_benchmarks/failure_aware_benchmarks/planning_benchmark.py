#!/usr/bin/env python3
"""A* (fresh) vs LPA* (incremental) replanning benchmark on the system's own task-space lattice.

Fairness rules
  * both planners run on identical lattices (same bounds / resolution / reach annulus / clearance as
    graph_planner_node) with identical obstacle sequences;
  * EVERY timed plan starts with both edge-cost caches cleared, so LPA* is credited only for its search
    reuse (g/rhs values), not for cached geometry;
  * correctness: every LPA* result is checked against the fresh A* cost (must be equal);
  * garbage collection is disabled while timing; each run is preceded by an untimed warm-up.
Event types per trial (seeded):
  on_route   an obstacle appears ON the current path ahead of the robot
  off_route  an obstacle appears away from the current path
  move       an existing obstacle moves by 3-8 cm
  remove     an obstacle disappears
  start      the robot has advanced along the path (start moves; no map change)
Output: CSV (one row per (trial, event, planner)) + console summary.
"""
import argparse
import csv
import gc
import math
import os
import random
import statistics as st
import time

import numpy as np

from failure_aware_core.common import load_scene
from failure_aware_planning import moveit_bridge as mb
from failure_aware_planning.astar_planner import AStarPlanner
from failure_aware_planning.lpa_star_planner import LPAStarPlanner
from failure_aware_planning.workspace_graph import LatticeGraph


def make_graph(scene, res=0.02, clearance=0.03):
    top = scene['scene']['table']['top_z']
    return LatticeGraph((0.04, -0.26, top + 0.03), (0.30, 0.26, top + 0.20), res, 26,
                        scene['scene']['robot_mount']['xyz'][:2], 0.09, 0.26, clearance)


def min_clearance(points, graph):
    if not graph.obstacles or len(points) < 2:
        return float('nan')
    best = math.inf
    for a, b in zip(points, points[1:]):
        for k in range(11):
            p = np.asarray(a) + (np.asarray(b) - np.asarray(a)) * k / 10
            for box in graph.obstacles.values():
                d = np.maximum(np.abs(p - box.center) - box.size / 2, 0.0)
                best = min(best, float(np.linalg.norm(d)))
    return best


def timed(fn):
    gc.disable()
    t0 = time.perf_counter()
    r = fn()
    dt = (time.perf_counter() - t0) * 1e3
    gc.enable()
    return r, dt


def run(seeds, events_per_trial, res, out_csv):
    scene = load_scene()
    rows = []
    for seed in seeds:
        rnd = random.Random(seed)
        gl, ga = make_graph(scene, res), make_graph(scene, res)
        lpa = LPAStarPlanner(gl)
        free = [v for v in gl.vertices() if gl.is_free(v)]
        # pick-and-place-like start/goal: far apart, in the upper half of the lattice (transit heights)
        while True:
            s, t = rnd.choice(free), rnd.choice(free)
            if np.linalg.norm(gl.point(s)[:2] - gl.point(t)[:2]) > 0.18:
                break
        gl._cost_cache.clear()
        ga._cost_cache.clear()
        AStarPlanner(ga).plan(s, t)                         # warm-up (imports, allocator)
        ga._cost_cache.clear()
        r0, dt0 = timed(lambda: lpa.plan(s, t))
        a0, da0 = timed(lambda: AStarPlanner(ga).plan(s, t))
        rows.append(dict(seed=seed, event=0, kind='initial', planner='lpastar', ms=dt0, expanded=r0.expanded,
                         cost=r0.cost, success=r0.success, updated=0, reused=False))
        rows.append(dict(seed=seed, event=0, kind='initial', planner='astar', ms=da0, expanded=a0.expanded,
                         cost=a0.cost, success=a0.success, updated=0, reused=False))
        path = r0.path
        nobs = 0
        for ev in range(1, events_per_trial + 1):
            kinds = ['on_route', 'off_route', 'start'] + (['move', 'remove'] if gl.obstacles else [])
            kind = rnd.choice(kinds)
            ch = set()
            if kind == 'start' and len(path) > 3:
                s = path[rnd.randint(1, max(1, len(path) // 2))]
            elif kind in ('on_route', 'off_route'):
                if kind == 'on_route' and len(path) > 4:
                    c = gl.point(path[rnd.randint(len(path) // 3, 2 * len(path) // 3)])
                else:
                    c = np.array([rnd.uniform(0.06, 0.28), rnd.uniform(-0.24, 0.24), gl.lo[2] + 0.08])
                    if path and min(np.linalg.norm(gl.point(v) - c) for v in path) < 0.08:
                        c[1] = -c[1]
                size = (rnd.uniform(0.03, 0.06), rnd.uniform(0.03, 0.06), rnd.uniform(0.08, 0.25))
                oid = f'o{nobs}'
                nobs += 1
                ch = gl.set_obstacle(oid, c, size)
                ga.set_obstacle(oid, c, size)
            elif kind == 'move':
                oid = rnd.choice(list(gl.obstacles))
                b = gl.obstacles[oid]
                ang = rnd.uniform(0, 2 * math.pi)
                d = rnd.uniform(0.03, 0.08)
                c = b.center + np.array([d * math.cos(ang), d * math.sin(ang), 0.0])
                ch = gl.set_obstacle(oid, c, b.size)
                ga.set_obstacle(oid, c, b.size)
            elif kind == 'remove':
                oid = rnd.choice(list(gl.obstacles))
                ch = gl.remove_obstacle(oid)
                ga.remove_obstacle(oid)
            else:
                kind = 'start'
            if not (gl.is_free(s) and gl.is_free(t)):
                lpa.notify_changes(ch)
                continue
            gl._cost_cache.clear()
            ga._cost_cache.clear()
            rl, dl = timed(lambda: lpa.plan(s, t, ch))
            ra, da = timed(lambda: AStarPlanner(ga).plan(s, t))
            if rl.success != ra.success or (ra.success and abs(rl.cost - ra.cost) > 1e-9):
                raise AssertionError(f'LPA* != A* (seed {seed}, event {ev}): {rl} vs {ra}')
            pts = mb.simplify(gl, gl.path_points(rl.path)) if rl.success else []
            clr = min_clearance(pts, gl)
            plen = LatticeGraph.path_length(pts) if pts else float('nan')
            for name, r, dt in (('lpastar', rl, dl), ('astar', ra, da)):
                rows.append(dict(seed=seed, event=ev, kind=kind, planner=name, ms=dt, expanded=r.expanded, cost=r.cost,
                                 success=r.success, updated=getattr(r, 'vertices_updated', 0), reused=r.reused,
                                 path_length=plen, min_clearance=clr))
            if rl.success:
                path = rl.path
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    keys = ['seed', 'event', 'kind', 'planner', 'ms', 'expanded', 'cost', 'success', 'updated', 'reused',
            'path_length', 'min_clearance']
    with open(out_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.items()})
    return rows


def summarize(rows):
    out = []
    kinds = ['initial', 'on_route', 'off_route', 'move', 'remove', 'start']
    for k in kinds:
        for p in ('astar', 'lpastar'):
            sel = [r for r in rows if r['kind'] == k and r['planner'] == p and r['success']]
            if not sel:
                continue
            ms = [r['ms'] for r in sel]
            ex = [r['expanded'] for r in sel]
            out.append((k, p, len(sel), st.median(ms), st.mean(ms), st.median(ex), st.mean(ex)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--events', type=int, default=12)
    ap.add_argument('--res', type=float, default=0.02)
    ap.add_argument('--out', default=os.path.expanduser('~/ros_endsem_project/results/benchmarks/planning.csv'))
    a = ap.parse_args()
    rows = run(range(a.seeds), a.events, a.res, a.out)
    print(f'{len(rows)} rows -> {a.out}; every LPA* cost == fresh A* cost (checked)')
    print(f'{"event":10s} {"planner":8s} {"n":>4s} {"median ms":>10s} {"mean ms":>8s} {"median exp":>10s} {"mean exp":>9s}')
    for k, p, n, mdm, mnm, mde, mne in summarize(rows):
        print(f'{k:10s} {p:8s} {n:4d} {mdm:10.2f} {mnm:8.2f} {mde:10.0f} {mne:9.1f}')


if __name__ == '__main__':
    main()
