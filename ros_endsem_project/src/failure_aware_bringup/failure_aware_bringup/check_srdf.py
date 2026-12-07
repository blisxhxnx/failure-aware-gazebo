#!/usr/bin/env python3
"""Compute / verify the SRDF self-collision matrix for the collision geometry in the URDF.

Samples random joint configurations inside the joint limits, runs full-tree forward kinematics
and tests every pair of collision shapes with an oriented-bounding-box separating-axis test
(cylinders are represented by their bounding box -> conservative).

  ros2 run failure_aware_bringup check_srdf            # verify config/mycobot_280_pi.srdf
  ros2 run failure_aware_bringup check_srdf --print    # print a regenerated <disable_collisions> block

Classification (as in the MoveIt Setup Assistant):
  Adjacent - links joined by a joint (or by a chain of fixed joints)
  Always   - in collision in >= 95 % of samples
  Never    - never in collision in N samples
"""
import argparse
import itertools
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np


def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(xyz, rpy):
    M = np.eye(4)
    M[:3, :3] = rpy_m(*rpy)
    M[:3, 3] = xyz
    return M


def axis_rot(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    M = np.eye(4)
    M[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    return M


def parse(urdf):
    r = ET.fromstring(urdf)
    fl = lambda s, d='0 0 0': [float(v) for v in (s if s is not None else d).split()]  # noqa: E731
    shapes = {}
    for L in r.findall('link'):
        for c in L.findall('collision'):
            o = c.find('origin')
            T = tf(fl(o.get('xyz') if o is not None else None), fl(o.get('rpy') if o is not None else None))
            g = c.find('geometry')
            if g.find('box') is not None:
                half = np.array(fl(g.find('box').get('size'))) / 2
            elif g.find('cylinder') is not None:
                rr = float(g.find('cylinder').get('radius'))
                ll = float(g.find('cylinder').get('length'))
                half = np.array([rr, rr, ll / 2])
            elif g.find('sphere') is not None:
                rr = float(g.find('sphere').get('radius'))
                half = np.array([rr, rr, rr])
            else:
                continue
            shapes.setdefault(L.get('name'), []).append((T, half))
    joints = []
    for j in r.findall('joint'):
        o = j.find('origin')
        lim = j.find('limit')
        ax = j.find('axis')
        joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                           child=j.find('child').get('link'),
                           T=tf(fl(o.get('xyz') if o is not None else None), fl(o.get('rpy') if o is not None else None)),
                           axis=fl(ax.get('xyz')) if ax is not None else [1, 0, 0],
                           lo=float(lim.get('lower')) if lim is not None else 0, hi=float(lim.get('upper')) if lim is not None else 0))
    return shapes, joints


def fk_all(joints, q, root='world'):
    T = {root: np.eye(4)}
    pending = list(joints)
    while pending:
        rest = []
        for j in pending:
            if j['parent'] in T:
                M = T[j['parent']] @ j['T']
                if j['type'] in ('revolute', 'continuous'):
                    M = M @ axis_rot(j['axis'], q.get(j['name'], 0.0))
                T[j['child']] = M
            else:
                rest.append(j)
        if len(rest) == len(pending):
            break
        pending = rest
    return T


def obb_overlap(Ta, ha, Tb, hb, margin=0.0):
    A, B = Ta[:3, :3], Tb[:3, :3]
    t = Tb[:3, 3] - Ta[:3, 3]
    ha = ha + margin
    hb = hb + margin
    axes = [A[:, i] for i in range(3)] + [B[:, i] for i in range(3)]
    for i in range(3):
        for k in range(3):
            c = np.cross(A[:, i], B[:, k])
            if np.linalg.norm(c) > 1e-9:
                axes.append(c / np.linalg.norm(c))
    for L in axes:
        ra = sum(ha[i] * abs(A[:, i] @ L) for i in range(3))
        rb = sum(hb[i] * abs(B[:, i] @ L) for i in range(3))
        if abs(t @ L) > ra + rb:
            return False
    return True


def compute(urdf, samples=4000, seed=7):
    shapes, joints = parse(urdf)
    links = sorted(shapes)
    # adjacency through joints; fixed-joint chains are merged into rigid groups
    parent = {j['child']: j for j in joints}
    def rigid_root(l):
        while l in parent and parent[l]['type'] == 'fixed' and parent[l]['parent'] != 'world':
            l = parent[l]['parent']
        return l
    adjacent = set()
    for j in joints:
        a, b = rigid_root(j['parent']), rigid_root(j['child'])
        adjacent.add(frozenset((j['parent'], j['child'])))
        adjacent.add(frozenset((a, b)))
    world_fixed = {l for l in links if rigid_root(l) == l and l in parent and parent[l]['parent'] == 'world'}
    rng = np.random.default_rng(seed)
    movable = [j for j in joints if j['type'] in ('revolute', 'continuous')]
    pairs = [p for p in itertools.combinations(links, 2)]
    hits = {p: 0 for p in pairs}
    for _ in range(samples):
        q = {j['name']: rng.uniform(j['lo'], j['hi']) for j in movable}
        T = fk_all(joints, q)
        for a, b in pairs:
            hit = False
            for (Ta, ha) in shapes[a]:
                for (Tb, hb) in shapes[b]:
                    if obb_overlap(T[a] @ Ta, ha, T[b] @ Tb, hb):
                        hit = True
                        break
                if hit:
                    break
            hits[(a, b)] += hit
    out = {}
    for (a, b), h in hits.items():
        key = frozenset((a, b))
        same_rigid = rigid_root(a) == rigid_root(b)
        if key in adjacent or same_rigid:
            out[(a, b)] = 'Adjacent'
        elif a in world_fixed and b in world_fixed:
            out[(a, b)] = 'Adjacent'     # both fixed to the world -> can never move relative to each other
        elif h >= 0.95 * samples:
            out[(a, b)] = 'Always'
        elif h == 0:
            out[(a, b)] = 'Never'
    return out, hits, samples


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--print', action='store_true', help='print regenerated disable_collisions block')
    ap.add_argument('--samples', type=int, default=3000)
    ap.add_argument('--srdf', default='')
    a = ap.parse_args(argv)
    from failure_aware_bringup import launch_common as lc
    urdf = lc.robot_description_xml(use_sim=False)
    res, hits, n = compute(urdf, a.samples)
    if a.print:
        for (x, y), why in sorted(res.items()):
            print(f'    <disable_collisions link1="{x}" link2="{y}" reason="{why}"/>')
        return 0
    srdf = a.srdf or lc.share('config', 'mycobot_280_pi.srdf')
    r = ET.parse(srdf).getroot()
    declared = {frozenset((d.get('link1'), d.get('link2'))): d.get('reason') for d in r.findall('disable_collisions')}
    bad = 0
    for (x, y), c in hits.items():
        k = frozenset((x, y))
        if k in declared and declared[k] == 'Never' and c > 0:
            print(f'ERROR: {x} <-> {y} declared Never but collided in {c}/{n} samples')
            bad += 1
    missing = [p for p in res if frozenset(p) not in declared]
    print(f'{os.path.basename(srdf)}: {len(declared)} disabled pairs, {bad} contradictions, '
          f'{len(missing)} pairs that could additionally be disabled')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
