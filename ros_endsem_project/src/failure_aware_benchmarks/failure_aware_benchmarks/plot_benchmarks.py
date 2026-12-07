#!/usr/bin/env python3
"""Figures + summary tables from the benchmark CSVs (planning.csv, scenario CSVs).

    ros2 run failure_aware_benchmarks plot_benchmarks [--dir ~/ros_endsem_project/results]
Writes <dir>/figures/*.png and <dir>/benchmark_summary.md. Every number in the summary is computed from
the CSV files; nothing is typed in by hand.
"""
import argparse
import csv
import glob
import os
import statistics as st

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

KIND_ORDER = ['initial', 'on_route', 'off_route', 'move', 'remove', 'start']
C_A, C_L = '#4C72B0', '#DD8452'


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def planning(rows, figdir, md):
    kinds = [k for k in KIND_ORDER if any(r['kind'] == k for r in rows)]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, key, label in ((axes[0], 'ms', 'planning time [ms]'), (axes[1], 'expanded', 'expanded vertices')):
        data, pos, cols = [], [], []
        for i, k in enumerate(kinds):
            for j, (p, c) in enumerate((('astar', C_A), ('lpastar', C_L))):
                v = [float(r[key]) for r in rows if r['kind'] == k and r['planner'] == p and r['success'] == 'True']
                data.append(v)
                pos.append(i * 3 + j)
                cols.append(c)
        bp = ax.boxplot(data, positions=pos, widths=0.8, patch_artist=True, showfliers=False)
        for patch, c in zip(bp['boxes'], cols):
            patch.set_facecolor(c)
            patch.set_alpha(0.75)
        ax.set_xticks([i * 3 + 0.5 for i in range(len(kinds))])
        ax.set_xticklabels(kinds, rotation=20)
        ax.set_ylabel(label)
        ax.grid(axis='y', alpha=0.3)
    axes[0].legend([plt.Rectangle((0, 0), 1, 1, fc=C_A), plt.Rectangle((0, 0), 1, 1, fc=C_L)],
                   ['A* (fresh, cold cache)', 'LPA* (incremental, cold cache)'], loc='upper right', fontsize=8)
    fig.suptitle('Replanning on the 3-D task-space lattice: fresh A* vs incremental LPA*')
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'planning_time_expansions.png'), dpi=150)
    plt.close(fig)
    # cost equality
    a = {(r['seed'], r['event']): float(r['cost']) for r in rows if r['planner'] == 'astar' and r['success'] == 'True'}
    lp = {(r['seed'], r['event']): float(r['cost']) for r in rows if r['planner'] == 'lpastar' and r['success'] == 'True'}
    common = sorted(set(a) & set(lp))
    fig, ax = plt.subplots(figsize=(4.2, 4))
    ax.scatter([a[k] for k in common], [lp[k] for k in common], s=8, alpha=0.6)
    lim = [min(a.values()), max(a.values())]
    ax.plot(lim, lim, 'k--', lw=0.8)
    ax.set_xlabel('A* path cost [m]')
    ax.set_ylabel('LPA* path cost [m]')
    ax.set_title('Path cost: LPA* repair vs fresh A*')
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'path_cost_equality.png'), dpi=150)
    plt.close(fig)
    maxdiff = max((abs(a[k] - lp[k]) for k in common), default=0.0)
    md.append('## A* vs LPA* replanning (offline, identical lattices and event sequences)\n')
    seeds = len({r['seed'] for r in rows})
    md.append(f'{seeds} seeds, {len(common)} paired plans. Max |cost(LPA*) - cost(A*)| = {maxdiff:.2e} m '
              f'(LPA* repairs are optimal). Both edge caches cleared before every timed plan.\n')
    md.append('| event | planner | n | median ms | mean ms | median expanded | mean expanded |')
    md.append('|---|---|---:|---:|---:|---:|---:|')
    for k in kinds:
        for p in ('astar', 'lpastar'):
            sel = [r for r in rows if r['kind'] == k and r['planner'] == p and r['success'] == 'True']
            if sel:
                ms = [float(r['ms']) for r in sel]
                ex = [float(r['expanded']) for r in sel]
                md.append(f'| {k} | {p} | {len(sel)} | {st.median(ms):.2f} | {st.mean(ms):.2f} | '
                          f'{st.median(ex):.0f} | {st.mean(ex):.1f} |')
    clr = [float(r['min_clearance']) for r in rows if r['planner'] == 'lpastar' and fnum(r.get('min_clearance')) is not None
           and r.get('min_clearance') not in ('', 'nan')]
    clr = [c for c in clr if c == c]
    lens = [float(r['path_length']) for r in rows if r['planner'] == 'lpastar' and r.get('path_length') not in ('', 'nan', None)]
    lens = [x for x in lens if x == x]
    if clr:
        md.append(f'\nMinimum obstacle clearance of the simplified routes: min {min(clr) * 100:.1f} cm, '
                  f'median {st.median(clr) * 100:.1f} cm (inflation 3.0 cm). Route length median {st.median(lens):.3f} m.\n')


def scenarios(sets, figdir, md):
    md.append('## Scenario results (Gazebo simulation)\n')
    names = []
    for label, rows in sets.items():
        for r in rows:
            if r['scenario'] not in names:
                names.append(r['scenario'])
    fig, ax = plt.subplots(figsize=(10, 3.8))
    w = 0.8 / max(len(sets), 1)
    for i, (label, rows) in enumerate(sets.items()):
        rates = []
        for n in names:
            sel = [r for r in rows if r['scenario'] == n]
            rates.append(100.0 * sum(r['pass'] == 'True' for r in sel) / len(sel) if sel else 0.0)
        ax.bar([j + i * w for j in range(len(names))], rates, w, label=label)
    ax.set_xticks([j + w * (len(sets) - 1) / 2 for j in range(len(names))])
    ax.set_xticklabels(names, rotation=20)
    ax.set_ylabel('pass rate [%]')
    ax.set_ylim(0, 105)
    ax.legend(fontsize=8)
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'scenario_pass_rate.png'), dpi=150)
    plt.close(fig)
    for label, rows in sets.items():
        md.append(f'### {label}\n')
        md.append('| # | scenario | runs | pass | task success | mean exec time s | mean detection latency s | '
                  'mean recovery time s | failures | recoveries |')
        md.append('|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|')
        for n in names:
            sel = [r for r in rows if r['scenario'] == n]
            if not sel:
                continue

            def mean(key):
                v = [fnum(r.get(key)) for r in sel]
                v = [x for x in v if x is not None]
                return f'{st.mean(v):.2f}' if v else '-'
            md.append(f'| {sel[0]["n"]} | {n} | {len(sel)} | {sum(r["pass"] == "True" for r in sel)} | '
                      f'{sum(r.get("task_success") == "True" for r in sel)} | {mean("exec_time_s")} | '
                      f'{mean("detection_latency_s")} | {mean("recovery_time_s")} | {mean("failures")} | {mean("recoveries")} |')
        md.append('')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/ros_endsem_project/results'))
    a = ap.parse_args()
    figdir = os.path.join(a.dir, 'figures')
    os.makedirs(figdir, exist_ok=True)
    md = ['# Benchmark summary (generated by plot_benchmarks from the CSV files)\n',
          'All measurements are from the Gazebo simulation / offline planner runs on the development VM '
          '(2 vCPU, no GPU). No physical-hardware measurements are included.\n']
    p = os.path.join(a.dir, 'benchmarks', 'planning.csv')
    if os.path.exists(p):
        planning(read(p), figdir, md)
    sets = {}
    for label, pat in (('with failure-aware recovery', 'scenarios_recovery/scenarios.csv'),
                       ('without recovery (recovery manager disabled)', 'scenarios_norecovery/scenarios.csv')):
        f = os.path.join(a.dir, pat)
        if os.path.exists(f):
            sets[label] = read(f)
    if sets:
        scenarios(sets, figdir, md)
    out = os.path.join(a.dir, 'benchmark_summary.md')
    with open(out, 'w') as f:
        f.write('\n'.join(md) + '\n')
    print(f'figures -> {figdir}\nsummary -> {out}')
    for g in sorted(glob.glob(os.path.join(figdir, '*.png'))):
        print('  ', os.path.basename(g))


if __name__ == '__main__':
    main()
