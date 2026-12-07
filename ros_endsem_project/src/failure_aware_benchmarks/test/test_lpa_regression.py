"""Regression: benchmark sequences that exposed the floating-point near-tie termination bug of LPA*
(seed 0 event 5, seed 1 event 12). planning_benchmark.run() asserts LPA* cost == fresh A* cost on every plan."""
import os
import tempfile

from failure_aware_benchmarks import planning_benchmark as pb


def test_benchmark_sequences_lpa_equals_astar():
    out = os.path.join(tempfile.mkdtemp(), 'p.csv')
    rows = pb.run([0, 1], 12, 0.02, out)
    assert rows and os.path.exists(out)
