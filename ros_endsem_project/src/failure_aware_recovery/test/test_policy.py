from failure_aware_recovery.policy import ABORT, ANOMALY, DEVIATION, NONE, OBSTACLE, REPLAN, WAIT, RecoveryPolicy


def dec(p, eid, ftype, t, sev=2, ent='x', desc='', active=True, task='T1'):
    return p.decide(eid, ftype, sev, ent, desc, t, active, task)


def test_ignored_without_active_task():
    d = dec(RecoveryPolicy(), 'e1', DEVIATION, 0.0, active=False)
    assert d.ignored and d.action == NONE


def test_strategy_per_failure_type():
    p = RecoveryPolicy()
    dv = dec(p, 'b', DEVIATION, 0, ent='joint2')
    assert dv.action == REPLAN and dv.stop_immediately and dv.wait_s == 1.0
    ob = dec(p, 'c', OBSTACLE, 0, ent='pillar')
    assert ob.action == REPLAN and ob.stop_immediately
    assert dec(p, 'f', ANOMALY, 0, ent='f', desc='JOINT_STATE_TIMEOUT: x').action == ABORT
    assert dec(p, 'g', ANOMALY, 0, ent='g', desc='PLANNING_FAILURE: x').action == WAIT


def test_duplicate_suppressed_while_in_progress_and_in_window():
    p = RecoveryPolicy(dedup_s=2.0)
    assert dec(p, 'e1', DEVIATION, 0.0, ent='joint2').action == REPLAN
    assert dec(p, 'e2', DEVIATION, 1.0, ent='joint2').ignored        # dedup window
    assert dec(p, 'e3', DEVIATION, 5.0, ent='joint2').ignored        # still in progress
    p.report('e1', finished=True)
    assert dec(p, 'e4', DEVIATION, 6.0, ent='joint2').action == REPLAN


def test_deviation_max_3_tries_then_safe_abort():
    p = RecoveryPolicy()
    acts = []
    for k in range(5):
        d = dec(p, f'e{k}', DEVIATION, 10.0 * k, ent='joint2')
        acts.append(d.action)
        p.report(f'e{k}', finished=True)
    assert acts == [REPLAN, REPLAN, REPLAN, ABORT, ABORT]


def test_obstacle_max_4_tries_then_safe_abort():
    p = RecoveryPolicy()
    acts = []
    for k in range(5):
        acts.append(dec(p, f'o{k}', OBSTACLE, 10.0 * k, ent='pillar').action)
        p.report(f'o{k}', finished=True)
    assert acts == [REPLAN, REPLAN, WAIT, WAIT, ABORT]


def test_total_budget():
    p = RecoveryPolicy(max_total=3)
    out = [dec(p, f'e{k}', t, 10.0 * k, ent=f'o{k}').action
           for k, t in enumerate([DEVIATION, OBSTACLE, DEVIATION, OBSTACLE])]
    assert out[:3] == [REPLAN] * 3 and out[3] == ABORT


def test_default_limits_match_guide():
    p = RecoveryPolicy()
    assert p.limits[DEVIATION] == 3 and p.limits[OBSTACLE] == 4
    assert p.max_total == 8 and p.dedup_s == 2.0


def test_new_task_resets_counters():
    p = RecoveryPolicy()
    for k in range(4):
        dec(p, f'e{k}', DEVIATION, 10.0 * k, ent='joint2'); p.report(f'e{k}', True)
    p.reset_task('T1')
    assert dec(p, 'n', DEVIATION, 100, ent='joint2').action == REPLAN


def test_persistent_obstacle_waits_3s():
    p = RecoveryPolicy()
    ds = [dec(p, f'o{k}', OBSTACLE, 10.0 * k, sev=3, ent='pillar') for k in range(3)]
    assert [d.action for d in ds] == [REPLAN, REPLAN, WAIT] and ds[2].wait_s == 3.0


def test_concurrent_different_failures_both_handled():
    p = RecoveryPolicy()
    assert dec(p, 'a', OBSTACLE, 0.0, ent='pillar').action == REPLAN
    assert dec(p, 'b', DEVIATION, 0.1, ent='joint2').action == REPLAN
