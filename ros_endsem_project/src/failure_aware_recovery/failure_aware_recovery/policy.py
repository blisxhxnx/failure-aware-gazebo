"""Recovery policy (pure Python; no ROS): FailureEvent -> RecoveryDirective decision.

Principles
  * state-aware: events arriving while no task is active are IGNORED (never trigger motion);
  * deduplicated: the same (type, entity) within `dedup_s`, or while that failure is already being
    recovered, is IGNORED -- one physical problem produces one recovery;
  * bounded: per (task, failure type) attempt limits and a per-task total budget; exceeding either
    yields SAFE_ABORT, so recovery can never loop;
  * escalating: repeated attempts change the strategy (half speed after a repeated deviation, waiting for
    an obstacle that keeps blocking the route).

Failure types handled: TRAJECTORY_DEVIATION (2) and DYNAMIC_OBSTACLE (3), plus EXECUTION_ANOMALY (6) as a
safety net for timeouts, controller errors and unsafe / failed plans.
"""
from dataclasses import dataclass, field

# failure types (FailureEvent.TYPE_*)
DEVIATION, OBSTACLE, ANOMALY = 2, 3, 6
# directives (RecoveryDirective.ACTION_*)
NONE, REPLAN, ABORT, WAIT = 0, 1, 4, 5
ACTION_NAMES = {0: 'NONE', 1: 'REPLAN_FROM_CURRENT', 4: 'SAFE_ABORT', 5: 'WAIT_AND_RETRY'}
SEV_CRITICAL = 3

DEFAULT_LIMITS = {DEVIATION: 3, OBSTACLE: 4, ANOMALY: 2}


@dataclass
class Decision:
    action: int
    attempt: int = 0
    max_attempts: int = 0
    stop_immediately: bool = False
    wait_s: float = 0.0
    reason: str = ''
    ignored: bool = False


@dataclass
class _Active:
    ftype: int
    entity: str
    t: float


@dataclass
class RecoveryPolicy:
    limits: dict = field(default_factory=lambda: dict(DEFAULT_LIMITS))
    max_total: int = 8
    dedup_s: float = 2.0
    attempts: dict = field(default_factory=dict)      # (task, type) -> n
    totals: dict = field(default_factory=dict)        # task -> n
    recent: dict = field(default_factory=dict)        # (type, entity) -> last time
    active: dict = field(default_factory=dict)        # event_id -> _Active (directive issued, no report yet)

    # ------------------------------------------------------------ bookkeeping
    def report(self, event_id, finished):
        """Supervisor reported the outcome of the recovery for `event_id`."""
        if finished:
            self.active.pop(event_id, None)

    def reset_task(self, task):
        for k in [k for k in self.attempts if k[0] == task]:
            del self.attempts[k]
        self.totals.pop(task, None)
        self.active.clear()
        self.recent.clear()

    def _in_progress(self, ftype, entity):
        return any(a.ftype == ftype and a.entity == entity for a in self.active.values())

    # ------------------------------------------------------------ decision
    def decide(self, event_id, ftype, severity, entity, description, now, task_active, task_id):
        if not task_active:
            return Decision(NONE, ignored=True, reason='no active task')
        key = (ftype, entity)
        last = self.recent.get(key)
        if self._in_progress(ftype, entity) and ftype not in (OBSTACLE,) or \
                (last is not None and now - last < self.dedup_s):
            return Decision(NONE, ignored=True, reason='duplicate of a failure already being handled')
        if ftype == OBSTACLE and self._in_progress(ftype, entity) and severity < SEV_CRITICAL:
            return Decision(NONE, ignored=True, reason='obstacle already being handled')
        self.recent[key] = now
        n = self.attempts.get((task_id, ftype), 0) + 1
        self.attempts[(task_id, ftype)] = n
        tot = self.totals.get(task_id, 0) + 1
        self.totals[task_id] = tot
        lim = self.limits.get(ftype, 2)
        if n > lim:
            return self._abort(n, lim, f'{n - 1} recovery attempts for this failure type exhausted (limit {lim})')
        if tot > self.max_total:
            return self._abort(n, lim, f'total recovery budget of {self.max_total} exhausted')
        d = self._strategy(ftype, entity, description, n, lim)
        if d.action != ABORT:
            self.active[event_id] = _Active(ftype, entity, now)
        return d

    @staticmethod
    def _abort(n, lim, why):
        return Decision(ABORT, n, lim, stop_immediately=True, reason=why)

    def _strategy(self, ftype, entity, desc, n, lim):
        kind = desc.split(':', 1)[0].strip().upper() if desc else ''
        if ftype == DEVIATION:
            # the supervisor runs the re-plan at half speed from the 2nd attempt on
            return Decision(REPLAN, n, lim, stop_immediately=True, wait_s=1.0,
                            reason=f'trajectory deviation on {entity}: stop, settle, replan from the measured state'
                                   + ('' if n == 1 else ' at reduced speed'))
        if ftype == OBSTACLE:
            if n >= 3:
                return Decision(WAIT, n, lim, stop_immediately=True, wait_s=3.0,
                                reason=f'{entity} keeps blocking the route: hold position, wait, then replan')
            return Decision(REPLAN, n, lim, stop_immediately=True,
                            reason=f'{entity} blocks the route: stop, update obstacle map, incremental LPA* replan')
        if ftype == ANOMALY:
            if kind in ('JOINT_STATE_TIMEOUT', 'CONTROLLER_FAILURE'):
                return Decision(ABORT, n, lim, stop_immediately=True,
                                reason=f'{kind}: no reliable robot feedback/control -> safe abort')
            if kind in ('PERCEPTION_TIMEOUT', 'PLANNING_FAILURE'):
                return Decision(WAIT, n, lim, stop_immediately=True, wait_s=2.0,
                                reason=f'{kind}: hold position, wait and retry')
            return Decision(REPLAN, n, lim, stop_immediately=True, wait_s=0.5,
                            reason=f'{kind or "execution anomaly"}: stop and replan from the current state')
        return Decision(NONE, ignored=True, reason='unknown failure type')
