"""Supervisor state machine (pure Python): explicit transition table, rejected transitions, history."""
import threading

from failure_aware_interfaces.msg import SystemState as S

IDLE, PERCEPTION, PLANNING, EXECUTING = S.STATE_IDLE, S.STATE_PERCEPTION, S.STATE_PLANNING, S.STATE_EXECUTING
FAILURE, REPLANNING, RECOVERY = S.STATE_FAILURE_DETECTED, S.STATE_REPLANNING, S.STATE_RECOVERY
COMPLETED, ABORTED, SAFE_STOP = S.STATE_COMPLETED, S.STATE_ABORTED, S.STATE_SAFE_STOP

NAMES = {IDLE: 'IDLE', PERCEPTION: 'PERCEIVING', PLANNING: 'PLANNING', EXECUTING: 'EXECUTING',
         FAILURE: 'FAILURE_DETECTED', REPLANNING: 'REPLANNING', RECOVERY: 'RECOVERING', COMPLETED: 'COMPLETED',
         ABORTED: 'ABORTED', SAFE_STOP: 'SAFE_STOP'}

ALLOWED = {
    IDLE: {PERCEPTION},
    PERCEPTION: {PLANNING, FAILURE, ABORTED, SAFE_STOP},
    PLANNING: {EXECUTING, PERCEPTION, FAILURE, ABORTED, SAFE_STOP},
    EXECUTING: {EXECUTING, PLANNING, PERCEPTION, FAILURE, COMPLETED, ABORTED, SAFE_STOP},
    FAILURE: {RECOVERY, SAFE_STOP, ABORTED},
    RECOVERY: {REPLANNING, PERCEPTION, PLANNING, EXECUTING, SAFE_STOP, ABORTED},
    REPLANNING: {PLANNING, EXECUTING, PERCEPTION, FAILURE, ABORTED, SAFE_STOP},
    SAFE_STOP: {RECOVERY, ABORTED, EXECUTING},      # controlled motion to a safe pose
    COMPLETED: {IDLE},
    ABORTED: {IDLE},
}
# any active state may be interrupted by a detected failure or an abort
for _s in (PERCEPTION, PLANNING, EXECUTING, RECOVERY, REPLANNING):
    ALLOWED[_s] |= {FAILURE, ABORTED, SAFE_STOP}


class InvalidTransition(RuntimeError):
    pass


class StateMachine:
    def __init__(self, on_change=None):
        self.state = IDLE
        self.history = []          # (t, from, to, note)
        self.rejected = 0
        self._lock = threading.Lock()
        self._on_change = on_change

    def go(self, new, t=0.0, note='', strict=True):
        with self._lock:
            old = self.state
            if new not in ALLOWED.get(old, set()):
                self.rejected += 1
                if strict:
                    raise InvalidTransition(f'{NAMES[old]} -> {NAMES[new]} not allowed ({note})')
                return False
            self.state = new
            self.history.append((t, old, new, note))
        if self._on_change:
            self._on_change(old, new, note)
        return True

    def can(self, new):
        return new in ALLOWED.get(self.state, set())

    def active(self):
        return self.state not in (IDLE, COMPLETED, ABORTED)
