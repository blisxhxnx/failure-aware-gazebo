import pytest

from failure_aware_core import fsm


def test_normal_sequence():
    sm = fsm.StateMachine()
    for s in (fsm.PERCEPTION, fsm.PLANNING, fsm.EXECUTING, fsm.PLANNING, fsm.EXECUTING, fsm.COMPLETED, fsm.IDLE):
        sm.go(s)
    assert sm.rejected == 0 and sm.state == fsm.IDLE


def test_failure_recovery_sequence():
    sm = fsm.StateMachine()
    for s in (fsm.PERCEPTION, fsm.PLANNING, fsm.EXECUTING, fsm.FAILURE, fsm.RECOVERY, fsm.REPLANNING, fsm.PLANNING,
              fsm.EXECUTING, fsm.COMPLETED):
        sm.go(s)


@pytest.mark.parametrize('frm,to', [(fsm.IDLE, fsm.EXECUTING), (fsm.IDLE, fsm.COMPLETED), (fsm.FAILURE, fsm.EXECUTING),
                                    (fsm.COMPLETED, fsm.EXECUTING), (fsm.ABORTED, fsm.PLANNING)])
def test_invalid_transitions_rejected(frm, to):
    sm = fsm.StateMachine()
    sm.state = frm
    with pytest.raises(fsm.InvalidTransition):
        sm.go(to)
    assert not sm.go(to, strict=False) and sm.state == frm and sm.rejected == 2


def test_every_active_state_can_fail_and_abort():
    for s in (fsm.PERCEPTION, fsm.PLANNING, fsm.EXECUTING, fsm.RECOVERY, fsm.REPLANNING):
        assert fsm.FAILURE in fsm.ALLOWED[s] and fsm.ABORTED in fsm.ALLOWED[s]
