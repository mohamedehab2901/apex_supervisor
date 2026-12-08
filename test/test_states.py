"""Step 1 tests: the states, the order, who drives."""
from apex_supervisor.states import DRIVER, LATCHED, Driver, State, worst


def test_order_worst_is_biggest():
    order = [State.STANDBY, State.NOMINAL, State.LIMITED, State.RECOVERY,
             State.SAFE_STOP, State.STOPPED, State.ESTOP]
    assert order == sorted(State)


def test_worst_wins():
    assert worst([State.NOMINAL, State.RECOVERY, State.LIMITED]) == State.RECOVERY
    assert worst([State.LIMITED, State.SAFE_STOP]) == State.SAFE_STOP
    assert worst([State.SAFE_STOP, State.ESTOP]) == State.ESTOP


def test_nothing_asked_means_nominal():
    assert worst([]) == State.NOMINAL


def test_every_state_has_a_driver():
    assert set(DRIVER) == set(State)


def test_who_drives():
    assert DRIVER[State.NOMINAL] == Driver.MPC
    assert DRIVER[State.LIMITED] == Driver.MPC
    assert DRIVER[State.RECOVERY] == Driver.BACKUP
    assert DRIVER[State.SAFE_STOP] == Driver.BRAKE
    for s in (State.STANDBY, State.STOPPED, State.ESTOP):
        assert DRIVER[s] == Driver.ZERO


def test_latched_states():
    assert LATCHED == {State.STOPPED, State.ESTOP}
