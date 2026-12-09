"""Step 4 tests: every arrow of the state diagram, ticking at 50 Hz like the real node."""
import pytest

from apex_supervisor.config import load_config
from apex_supervisor.flags import Request
from apex_supervisor.state_machine import CarIn, StateMachine
from apex_supervisor.states import State

DT = 0.02                                                  # 50 Hz
ON_LINE = CarIn(speed_mps=1.5, ey_err_m=0.05, epsi_rad=0.05)
STILL = CarIn(speed_mps=0.0, ey_err_m=0.0, epsi_rad=0.0)
OK = []                                                    # no request = all fine


def req(state):
    return [Request(state, f"test asks {state.name}")]


class Clock:
    """Drives a StateMachine tick by tick."""
    def __init__(self):
        self.now = 0.0
        self.sm = StateMachine(load_config(), self.now)

    def run(self, seconds, requests, car=ON_LINE, rearm=False):
        for _ in range(round(seconds / DT)):
            self.now += DT
            self.sm.update(self.now, requests, car, rearm)
        return self.sm.state

    def tick(self, requests, car=ON_LINE, rearm=False):
        return self.run(DT, requests, car, rearm)


@pytest.fixture
def c():
    return Clock()


@pytest.fixture
def nominal(c):
    c.run(1.1, OK)
    assert c.sm.state == State.NOMINAL
    return c


# ---------------------------------------------------------------- STANDBY
def test_starts_in_standby(c):
    assert c.sm.state == State.STANDBY


def test_arms_only_after_1s_all_ok(c):
    assert c.run(0.9, OK) == State.STANDBY
    assert c.run(0.2, OK) == State.NOMINAL
    assert c.sm.reason == "armed: all OK"


def test_standby_waits_while_anything_is_wrong(c):
    assert c.run(5.0, req(State.RECOVERY)) == State.STANDBY     # e.g. Fatma still INIT
    assert c.run(5.0, req(State.SAFE_STOP)) == State.STANDBY    # no braking / latching before arming


def test_a_blip_restarts_the_arming_timer(c):
    c.run(0.8, OK)
    c.tick(req(State.LIMITED))
    assert c.run(0.8, OK) == State.STANDBY
    assert c.run(0.3, OK) == State.NOMINAL


# ---------------------------------------------------------------- Rule 1 + Rule 2: NOMINAL <-> LIMITED
def test_worse_at_once(nominal):
    assert nominal.tick(req(State.LIMITED)) == State.LIMITED
    assert nominal.sm.reason == "test asks LIMITED"


def test_limited_back_to_nominal_after_1s_clean(nominal):
    nominal.tick(req(State.LIMITED))
    assert nominal.run(0.9, OK) == State.LIMITED
    assert nominal.run(0.2, OK) == State.NOMINAL


def test_a_blip_restarts_the_clean_timer(nominal):
    nominal.tick(req(State.LIMITED))
    nominal.run(0.8, OK)
    nominal.tick(req(State.LIMITED))
    assert nominal.run(0.8, OK) == State.LIMITED
    assert nominal.run(0.3, OK) == State.NOMINAL


def test_limited_too_long_goes_to_recovery(nominal):
    assert nominal.run(2.9, req(State.LIMITED)) == State.LIMITED
    assert nominal.run(0.2, req(State.LIMITED)) == State.RECOVERY


# ---------------------------------------------------------------- Rule 4: RECOVERY
@pytest.fixture
def recovery(nominal):
    assert nominal.tick(req(State.RECOVERY)) == State.RECOVERY
    return nominal


def test_recovery_back_to_mpc_when_all_return_checks_hold(recovery):
    assert recovery.run(0.9, OK) == State.RECOVERY
    assert recovery.run(0.2, OK) == State.NOMINAL
    assert "return checks OK" in recovery.sm.reason


@pytest.mark.parametrize("car", [CarIn(1.5, 0.5, 0.05),     # too far from the line
                                 CarIn(1.5, 0.05, 0.6),     # pointing the wrong way
                                 CarIn(0.2, 0.05, 0.05),    # too slow for the MPC
                                 None])                     # no estimate
def test_recovery_stays_if_the_car_is_not_back_on_the_line(recovery, car):
    assert recovery.run(3.0, OK, car=car) == State.RECOVERY


def test_recovery_stays_while_a_warning_remains(recovery):
    assert recovery.run(3.0, req(State.LIMITED)) == State.RECOVERY   # RECOVERY never steps to LIMITED


# ---------------------------------------------------------------- SAFE_STOP -> STOPPED -> rearm
@pytest.fixture
def safe_stop(nominal):
    assert nominal.tick(req(State.SAFE_STOP)) == State.SAFE_STOP
    return nominal


def test_safe_stop_never_goes_back_up(safe_stop):
    assert safe_stop.run(5.0, OK) == State.SAFE_STOP          # the car is still moving


def test_safe_stop_becomes_stopped_when_still(safe_stop):
    assert safe_stop.run(0.4, OK, car=STILL) == State.SAFE_STOP
    assert safe_stop.run(0.2, OK, car=STILL) == State.STOPPED


def test_safe_stop_without_estimate_keeps_braking(safe_stop):
    assert safe_stop.run(5.0, OK, car=None) == State.SAFE_STOP


def test_stopped_is_latched_until_rearm(safe_stop):
    safe_stop.run(0.6, OK, car=STILL)
    assert safe_stop.run(10.0, OK, car=STILL) == State.STOPPED
    assert safe_stop.tick(OK, car=STILL, rearm=True) == State.STANDBY
    assert safe_stop.run(1.1, OK) == State.NOMINAL            # then arms like at start-up


def test_every_driving_state_can_go_to_safe_stop(nominal):
    nominal.tick(req(State.LIMITED))
    assert nominal.tick(req(State.SAFE_STOP)) == State.SAFE_STOP


# ---------------------------------------------------------------- ESTOP
@pytest.mark.parametrize("before", [State.STANDBY, State.NOMINAL, State.SAFE_STOP])
def test_estop_from_anywhere(c, before):
    if before != State.STANDBY:
        c.run(1.1, OK)
    if before == State.SAFE_STOP:
        c.tick(req(State.SAFE_STOP))
    assert c.tick(req(State.ESTOP)) == State.ESTOP


def test_estop_rearm_needs_the_switch_released(nominal):
    nominal.tick(req(State.ESTOP))
    assert nominal.tick(req(State.ESTOP), rearm=True) == State.ESTOP     # still pressed: refused
    assert nominal.run(5.0, OK) == State.ESTOP                           # released, but latched
    assert nominal.tick(OK, rearm=True) == State.STANDBY
