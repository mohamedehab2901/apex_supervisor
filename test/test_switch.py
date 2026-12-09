"""Step 5 tests: the right command on /pre_drive in every state."""
from dataclasses import replace

import pytest

from apex_supervisor.config import load_config
from apex_supervisor.flags import CommandIn
from apex_supervisor.states import Driver, State
from apex_supervisor.switch import DriveCmd, Switch

NOW = 100.0
MPC = CommandIn(received_s=NOW - 0.01, steer_rad=0.20, accel_mps2=1.0)
BACKUP = CommandIn(received_s=NOW - 0.05, steer_rad=-0.10, accel_mps2=0.5)


@pytest.fixture
def cfg():
    return load_config()


def choose(cfg, state, mpc=MPC, backup=BACKUP, switch=None):
    return (switch or Switch(cfg)).choose(NOW, state, mpc, backup)


# ---------------------------------------------------------------- the table
@pytest.mark.parametrize("state", [State.NOMINAL, State.LIMITED])
def test_mpc_command_copied_unchanged(cfg, state):
    c = choose(cfg, state)
    assert c.driver == Driver.MPC and c.cmd == DriveCmd(0.20, 1.0) and c.note == ""


def test_backup_command_copied_unchanged(cfg):
    c = choose(cfg, State.RECOVERY)
    assert c.driver == Driver.BACKUP and c.cmd == DriveCmd(-0.10, 0.5)


@pytest.mark.parametrize("state", [State.STANDBY, State.STOPPED, State.ESTOP])
def test_zero_when_nobody_drives(cfg, state):
    c = choose(cfg, state)
    assert c.driver == Driver.ZERO and c.cmd == DriveCmd(0.0, 0.0)


def test_safe_stop_brakes_and_keeps_the_last_steering(cfg):
    sw = Switch(cfg)
    choose(cfg, State.NOMINAL, switch=sw)                  # last sent steering = 0.20
    c = choose(cfg, State.SAFE_STOP, switch=sw)
    assert c.driver == Driver.BRAKE
    assert c.cmd == DriveCmd(0.20, -cfg.brake_decel_mps2)


def test_brake_keeps_its_steering_tick_after_tick(cfg):
    sw = Switch(cfg)
    choose(cfg, State.RECOVERY, switch=sw)                 # backup steering -0.10
    for _ in range(5):
        c = choose(cfg, State.SAFE_STOP, switch=sw)
    assert c.cmd.steer_rad == -0.10


# ---------------------------------------------------------------- safety net: stale commands
def test_missing_mpc_command_means_brake(cfg):
    c = choose(cfg, State.NOMINAL, mpc=None)
    assert c.driver == Driver.BRAKE and "MPC" in c.note


def test_old_mpc_command_means_brake(cfg):
    c = choose(cfg, State.LIMITED, mpc=replace(MPC, received_s=NOW - 0.2))
    assert c.driver == Driver.BRAKE


def test_late_but_not_too_old_mpc_is_still_copied(cfg):
    c = choose(cfg, State.LIMITED, mpc=replace(MPC, received_s=NOW - 0.05))   # 50 ms: LIMITED zone
    assert c.driver == Driver.MPC


def test_silent_backup_means_brake(cfg):
    c = choose(cfg, State.RECOVERY, backup=replace(BACKUP, received_s=NOW - 0.5))
    assert c.driver == Driver.BRAKE and "backup" in c.note


# ---------------------------------------------------------------- decision 4: stop_by
def test_stop_by_controller_lets_a_healthy_mpc_brake(cfg):
    c = choose(replace(cfg, stop_by="controller"), State.SAFE_STOP)
    assert c.driver == Driver.MPC and c.cmd == DriveCmd(0.20, 1.0)


@pytest.mark.parametrize("bad_mpc", [None,                                        # silent
                                     replace(MPC, received_s=NOW - 0.2),         # too old
                                     replace(MPC, steer_rad=0.9)])               # out of bounds
def test_stop_by_controller_but_mpc_failed_supervisor_brakes(cfg, bad_mpc):
    c = choose(replace(cfg, stop_by="controller"), State.SAFE_STOP, mpc=bad_mpc)
    assert c.driver == Driver.BRAKE and "not healthy" in c.note


@pytest.mark.parametrize("state", [State.STANDBY, State.STOPPED, State.ESTOP])
def test_stop_by_controller_does_not_change_zero_states(cfg, state):
    assert choose(replace(cfg, stop_by="controller"), state).driver == Driver.ZERO
