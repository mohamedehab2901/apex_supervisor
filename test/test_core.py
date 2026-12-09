"""Step 6 tests: whole ticks (flags -> state machine -> switch), as node.py runs them."""
from dataclasses import replace

import pytest

from apex_supervisor import flags as F
from apex_supervisor.config import load_config
from apex_supervisor.core import Inputs, Supervisor
from apex_supervisor.state_machine import CarIn
from apex_supervisor.states import Driver, State

DT = 0.02
CRASH_BIT = 12


class World:
    """Fake teammates: every tick each healthy source sends a fresh message."""
    def __init__(self):
        self.cfg = replace(load_config(), crash_bit=CRASH_BIT)
        self.now = 0.0
        self.sup = Supervisor(self.cfg, self.now)
        self.mpc_alive = self.backup_alive = True
        self.flags = 0
        self.speed = 1.5
        self.kill = False
        self.last = None

    def inputs(self):
        n = self.now
        inp = Inputs(
            estimate=F.EstimateIn(n, n, 0.05, F.MODE_OK, self.flags, True),
            obstacles=F.ObstaclesIn(n, F.OBST_OK),
            planning=F.PlanningIn(n, "OK", False, "OK"),
            car=CarIn(self.speed, 0.0, 0.0),
            kill_pressed=self.kill)
        if self.mpc_alive:
            self.mpc = F.CommandIn(n, 0.2, 1.0)
        if self.backup_alive:
            self.backup = F.CommandIn(n, -0.1, 0.5)
            self.status = F.BackupIn(n, "DRIVING")
        inp.mpc = getattr(self, "mpc", None)
        inp.backup_cmd = getattr(self, "backup", None)
        inp.backup_status = getattr(self, "status", None)
        return inp

    def run(self, seconds, rearm=False):
        for _ in range(round(seconds / DT)):
            self.now += DT
            self.last = self.sup.tick(self.now, self.inputs(), rearm)
        return self.last


@pytest.fixture
def w():
    world = World()
    assert world.run(1.1).state == State.NOMINAL
    return world


def test_start_up_then_mpc_drives():
    w = World()
    assert w.run(0.5).choice.driver == Driver.ZERO            # STANDBY
    r = w.run(0.6)
    assert r.state == State.NOMINAL and r.choice.driver == Driver.MPC


def test_scenario_a_mpc_silent_backup_takes_over(w):
    w.mpc_alive = False
    assert w.run(0.06).state == State.LIMITED                  # 30 ms late
    r = w.run(0.06)
    assert r.state == State.RECOVERY and r.choice.driver == Driver.BACKUP
    assert "MPC silent" in r.reason


def test_scenario_d_mpc_back_takes_over_again(w):
    w.mpc_alive = False
    w.run(0.2)
    w.mpc_alive = True
    assert w.run(0.9).state == State.RECOVERY
    r = w.run(0.2)
    assert r.state == State.NOMINAL and r.choice.driver == Driver.MPC


def test_scenario_c_crash_brake_stop_rearm(w):
    w.flags = 1 << CRASH_BIT
    r = w.run(DT)
    assert r.state == State.SAFE_STOP and r.choice.driver == Driver.BRAKE
    w.flags, w.speed = 0, 0.0                                  # bit cleared, car stands still
    assert w.run(0.6).state == State.STOPPED
    assert w.run(5.0).state == State.STOPPED                   # latched
    assert w.run(DT, rearm=True).state == State.STANDBY
    w.speed = 1.5
    assert w.run(1.1).state == State.NOMINAL


def test_backup_dies_while_driving(w):
    w.mpc_alive = False
    w.run(0.2)                                                 # RECOVERY, backup drives
    w.backup_alive = False
    r = w.run(0.3)
    assert r.state == State.SAFE_STOP and r.choice.driver == Driver.BRAKE


def test_backup_status_ignored_while_mpc_drives(w):
    w.backup_alive = False                                     # backup dead, but not needed
    assert w.run(1.0).state == State.NOMINAL


def test_kill_switch(w):
    w.kill = True
    r = w.run(DT)
    assert r.state == State.ESTOP and r.choice.driver == Driver.ZERO
    assert r.changed and r.reason == "kill switch pressed"
