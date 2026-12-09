"""Step 3 tests: every row of the flag table."""
import math
from dataclasses import replace

import pytest

from apex_supervisor import flags as F
from apex_supervisor.config import load_config
from apex_supervisor.states import State, worst

NOW = 100.0


@pytest.fixture
def cfg():
    # the real yaml (OFF_TRACK = bit 6), with made-up free bits 12..14 for CRASH / SPIN / STALL
    return replace(load_config(), crash_bit=12, spin_bit=13, stall_bit=14)


def states(requests):
    return {r.state for r in requests}


# ---------------------------------------------------------------- Fatma /state_estimate
def est(**changes):
    good = dict(received_s=NOW - 0.01, stamp_s=NOW - 0.01, valid_for_s=0.05,
                mode=F.MODE_OK, flags=0, track_ok=True)
    return F.EstimateIn(**{**good, **changes})


def test_estimate_ok_asks_nothing(cfg):
    assert F.fatma_estimate(cfg, NOW, est()) == []


@pytest.mark.parametrize("mode, expected", [(F.MODE_DEGRADED, State.LIMITED),
                                            (F.MODE_LOST, State.RECOVERY),
                                            (F.MODE_INIT, State.RECOVERY)])
def test_estimate_modes(cfg, mode, expected):
    assert states(F.fatma_estimate(cfg, NOW, est(mode=mode))) == {expected}


def test_estimate_never_received(cfg):
    assert states(F.fatma_estimate(cfg, NOW, None)) == {State.RECOVERY}


def test_estimate_older_than_valid_for(cfg):
    assert states(F.fatma_estimate(cfg, NOW, est(stamp_s=NOW - 0.08))) == {State.LIMITED}


def test_estimate_silence_uses_decision_3(cfg):
    silent = est(received_s=NOW - 0.6, stamp_s=NOW - 0.6)
    assert worst(states(F.fatma_estimate(cfg, NOW, silent))) == State.RECOVERY
    to_stop = replace(cfg, state_silence_state=State.SAFE_STOP)
    assert worst(states(F.fatma_estimate(to_stop, NOW, silent))) == State.SAFE_STOP
    switched_off = replace(cfg, state_silence_enabled=False)
    assert worst(states(F.fatma_estimate(switched_off, NOW, silent))) == State.LIMITED   # only "too old"


@pytest.mark.parametrize("bit", [12, 13, 14, 6])
def test_crash_spin_stall_offtrack_stop_the_car(cfg, bit):
    assert states(F.fatma_estimate(cfg, NOW, est(flags=1 << bit))) == {State.SAFE_STOP}


def test_unknown_bit_numbers_are_ignored(cfg):
    unknown = replace(cfg, crash_bit=None)
    assert F.fatma_estimate(unknown, NOW, est(flags=1 << 12)) == []


def test_other_track(cfg):
    assert states(F.fatma_estimate(cfg, NOW, est(track_ok=False))) == {State.SAFE_STOP}


def test_several_problems_all_reported(cfg):
    r = F.fatma_estimate(cfg, NOW, est(mode=F.MODE_DEGRADED, flags=1 << 12))
    assert states(r) == {State.LIMITED, State.SAFE_STOP}
    assert worst(states(r)) == State.SAFE_STOP


# ---------------------------------------------------------------- Fatma /obstacles/fused
@pytest.mark.parametrize("arrived_ago, status, expected", [
    (0.05, F.OBST_OK, None),
    (0.05, 1, State.LIMITED),        # FROZEN_LOCALIZATION
    (0.5, F.OBST_OK, State.LIMITED),  # late
    (1.5, F.OBST_OK, State.SAFE_STOP)])  # silent
def test_obstacles(cfg, arrived_ago, status, expected):
    r = F.fatma_obstacles(cfg, NOW, F.ObstaclesIn(NOW - arrived_ago, status))
    assert states(r) == ({expected} if expected else set())


def test_obstacles_never_received(cfg):
    assert states(F.fatma_obstacles(cfg, NOW, None)) == {State.SAFE_STOP}


# ---------------------------------------------------------------- Marwan /drive_proposed
@pytest.mark.parametrize("arrived_ago, expected", [(0.01, None), (0.05, State.LIMITED), (0.15, State.RECOVERY)])
def test_mpc_silence(cfg, arrived_ago, expected):
    r = F.marwan_mpc(cfg, NOW, F.CommandIn(NOW - arrived_ago, 0.1, 0.5))
    assert states(r) == ({expected} if expected else set())


@pytest.mark.parametrize("steer, accel", [(0.5, 0.0), (0.0, 2.5), (0.0, -3.5), (math.nan, 0.0)])
def test_mpc_bad_command(cfg, steer, accel):
    assert states(F.marwan_mpc(cfg, NOW, F.CommandIn(NOW - 0.01, steer, accel))) == {State.RECOVERY}


def test_mpc_never_received(cfg):
    assert states(F.marwan_mpc(cfg, NOW, None)) == {State.RECOVERY}


# ---------------------------------------------------------------- Planning T6 / T7
def plan(**changes):
    good = dict(received_s=NOW - 0.05, t6="OK", t6_hard_fail=False, t7="OK")
    return F.PlanningIn(**{**good, **changes})


@pytest.mark.parametrize("changes, expected", [
    ({}, None),
    ({"t7": "TIGHT"}, None),
    ({"t6": "WARN"}, State.LIMITED),
    ({"t7": "STALE"}, State.LIMITED),
    ({"t6": "FAIL"}, State.RECOVERY),
    ({"t6": "FAIL", "t6_hard_fail": True}, State.SAFE_STOP),
    ({"t7": "NO_WAY"}, State.SAFE_STOP),
    ({"received_s": NOW - 0.5}, State.RECOVERY)])
def test_planning(cfg, changes, expected):
    r = F.ehab_planning(cfg, NOW, plan(**changes))
    assert states(r) == ({expected} if expected else set())


# ---------------------------------------------------------------- Fayrouz backup
def test_backup_ignored_while_mpc_drives(cfg):
    assert F.fayrouz_backup(cfg, NOW, None, backup_driving=False) == []


@pytest.mark.parametrize("backup, expected", [
    (F.BackupIn(NOW - 0.05, "DRIVING"), None),
    (F.BackupIn(NOW - 0.05, "CREEPING"), None),
    (F.BackupIn(NOW - 0.05, "STOPPED"), State.SAFE_STOP),
    (F.BackupIn(NOW - 0.5, "DRIVING"), State.SAFE_STOP),
    (None, State.SAFE_STOP)])
def test_backup_while_it_drives(cfg, backup, expected):
    r = F.fayrouz_backup(cfg, NOW, backup, backup_driving=True)
    assert states(r) == ({expected} if expected else set())


# ---------------------------------------------------------------- kill switch
def test_kill_switch():
    assert states(F.kill_switch(True)) == {State.ESTOP}
    assert F.kill_switch(False) == []
