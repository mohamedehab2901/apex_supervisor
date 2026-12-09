"""Step ① of every tick: each team's flags -> the states they ask for.

Plain Python, no ROS.  node.py (step 6) copies the fields we need from each ROS
message into the small "In" classes below, together with the time the message
ARRIVED (received_s, on the supervisor's own clock).  None = never received yet.

Each function returns a list of Requests: one per problem found.
An empty list = this source is fine.  worst() in states.py then picks the worst one.
"""
import math
from dataclasses import dataclass
from typing import NamedTuple, Optional

from apex_supervisor.states import State

# Fatma's /state_estimate mode (contract)
MODE_INIT, MODE_OK, MODE_DEGRADED, MODE_LOST = 0, 1, 2, 3
# Fatma's /obstacles/fused status (contract)
OBST_OK = 0


class Request(NamedTuple):
    """One flag's verdict: the state it asks for, and why (for the log)."""
    state: State
    reason: str


# ---------------------------------------------------------------- inputs
@dataclass(frozen=True)
class EstimateIn:
    """The parts of Fatma's /state_estimate the flags need."""
    received_s: float      # when it arrived (supervisor clock)
    stamp_s: float         # when it was measured (message stamp, same clock)
    valid_for_s: float     # her valid_for_ms / 1000
    mode: int              # MODE_INIT / OK / DEGRADED / LOST
    flags: int             # her bitmask (CRASH, SPIN, STALL, OFF_TRACK, ...)
    track_ok: bool         # her track_hash == our track_hash (node.py compares)


@dataclass(frozen=True)
class ObstaclesIn:
    """The parts of Fatma's /obstacles/fused the flags need."""
    received_s: float
    status: int            # OBST_OK / FROZEN_LOCALIZATION / FROZEN_SCAN / RESET


@dataclass(frozen=True)
class CommandIn:
    """A controller's last command: the MPC's (/drive_proposed) or the backup's (/apex/backup/drive)."""
    received_s: float
    steer_rad: float
    accel_mps2: float


@dataclass(frozen=True)
class PlanningIn:
    """Planning's T6 / T7 result (published by the planning node, step 10)."""
    received_s: float
    t6: str                # "OK" / "WARN" / "FAIL"
    t6_hard_fail: bool     # FAIL because of track mismatch, NaN, or the body reaching the wall
    t7: str                # "OK" / "TIGHT" / "INCOMPLETE" / "STALE" / "NO_WAY"


@dataclass(frozen=True)
class BackupIn:
    """Fayrouz's backup node: when its last command arrived, and its status."""
    received_s: float
    status: str            # "DRIVING" / "CREEPING" / "STOPPED"


# ---------------------------------------------------------------- helper
def age(now, msg):
    """Seconds since the message arrived; infinite if it never arrived."""
    return math.inf if msg is None else now - msg.received_s


def bit_set(flags, bit):
    """True if this bit is 1. A bit number we don't know yet (None) is never set."""
    return bit is not None and bool(flags >> bit & 1)


# ---------------------------------------------------------------- one function per source
def fatma_estimate(cfg, now, est: Optional[EstimateIn]):
    if est is None:
        return [Request(State.RECOVERY, "no /state_estimate received yet")]
    out = []

    # silence: decision 3 (on/off, how long, which state)
    if cfg.state_silence_enabled and age(now, est) > cfg.state_silence_s:
        out.append(Request(cfg.state_silence_state, f"/state_estimate silent {age(now, est):.2f} s"))

    # too old to use: measured more than valid_for ago
    if now > est.stamp_s + est.valid_for_s:
        out.append(Request(State.LIMITED, "/state_estimate older than valid_for"))

    # her mode
    if est.mode == MODE_DEGRADED:
        out.append(Request(State.LIMITED, "estimator DEGRADED"))
    elif est.mode == MODE_LOST:
        out.append(Request(State.RECOVERY, "estimator LOST"))
    elif est.mode == MODE_INIT:
        out.append(Request(State.RECOVERY, "estimator INIT (not ready)"))

    # dangerous events: each one -> SAFE_STOP
    if not est.track_ok:
        out.append(Request(State.SAFE_STOP, "track_hash differs from ours"))
    for bit, name in ((cfg.crash_bit, "CRASH"), (cfg.spin_bit, "SPIN"),
                      (cfg.stall_bit, "STALL"), (cfg.off_track_bit, "OFF_TRACK")):
        if bit_set(est.flags, bit):
            out.append(Request(State.SAFE_STOP, f"estimator flag {name}"))
    return out


def fatma_obstacles(cfg, now, obs: Optional[ObstaclesIn]):
    a = age(now, obs)
    if a > cfg.obstacles_silence_s:
        return [Request(State.SAFE_STOP, f"/obstacles/fused silent {a:.2f} s")]
    if a > cfg.obstacles_limited_s:
        return [Request(State.LIMITED, f"/obstacles/fused late {a:.2f} s")]
    if obs.status != OBST_OK:
        return [Request(State.LIMITED, f"obstacle list not updated (status {obs.status})")]
    return []


def marwan_mpc(cfg, now, cmd: Optional[CommandIn]):
    a = age(now, cmd)
    if a > cfg.mpc_recovery_s:
        return [Request(State.RECOVERY, f"MPC silent {a * 1000:.0f} ms")]
    out = []
    if a > cfg.mpc_limited_s:
        out.append(Request(State.LIMITED, f"MPC late {a * 1000:.0f} ms"))
    # a bad command is as useless as no command
    ok = (math.isfinite(cmd.steer_rad) and math.isfinite(cmd.accel_mps2)
          and abs(cmd.steer_rad) <= cfg.max_steer_rad
          and cfg.min_accel_mps2 <= cmd.accel_mps2 <= cfg.max_accel_mps2)
    if not ok:
        out.append(Request(State.RECOVERY, f"MPC command out of bounds "
                                           f"(steer {cmd.steer_rad}, accel {cmd.accel_mps2})"))
    return out


def ehab_planning(cfg, now, plan: Optional[PlanningIn]):
    a = age(now, plan)
    if a > cfg.reference_silence_s:
        return [Request(State.RECOVERY, f"planning silent {a:.2f} s")]
    out = []
    if plan.t6 == "FAIL":
        out.append(Request(State.SAFE_STOP if plan.t6_hard_fail else State.RECOVERY, "T6 FAIL"))
    elif plan.t6 == "WARN":
        out.append(Request(State.LIMITED, "T6 WARN"))
    if plan.t7 == "NO_WAY":
        out.append(Request(State.SAFE_STOP, "T7 no way past the obstacles"))   # ? agreement 10
    elif plan.t7 in ("INCOMPLETE", "STALE"):
        out.append(Request(State.LIMITED, f"T7 cone list {plan.t7}"))
    return out


def fayrouz_backup(cfg, now, backup: Optional[BackupIn], backup_driving: bool):
    """backup_driving: True while the supervisor lets the backup drive (state RECOVERY).
    The backup only matters then; while the MPC drives its status is ignored."""
    if not backup_driving:
        return []
    a = age(now, backup)
    if a > cfg.backup_silence_s:
        return [Request(State.SAFE_STOP, f"backup silent {a:.2f} s while it should drive")]
    if backup.status == "STOPPED":
        return [Request(State.SAFE_STOP, "backup STOPPED (blocked)")]
    return []


def kill_switch(pressed: bool):
    return [Request(State.ESTOP, "kill switch pressed")] if pressed else []
