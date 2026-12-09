"""Loads config/supervisor.yaml into one Config object, and refuses bad values.

Plain Python, no ROS.  Every number the supervisor uses comes from here, so
changing a decision = changing one line in the yaml, never the code.
"""
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Optional

import yaml

from apex_supervisor.states import State

# The yaml inside this repo (used by the tests and when running from the source folder).
DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config" / "supervisor.yaml"


@dataclass(frozen=True)
class Config:
    """One field per yaml key. No defaults on purpose: the yaml is the only source."""
    # loop
    rate_hz: float
    # the 4 rules
    clean_time_s: float
    limited_max_s: float
    # Fatma: /state_estimate
    state_silence_enabled: bool
    state_silence_s: float
    state_silence_state: State
    crash_bit: Optional[int]
    spin_bit: Optional[int]
    stall_bit: Optional[int]
    off_track_bit: Optional[int]
    # Fatma: /obstacles/fused
    obstacles_limited_s: float
    obstacles_silence_s: float
    # Marwan: /drive_proposed
    mpc_limited_s: float
    mpc_recovery_s: float
    max_steer_rad: float
    min_accel_mps2: float
    max_accel_mps2: float
    # Planning
    reference_silence_s: float
    limited_speed_cap_mps: float
    limited_wall_margin_m: float
    # Fayrouz: backup node
    backup_silence_s: float
    # return to the MPC
    return_ok_time_s: float
    return_max_ey_m: float
    return_max_epsi_rad: float
    return_min_speed_mps: float
    # SAFE_STOP -> STOPPED
    standstill_speed_mps: float
    standstill_time_s: float
    # who brakes
    stop_by: str
    brake_decel_mps2: float


def load_config(path=DEFAULT_PATH):
    """Read the yaml, check it, return a Config. Raises ValueError on any problem."""
    with open(path, encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    # 1. Same keys as the Config fields: nothing missing, nothing misspelled.
    expected = {f.name for f in fields(Config)}
    missing = expected - raw.keys()
    unknown = raw.keys() - expected
    if missing or unknown:
        raise ValueError(f"supervisor.yaml: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}")

    # 2. Text -> State (the yaml says "RECOVERY", the code wants State.RECOVERY).
    raw["state_silence_state"] = State[raw["state_silence_state"]]

    cfg = Config(**raw)
    _check(cfg)
    return cfg


def _check(cfg):
    """Refuse values that cannot be right, so a typo never reaches the car."""
    problems = []

    # every time and rate must be positive
    for f in fields(Config):
        if f.name.endswith(("_s", "_hz")) and not getattr(cfg, f.name) > 0:
            problems.append(f"{f.name} must be > 0")

    # the two-step limits must be in the right order
    if not cfg.mpc_limited_s < cfg.mpc_recovery_s:
        problems.append("mpc_limited_s must be smaller than mpc_recovery_s")
    if not cfg.obstacles_limited_s < cfg.obstacles_silence_s:
        problems.append("obstacles_limited_s must be smaller than obstacles_silence_s")
    if not cfg.min_accel_mps2 < 0 < cfg.max_accel_mps2:
        problems.append("need min_accel_mps2 < 0 < max_accel_mps2")

    # the choices
    if cfg.state_silence_state not in (State.RECOVERY, State.SAFE_STOP):
        problems.append("state_silence_state must be RECOVERY or SAFE_STOP")
    if cfg.stop_by not in ("supervisor", "controller"):
        problems.append("stop_by must be 'supervisor' or 'controller'")

    # Fatma's bits: unknown (null) for now, else 0..15 (flags is uint16) and all different
    bits = [b for b in (cfg.crash_bit, cfg.spin_bit, cfg.stall_bit, cfg.off_track_bit) if b is not None]
    if any(not 0 <= b <= 15 for b in bits) or len(bits) != len(set(bits)):
        problems.append("crash_bit / spin_bit / stall_bit / off_track_bit must be null or different numbers 0..15")

    if problems:
        raise ValueError("supervisor.yaml: " + "; ".join(problems))
