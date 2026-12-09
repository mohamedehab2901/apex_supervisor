"""Step 2 tests: the real yaml loads, and bad yaml files are refused."""
import pytest
import yaml

from apex_supervisor.config import DEFAULT_PATH, load_config
from apex_supervisor.states import State


def write_changed_yaml(tmp_path, **changes):
    """Copy the real yaml with some keys changed (value None in changes = delete the key)."""
    raw = yaml.safe_load(DEFAULT_PATH.read_text(encoding="utf-8"))
    for key, value in changes.items():
        if value is None:
            raw.pop(key)
        else:
            raw[key] = value
    path = tmp_path / "supervisor.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    return path


def test_real_yaml_loads_with_the_starting_values():
    cfg = load_config()
    assert cfg.rate_hz == 50
    # decision 1
    assert (cfg.mpc_limited_s, cfg.mpc_recovery_s) == (0.030, 0.100)
    # decision 2
    assert (cfg.limited_speed_cap_mps, cfg.limited_wall_margin_m) == (2.0, 0.35)
    # decision 3
    assert cfg.state_silence_enabled is True
    assert cfg.state_silence_s == 0.5
    assert cfg.state_silence_state == State.RECOVERY
    # decision 4
    assert cfg.stop_by == "supervisor"
    # Fatma's bits are not known yet
    assert cfg.crash_bit is None and cfg.spin_bit is None and cfg.stall_bit is None
    assert cfg.off_track_bit == 6            # from her StateEstimate.msg


def test_missing_key_is_refused(tmp_path):
    with pytest.raises(ValueError, match="missing keys"):
        load_config(write_changed_yaml(tmp_path, rate_hz=None))


def test_misspelled_key_is_refused(tmp_path):
    with pytest.raises(ValueError, match="unknown keys"):
        load_config(write_changed_yaml(tmp_path, mpc_recovery_ss=0.1))


def test_bad_stop_by_is_refused(tmp_path):
    with pytest.raises(ValueError, match="stop_by"):
        load_config(write_changed_yaml(tmp_path, stop_by="marwan"))


def test_mpc_limits_in_wrong_order_are_refused(tmp_path):
    with pytest.raises(ValueError, match="mpc_limited_s"):
        load_config(write_changed_yaml(tmp_path, mpc_limited_s=0.2))


def test_negative_time_is_refused(tmp_path):
    with pytest.raises(ValueError, match="clean_time_s"):
        load_config(write_changed_yaml(tmp_path, clean_time_s=-1.0))


def test_silence_state_must_be_recovery_or_safe_stop(tmp_path):
    with pytest.raises(ValueError, match="state_silence_state"):
        load_config(write_changed_yaml(tmp_path, state_silence_state="LIMITED"))


def test_same_bit_twice_is_refused(tmp_path):
    with pytest.raises(ValueError, match="crash_bit"):
        load_config(write_changed_yaml(tmp_path, crash_bit=12, spin_bit=12))


def test_bits_can_be_set(tmp_path):
    cfg = load_config(write_changed_yaml(tmp_path, crash_bit=12, spin_bit=13, stall_bit=14))
    assert (cfg.crash_bit, cfg.spin_bit, cfg.stall_bit) == (12, 13, 14)


def test_bit_above_15_is_refused(tmp_path):            # flags is uint16
    with pytest.raises(ValueError, match="0..15"):
        load_config(write_changed_yaml(tmp_path, crash_bit=16))
