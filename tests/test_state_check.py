"""Tests for arm state snapshot comparison."""

from litearm_force_accuracy.state_check import state_delta


def _snap(**kw):
    base = {"q": [0.1] * 7, "tau": [1.0] * 7,
            "t_mos": [40.0] * 7, "t_coil": [45.0] * 7,
            "mode_name": "POSITION", "enabled": True, "faulted": False,
            "err": [0] * 7, "t": 1.0}
    base.update(kw)
    return base


def test_identical_snapshots_have_no_drift() -> None:
    d = state_delta(_snap(), _snap())
    assert d["max_dq_rad"] == 0.0
    assert d["max_dtau_nm"] == 0.0
    assert d["max_dt_c"] == 0.0
    assert not d["drifted"]
    assert not d["mode_changed"]


def test_pose_drift_is_flagged() -> None:
    b = _snap(q=[0.1] * 6 + [0.13])
    d = state_delta(_snap(), b)
    assert abs(d["max_dq_rad"] - 0.03) < 1e-12
    assert d["drifted"]


def test_torque_drift_is_flagged() -> None:
    b = _snap(tau=[1.0] * 6 + [1.2])
    d = state_delta(_snap(), b)
    assert abs(d["max_dtau_nm"] - 0.2) < 1e-12
    assert d["drifted"]


def test_temperature_drift_is_flagged() -> None:
    b = _snap(t_mos=[40.0] * 6 + [47.0])
    d = state_delta(_snap(), b)
    assert abs(d["max_dt_c"] - 7.0) < 1e-12
    assert d["drifted"]


def test_mode_and_error_changes() -> None:
    b = _snap(mode_name="CART", err=[0] * 6 + [3])
    d = state_delta(_snap(), b)
    assert d["mode_changed"]
    assert d["err_changed"]


def test_missing_or_mismatched_arrays_do_not_crash() -> None:
    d = state_delta(_snap(q=[0.1] * 7), _snap(q=[0.1] * 3))
    assert d["dq_rad"] == []
    assert d["max_dq_rad"] != d["max_dq_rad"]   # NaN
    assert not d["drifted"]


def test_elapsed_time() -> None:
    d = state_delta(_snap(t=2.0), _snap(t=5.5))
    assert abs(d["elapsed_s"] - 3.5) < 1e-12
