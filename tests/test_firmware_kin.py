"""Tests for the vendored firmware kinematics helper."""

import numpy as np
import pytest

from litearm_force_accuracy import firmware_kin


def test_vendored_kin_builds_and_returns_jacobian() -> None:
    try:
        jac = firmware_kin.jacobian_flange([0.0] * 7)
    except RuntimeError as exc:
        if "gcc" in str(exc).lower():
            pytest.skip(f"gcc unavailable: {exc}")
        raise
    assert jac.shape == (6, 7)
    assert np.all(np.isfinite(jac))
    assert np.linalg.norm(jac[:3]) > 0.1


def test_tool_offset_changes_linear_jacobian() -> None:
    try:
        flange = firmware_kin.jacobian_flange([0.0] * 7)
        tool = firmware_kin.jacobian_tool([0.0] * 7, (0.05, 0.0, 0.0))
    except RuntimeError as exc:
        if "gcc" in str(exc).lower():
            pytest.skip(f"gcc unavailable: {exc}")
        raise
    assert tool.shape == flange.shape
    assert not np.allclose(tool[:3], flange[:3])
    assert np.allclose(tool[3:], flange[3:])
