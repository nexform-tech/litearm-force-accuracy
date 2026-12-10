"""Tests for torque filtering and event detection."""

import numpy as np

from litearm_force_accuracy.force_filter import TorqueEventFilter


def _feed(filt, tau, n):
    out = None
    for _ in range(n):
        out = filt.update(tau, np.zeros_like(tau))
    return out


def test_single_frame_spike_is_ignored() -> None:
    filt = TorqueEventFilter(np.zeros(7), np.full(7, 0.2))
    _feed(filt, np.zeros(7), 10)
    tau = np.zeros(7)
    tau[1] = tau[3] = 1.0
    _tau_f, _d, event, n_above, _score = filt.update(tau, np.zeros(7))
    assert not event
    assert n_above == 0


def test_sustained_step_enters_and_releases_event() -> None:
    filt = TorqueEventFilter(np.zeros(7), np.full(7, 0.2))
    step = np.zeros(7)
    step[1] = step[3] = 1.0
    tau_f, d, event, n_above, score = _feed(filt, step, 8)
    assert event
    assert n_above == 2
    assert score >= 1.0
    assert np.allclose(d, tau_f)  # baseline and gravity delta are zero

    _tau_f, _d, event, n_above, _score = _feed(filt, np.zeros(7), 12)
    assert not event
    assert n_above == 0
