"""Tests for peak-anchored median window result mode."""

import numpy as np

from litearm_force_accuracy.force_filter import peak_window_median


def _run(records, u=(0.0, 1.0, 0.0), k=10):
    return peak_window_median(
        [r["F"] for r in records], [r["score"] for r in records],
        np.asarray(u, dtype=float), k=k)


def _rec(t, fx, fy, fz, score=1.0):
    return {"t": float(t), "F": np.array([fx, fy, fz], dtype=float),
            "score": float(score)}


def test_window_ignores_release_drop() -> None:
    # 平台: t=0..2.9s, 在 t=2.0s 有一个小噪声峰; 之后是释放下降段
    recs = []
    for i in range(30):
        fy = 10.5 if i == 20 else 10.0
        recs.append(_rec(i * 0.1, 0.0, fy, 0.0))
    recs += [_rec((30 + i) * 0.1, 0.0, 10.0 - 2.0 * i, 0.0)
             for i in range(8)]
    res = _run(recs)
    assert res is not None
    assert res["n"] == 10
    assert abs(res["norm"] - 10.0) < 1e-9
    p, lo = res["index"], res["lo"]
    assert p == 20 and lo == 11
    # 窗口结束于平台内的峰帧, 没有伸进 t>=3.0s 的释放段
    assert recs[lo]["t"] == 1.1
    assert recs[p]["t"] == 2.0


def test_signed_projection_skips_release_rebound() -> None:
    # 正拉力 +y 10N, 松手回弹是 -y 的更大尖峰; |F| 峰会被回弹骗到
    recs = []
    for i in range(20):
        fy = 10.5 if i == 15 else 10.0
        recs.append(_rec(i * 0.1, 0.0, fy, 0.0))
    recs += [_rec((20 + i) * 0.1, 0.0, -30.0, 0.0) for i in range(5)]
    res = _run(recs)
    assert res is not None
    assert abs(res["norm"] - 10.0) < 1e-9
    assert res["index"] == 15
    assert recs[res["index"]]["t"] < 2.0


def test_negative_pull_sign_skips_positive_rebound() -> None:
    # 实测解出的 F 是手拉力的反作用力: 拉 +y 时 F_y 为负。
    # 松手回弹是 +y 的正向尖峰, 不应被选为峰。
    recs = []
    for i in range(20):
        fy = -10.5 if i == 15 else -10.0
        recs.append(_rec(i * 0.1, 0.0, fy, 0.0))
    recs += [_rec((20 + i) * 0.1, 0.0, 30.0, 0.0) for i in range(5)]
    res = _run(recs)
    assert res is not None
    assert res["index"] == 15
    assert abs(res["F"][1] + 10.0) < 1e-9
    assert abs(res["norm"] - 10.0) < 1e-9


def test_short_window_when_peak_near_start() -> None:
    recs = [_rec(0.0, 0.0, 1.0, 0.0),
            _rec(0.1, 0.0, 2.0, 0.0),
            _rec(0.2, 0.0, 10.0, 0.0),
            _rec(0.3, 0.0, 5.0, 0.0)]
    res = _run(recs)
    assert res is not None
    assert res["n"] == 3          # 峰前没有 10 帧, 窗口截断
    assert res["lo"] == 0
    assert res["index"] == 2


def test_fallback_to_score_when_projection_is_zero() -> None:
    # 拉力与所选方向垂直: 投影全为 0, 退回 score 峰
    recs = [_rec(0.0, 5.0, 0.0, 0.0, score=2.0),
            _rec(0.1, 9.0, 0.0, 0.0, score=9.0),
            _rec(0.2, 5.0, 0.0, 0.0, score=2.0)]
    res = _run(recs)
    assert res is not None
    assert res["peak_score"] == 9.0
    assert res["index"] == 1
    assert abs(res["F"][0] - 7.0) < 1e-9  # 中值窗口: [5, 9] -> 7


def test_no_event_log_returns_none() -> None:
    assert peak_window_median([], []) is None
