"""力矩抖动滤波 + 显著变化事件检测。

用途:
  电机反馈的 tau 本身有抖动/毛刺，静态持位下也可能有低频摆动。直接逐帧反解
  会把抖动放大成力的抖动。这里做两件事:

  1) 逐关节中值滤波: 最近 N 帧的 tau 分量中值，去掉单帧尖峰，不引入
     一阶低通那样的持续滞后。
  2) 事件检测: 用无外力基线的峰峰值估计每轴噪声 sigma，阈值
         thr_i = max(k * sigma_i, floor)
     当至少 `min_joints` 个轴的 |Δτ_i| > thr_i 时认为"有力矩显著变化"，
     进入事件；全部回落到阈值内并持续 `release` 帧后退出。

  Δτ = tau_filt - tau0 - [G(q) - G0]，即已扣重力变化。
  是否记录/是否参与合力由调用方决定（valid 门、event 门）。
"""
from __future__ import annotations

from collections import deque

import numpy as np

#: 中值滤波窗口帧数（10Hz 下 5 帧 = 0.5s）
FILTER_N = 5
#: 事件阈值 = k * sigma（sigma 由基线峰峰值/4 估计）
EVENT_SIGMA = 4.0
#: 阈值下限 (N·m)，避免小噪声轴阈值过小
EVENT_FLOOR = 0.05
#: 至少几个轴同时超过阈值才认为"显著变化"
EVENT_MIN_JOINTS = 2
#: 所有轴回落后，持续多少帧才退出事件
EVENT_RELEASE = 5
#: 单帧力矩变化超过阈值 1.0 倍才允许进入事件
EVENT_SCORE = 1.0
#: 峰窗口中值默认帧数（10Hz 下 10 帧 = 1s）
PEAK_WINDOW = 10


def peak_window_median(F, score, u=None, k: int = PEAK_WINDOW):
    """以峰帧为锚、向前取 k 帧（含峰帧）做中值。

    峰用沿拉力方向 ``u`` 的投影选择: 解出的 ``F`` 可能是手拉力的反作用力,
    符号与 ``u`` 相反 (实测拉 ``+y`` 时 ``F·u`` 为负)。先取投影中位数确定
    主符号, 再选该侧的极值, 这样反向的松手回弹不会被当成"拉力峰";
    ``score``/``|F|`` 用的是绝对值, 回弹也可能被选中。窗口是单侧的
    （结束于峰帧）, 不会伸进释放下降段; 中值对"被选中的最大帧"不敏感,
    能抵消单帧峰的极值选大偏差。

    F: (N, 3) 力向量序列; score: (N,) 每帧归一化力矩变化;
    u: (3,) 拉力方向, 为 None 时按 score 选峰。
    返回结果 dict（含 ``index``/``lo``/``n`` 等）或 None。
    """
    arr = np.asarray(F, dtype=float)
    if arr.size == 0:
        return None
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    scores = np.asarray(score, dtype=float)
    if u is not None:
        u = np.asarray(u, dtype=float)
        proj = arr @ u
        # F 可能是手拉力的反作用力, 符号与 u 相反; 用投影中位数定主符号,
        # 选该侧的极值, 避免反向回弹被选中。
        s = -1.0 if float(np.median(proj)) < 0.0 else 1.0
        p = int(np.argmax(s * proj))
        if s * proj[p] <= 0.0:  # 投影全在错误一侧: 退回 score 峰
            p = int(np.argmax(scores))
    else:
        p = int(np.argmax(scores))
    lo = max(0, p - max(1, int(k)) + 1)
    win = arr[lo:p + 1]
    med = np.median(win, axis=0)
    mean = win.mean(axis=0)
    std = (win.std(axis=0, ddof=1) if len(win) > 1
           else np.zeros(3, dtype=float))
    fpar = fperp = float("nan")
    if u is not None:
        fpar = float(med @ u)
        fperp = float(np.linalg.norm(med - fpar * u))
    return {
        "F": list(map(float, med)),
        "norm": float(np.linalg.norm(med)),
        "F_mean": list(map(float, mean)),
        "norm_mean": float(np.linalg.norm(mean)),
        "Fpar": fpar,
        "Fperp": fperp,
        "std": list(map(float, std)),
        "n": int(len(win)),
        "peak_score": float(scores[p]),
        "index": p,
        "lo": lo,
    }


class TorqueEventFilter:
    """逐帧更新；返回滤波后的 tau、扣重力后的 Δτ、事件状态。"""

    def __init__(self, tau0, spread, *, n: int = FILTER_N,
                 k: float = EVENT_SIGMA, floor: float = EVENT_FLOOR,
                 min_joints: int = EVENT_MIN_JOINTS,
                 release: int = EVENT_RELEASE,
                 score: float = EVENT_SCORE):
        self.tau0 = np.asarray(tau0, dtype=float).copy()
        spread = np.asarray(spread, dtype=float)
        # 峰峰值 -> 粗 sigma；下限 0.02 N·m
        self.sigma = np.maximum(spread / 4.0, 0.02)
        self.thr = np.maximum(k * self.sigma, floor)
        self.min_joints = int(min_joints)
        self.release_frames = int(release)
        self.score_thr = float(score)
        self.buf = deque([self.tau0.copy() for _ in range(max(1, int(n)))],
                         maxlen=max(1, int(n)))
        self.in_event = False
        self.release_count = 0

    def update(self, tau, g_delta):
        """tau: 原始反馈; g_delta: G(q)-G0。返回 (tau_f, dtau, event, n_above, score)。"""
        tau = np.asarray(tau, dtype=float)
        self.buf.append(tau)
        tau_f = np.median(np.asarray(self.buf, dtype=float), axis=0)
        d = tau_f - self.tau0 - np.asarray(g_delta, dtype=float)
        above = np.abs(d) > self.thr
        n_above = int(np.count_nonzero(above))
        score = float(np.max(np.abs(d) / self.thr)) if self.thr.size else 0.0

        if self.in_event:
            if n_above == 0:
                self.release_count += 1
                if self.release_count >= self.release_frames:
                    self.in_event = False
            else:
                self.release_count = 0
        else:
            if n_above >= self.min_joints and score >= self.score_thr:
                self.in_event = True
                self.release_count = 0
        return tau_f, d, self.in_event, n_above, score

    @property
    def thresholds(self):
        return self.thr.copy()
