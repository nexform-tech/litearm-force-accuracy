"""机械臂状态快照对比（纯函数，不依赖 SDK / GUI）。

用于回答一个重复性问题: 同样的拉力和方向, 为什么两次解出的力不同?
如果两次测试的**起点姿态 / 残余力矩 / 温度**已经不同, 结果差异可能来自
机械臂本身, 而不是滤波或解算。这里只做差值统计和漂移判定, 不做补偿。
"""
from __future__ import annotations

#: 起点姿态漂移告警阈值 (rad)。关节重复定位通常远小于它。
STATE_POSE_TOL = 0.01
#: 起点/复位残余力矩漂移告警阈值 (N·m)。
STATE_TAU_TOL = 0.10
#: 电机/线圈温度漂移告警阈值 (°C)。
STATE_TEMP_TOL = 5.0


def _diff(a, b):
    """逐元素差 b-a; 长度不一致时返回空列表和 NaN。"""
    a = list(a or [])
    b = list(b or [])
    if not a or len(a) != len(b):
        return [], float("nan")
    d = [float(y) - float(x) for x, y in zip(a, b)]
    return d, max((abs(v) for v in d), default=0.0)


def _max_finite(*vals):
    vals = [v for v in vals if v == v]      # 去掉 NaN
    return max(vals) if vals else float("nan")


def state_delta(a, b):
    """比较两个状态快照, 返回逐轴差值和漂移判定。

    快照字段至少包括 ``q`` / ``tau``; 可选 ``t_mos`` / ``t_coil`` /
    ``mode_name`` / ``enabled`` / ``faulted`` / ``err`` / ``t``。
    """
    dq, mdq = _diff(a.get("q"), b.get("q"))
    dtau, mdtau = _diff(a.get("tau"), b.get("tau"))
    dtm, mdtm = _diff(a.get("t_mos"), b.get("t_mos"))
    dtc, mdtc = _diff(a.get("t_coil"), b.get("t_coil"))
    mdt = _max_finite(mdtm, mdtc)
    drifted = ((mdq == mdq and mdq > STATE_POSE_TOL)
               or (mdtau == mdtau and mdtau > STATE_TAU_TOL)
               or (mdt == mdt and mdt > STATE_TEMP_TOL))
    ta, tb = a.get("t"), b.get("t")
    elapsed = (float(tb) - float(ta)
               if ta is not None and tb is not None else None)
    return {
        "dq_rad": dq,
        "max_dq_rad": mdq,
        "dtau_nm": dtau,
        "max_dtau_nm": mdtau,
        "dt_mos_c": dtm,
        "max_dt_mos_c": mdtm,
        "dt_coil_c": dtc,
        "max_dt_coil_c": mdtc,
        "max_dt_c": mdt,
        "elapsed_s": elapsed,
        "mode_changed": a.get("mode_name") != b.get("mode_name"),
        "enabled_changed": bool(a.get("enabled")) != bool(b.get("enabled")),
        "faulted_changed": bool(a.get("faulted")) != bool(b.get("faulted")),
        "err_changed": list(a.get("err") or []) != list(b.get("err") or []),
        "drifted": bool(drifted),
    }
