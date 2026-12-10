#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""末端力测试操作界面 (Tkinter) —— 点击“开始测试”自动采基线并连续记录。

不做的事:
  * 不替你读拉力计。拉力计读数在界面右侧输入, 点“记录读数”后, 之后每个
    采样行都会带上这个值; 若你的拉力计有串口协议, 再加一个采集线程即可。
  * 不把“拖动过程”当静态。|dq| > 0.05 rad/s 或力矩饱和的帧会标 valid=0,
    仍然写进 CSV, 但 F 值只能当动态参考。

运行 (不用 pinocchio; 用随包固件 kin.c 编的 ctypes 库):
    litearm-force-gui
    python -m litearm_force_accuracy.gui
"""
from __future__ import annotations

import csv
import json
import math
import os
import queue
import re
import sys
import threading
import time
import traceback
import types
from datetime import datetime

import tkinter as tk
import tkinter.font as tkfont
from tkinter import filedialog, messagebox, simpledialog, ttk
from tkinter.scrolledtext import ScrolledText

try:
    import numpy as np
except ImportError:                     # pragma: no cover
    raise SystemExit("需要 numpy: pip install numpy") from None

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

try:
    from . import cli as core
    from . import csv_paths
    from .force_filter import (PEAK_WINDOW, TorqueEventFilter,
                               peak_window_median)
    from .state_check import state_delta
except ImportError:                     # 直接 python gui.py 时
    import cli as core                  # type: ignore
    import csv_paths                    # type: ignore
    from force_filter import (PEAK_WINDOW, TorqueEventFilter,  # type: ignore
                              peak_window_median)
    from state_check import state_delta  # type: ignore

import litearm as pa                   # noqa: E402

DQ_TOL = 0.05
#: 自动合力取最近多少个事件帧的均值（10Hz 采样 ≈ 2s 稳态窗口）
RESULT_WINDOW = 20
#: 事件结束后, 连续多少个静止有效帧才采"拉动后复位状态"
POST_SETTLE_FRAMES = 10
#: 采复位状态时更严的速度门 (rad/s): 比记录有效门 DQ_TOL 更接近真静止
STATE_DQ_TOL = 0.02

#: GUI 位姿预设: 只填“目标姿态”和“方向”, 不自动移动。q 顺序 J1..J7 (rad)。
#: 度量按 10 N 标称力估算; sigma_par 越小、摩擦等效越小越好。
POSE_PRESETS = (
    {
        "name": "推荐: 前伸下拉 (-z)",
        "q": (0.0, 0.524, 0.0, -1.222, 0.0, 0.0, 0.0),
        "direction": "-z",
        "note": "10N: n=3, σ_par≈0.11N, 摩擦等效≈1.8N, "
                "TCP≈(0,0.53,0.35)m; 需竖直向下拉",
    },
    {
        "name": "推荐: 侧向低摩擦 (±x)",
        "q": (1.571, -1.571, 0.0, -1.658, 0.0, 0.0, 0.0),
        "direction": "+x",
        "note": "10N: n=3, σ_par≈0.14N, 摩擦等效≈1.6N, "
                "TCP≈(0.31,0,0.52)m; 侧面空间, 注意碰撞",
    },
    {
        "name": "最小改动: 当前姿态侧拉 (±x)",
        "q": (0.0, 0.0, 0.0, -1.532, 0.0, 0.0, 0.0),
        "direction": "+x",
        "note": "10N: n=3, σ_par≈0.09N, 摩擦等效≈2.9N, "
                "TCP≈(0,0.39,0.48)m; 只把拉力改到 ±x",
    },
    {
        "name": "基座转90°拉+y",
        "q": (1.571, 0.0, 0.0, -1.532, 0.0, 0.0, 0.0),
        "direction": "+y",
        "note": "10N: n=3, σ_par≈0.09N, TCP≈(∓0.39,0,0.48)m; "
                "拉力机固定 +y 时用",
    },
    {
        "name": "动J2拉+y (次选)",
        "q": (0.0, -0.524, 0.0, -1.532, 0.0, 0.0, 0.0),
        "direction": "+y",
        "note": "10N: n=3, σ_par≈0.15N, 摩擦等效≈5.2N, "
                "TCP≈(0,0.16,0.63)m; 方向和基座都不能改时用",
    },
)


def _fmt_state(label, snap):
    if not snap:
        return f"{label}: -"
    q = ",".join(f"{float(v):+.3f}" for v in snap.get("q") or [])
    tau = ",".join(f"{float(v):+.2f}" for v in snap.get("tau") or [])
    temps = [float(v) for v in
             list(snap.get("t_mos") or []) + list(snap.get("t_coil") or [])]
    tmax = max(temps) if temps else float("nan")
    return (f"{label}: mode={snap.get('mode_name') or '?'}, "
            f"q=[{q}], τ=[{tau}], Tmax={tmax:.1f}°C")


def _fmt_state_delta(label, d):
    if not d:
        return f"{label}: -"
    mark = "⚠" if d.get("drifted") else "✓"
    extra = []
    if d.get("mode_changed"):
        extra.append("mode变了")
    if d.get("enabled_changed"):
        extra.append("使能状态变了")
    if d.get("faulted_changed"):
        extra.append("故障状态变了")
    if d.get("err_changed"):
        extra.append("err变了")
    tail = ("  " + ", ".join(extra)) if extra else ""
    return (f"{label}: max|Δq|={d['max_dq_rad']:.4f} rad, "
            f"max|Δτ|={d['max_dtau_nm']:.3f} N·m, "
            f"ΔTmax={d['max_dt_c']:.1f}°C {mark}{tail}")


def _default_data_dir() -> str:
    """开发/editable 安装用仓库 data/；普通安装用用户数据目录。"""
    package = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(package))
    if (os.path.isfile(os.path.join(repo, "pyproject.toml"))
            and os.access(repo, os.W_OK)):
        return os.path.join(repo, "data")
    base = os.environ.get("XDG_DATA_HOME") or os.path.join(
        os.path.expanduser("~"), ".local", "share")
    return os.path.join(base, "litearm-force-accuracy")


DATA_DIR = os.environ.get("LITEARM_FORCE_DATA") or _default_data_dir()
LOG_PATH = os.path.join(DATA_DIR, "gui.log")
HISTORY_PATH = os.path.join(DATA_DIR, "force_history.json")


# ---------------------------------------------------------------- worker

class ForceWorker(threading.Thread):
    """串口/解算全部放这个线程; GUI 只通过 queue 通信。"""

    def __init__(self, ui_q: queue.Queue):
        super().__init__(daemon=True)
        self.ui_q = ui_q
        self.cmd_q: queue.Queue = queue.Queue()
        self.arm = None
        self.gauge_lock = threading.Lock()
        self.gauge_value = ""
        self.recording = False
        self._running = True
        self._csv_f = None
        self._csv_w = None
        self._csv_path = ""
        self._meta = {}
        self._event_F = []
        self._event_log = []
        self._event_total = 0
        self._peak = None
        self._peak_written = False
        self._u = None
        self._prev_event = False
        self._want_disconnect = False
        self._pre_state = None
        self._post_state = None
        self._prev_pre_state = None
        self._settle_states = []
        self._had_event = False
        self._last_json_path = ""
        self._dyn_peak = None
        self._invalid_event_frames = 0

    # ---- 小工具 ----
    def _post(self, kind: str, **payload):
        self.ui_q.put((kind, payload))

    def submit(self, cmd: str, **kwargs):
        self.cmd_q.put((cmd, kwargs))

    def _set_busy(self, busy: bool, text: str = ""):
        self._post("busy", busy=busy, text=text)

    def _status(self, text: str):
        self._post("status", text=text)

    def _error(self, text: str, tb: str = ""):
        self._post("error", text=text, traceback=tb)

    def _gauge(self) -> str:
        with self.gauge_lock:
            return self.gauge_value

    @staticmethod
    def _parse_number(text):
        match = re.search(r"[-+]?\d+(?:\.\d+)?", str(text or ""))
        return float(match.group()) if match else None

    # ---- 线程主循环 ----
    def run(self):
        while self._running:
            try:
                cmd, kw = self.cmd_q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                if cmd == "connect":
                    self._connect(kw.get("port"))
                elif cmd == "enable":
                    self._enable()
                elif cmd == "home":
                    self._home()
                elif cmd == "move_pose":
                    self._move_pose(kw.get("pose"))
                elif cmd == "read_pose":
                    self._read_pose()
                elif cmd == "joint_info":
                    self._joint_info()
                elif cmd == "snapshot":
                    self._snapshot_cmd()
                elif cmd == "start":
                    self._start(kw)
                elif cmd == "stop":
                    self.recording = False
                elif cmd == "gauge":
                    with self.gauge_lock:
                        self.gauge_value = str(kw.get("value", ""))
                    self._post("gauge_saved", value=self.gauge_value)
                elif cmd == "disable":
                    self._disable()
                elif cmd == "disconnect":
                    self._disconnect()
                elif cmd == "quit":
                    self.recording = False
                    self._finish_recording()
                    self._close()
                    self._running = False
            except (Exception, SystemExit) as exc:  # noqa: BLE001
                self.recording = False
                self._finish_recording()
                self._post("recording", active=False)
                self._set_busy(False)
                self._error(f"{type(exc).__name__}: {exc}",
                            traceback.format_exc())

    # ---- 连接/使能 ----
    def _connect(self, port):
        self._set_busy(True, "连接中……")
        try:
            if self.arm is not None:
                self._close()
            self.arm = pa.Arm(port=port or None).connect()
            self._prev_pre_state = None      # 跨会话不比较起点
            self._pre_state = None
            self._post_state = None
            st = self.arm.get_state(refresh=True).value
            self._post("connected", firmware=self.arm.firmware,
                       n=self.arm.n, mode=st.mode_name if st else "?",
                       enabled=bool(st.enabled) if st else False)
            self._status(f"已连接 {self.arm.firmware}")
        finally:
            self._set_busy(False)

    def _enable(self):
        if self.arm is None:
            raise RuntimeError("先连接")
        self._set_busy(True, "使能中……")
        try:
            st = self.arm.get_state(refresh=True).value
            if st is not None and st.faulted:
                raise pa.MotorFaultError(f"已有故障: {st.fault_detail}")
            if st is None or not st.enabled:
                self.arm.enable()
                core._wait_enabled(self.arm)
            self._post("enabled", enabled=True)
            self._status("已使能持位")
        finally:
            self._set_busy(False)

    def _home(self):
        if self.arm is None:
            raise RuntimeError("先连接")
        self._set_busy(True, "回零中……")
        try:
            self.arm.home()
            time.sleep(1.0)
            st = self.arm.get_state(refresh=True).value
            self._post("enabled", enabled=bool(st.enabled) if st else False)
            self._status("回零完成, 已进入持位")
        finally:
            self._set_busy(False)

    def _move_pose(self, pose):
        if self.arm is None:
            raise RuntimeError("先连接")
        self._set_busy(True, "移动到姿态……")
        try:
            st = self.arm.get_state(refresh=True).value
            if st is not None and st.faulted:
                raise pa.MotorFaultError(f"已有故障: {st.fault_detail}")
            if st is None or not st.enabled:
                self.arm.enable()
                core._wait_enabled(self.arm)
            if pose is None:
                self._status("回零 (CMD_HOME)……")
                self.arm.home()
            else:
                core._check_joint_limits(self.arm, pose)
                core._check_pose_collision(pose)
                self._status(f"movej 到目标姿态 (speed 0.3): "
                             f"{['%.3f' % v for v in pose]}")
                self.arm.movej(pose, speed=0.3)
            time.sleep(0.5)
            st = self.arm.get_state(refresh=True).value
            self._post("enabled", enabled=bool(st.enabled) if st else False)
            self._status("已到达目标姿态, 进入持位; 可直接开始测试")
        finally:
            self._set_busy(False)

    def _read_pose(self):
        if self.arm is None:
            raise RuntimeError("先连接")
        st = self.arm.get_state(refresh=True).value
        if st is None:
            raise pa.TransportError("取不到状态帧")
        self._post("pose_now", q=list(map(float, st.q)))
        self._status("当前姿态: "
                     + ", ".join(f"{v:+.4f}" for v in st.q))

    def _joint_info(self):
        if self.arm is None:
            raise RuntimeError("先连接")
        st = self.arm.get_state(refresh=True).value
        if st is None:
            raise pa.TransportError("取不到状态帧")
        qmin, qmax = [], []
        for i in range(7):
            jp = self.arm.params.get_joint_param(i).value
            qmin.append(float(jp.q_min))
            qmax.append(float(jp.q_max))
        self._post("joint_info", q=list(map(float, st.q)),
                   qmin=qmin, qmax=qmax)

    def _disable(self):
        if self.arm is None:
            return
        self._set_busy(True, "失能中……")
        try:
            self.arm.disable()
            self._post("enabled", enabled=False)
            self._status("已失能（注意: 回零舒展姿可能下坠）")
        finally:
            self._set_busy(False)

    def _disconnect(self):
        self._set_busy(True, "断开中……")
        try:
            self.recording = False
            self._finish_recording()
            self._close()
            self._post("disconnected")
            self._status("已断开 (臂保持当前使能持位)")
        finally:
            self._set_busy(False)

    def _close(self):
        if self.arm is not None:
            try:
                self.arm.close()
            except Exception:            # noqa: BLE001
                pass
            self.arm = None

    # ---- 采样 ----
    def _sample_hold(self, frames: int, period: float, tau_max, tag: str,
                     dq_tol=None):
        extra = {} if dq_tol is None else {"dq_tol": float(dq_tol)}
        for k in range(8):
            try:
                return pa.payload.sample_hold(
                    self.arm, frames=frames, period=period, tau_max=tau_max,
                    **extra)
            except pa.MotorFaultError:
                raise
            except pa.LiteArmError as exc:
                self._status(f"{tag} 采样未通过 ({exc}); 请保持不动, 重试 {k + 1}/8")
                time.sleep(0.5)
        raise pa.LiteArmError(f"{tag} 连续 8 次没稳住")

    def _open_csv(self, path: str):
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        self._csv_f = open(path, "w", newline="", encoding="utf-8")
        self._csv_w = csv.writer(self._csv_f)
        header = ["t", "phase", "mode", "enabled", "faulted", "valid", "event"]
        header += [f"q{i + 1}" for i in range(7)]
        header += [f"dq{i + 1}" for i in range(7)]
        header += [f"tau{i + 1}" for i in range(7)]
        header += [f"tau_f{i + 1}" for i in range(7)]
        header += ["Fx", "Fy", "Fz", "Fn", "Fpar", "Fperp",
                   "resid_rms", "dq_max", "cond", "gauge"]
        self._csv_w.writerow(header)
        self._csv_f.flush()
        self._csv_path = path

    def _write_row(self, t, phase, st, valid, event, tau_f,
                   F, Fpar, Fperp, rms, dq_max, cond, gauge):
        vals = [t, phase,
                st.mode_name if st else "?", int(bool(st.enabled)) if st else 0,
                int(bool(st.faulted)) if st else 1, int(valid), int(event)]
        if st is None:
            vals += [float("nan")] * 21
        else:
            vals += ([f"{v:.8f}" for v in st.q]
                     + [f"{v:.8f}" for v in st.dq]
                     + [f"{v:.8f}" for v in st.tau])
        if tau_f is None:
            vals += [float("nan")] * 7
        else:
            vals += [f"{v:.8f}" for v in tau_f]
        vals += [f"{float(v):.6f}" for v in F]
        vals += [f"{math.sqrt(float(F @ F)):.6f}",
                 f"{float(Fpar):.6f}", f"{float(Fperp):.6f}",
                 f"{float(rms):.6f}", f"{float(dq_max):.6f}",
                 f"{float(cond):.3f}", gauge]
        self._csv_w.writerow(vals)
        self._csv_f.flush()

    @staticmethod
    def _snapshot(st, hold=None, t=None):
        """把一帧 RobotState（可叠加静止采样均值）整理成可序列化快照。"""
        snap = {
            "t": None if t is None else float(t),
            "wall": datetime.now().isoformat(timespec="seconds"),
            "mode": int(st.mode) if st is not None else None,
            "mode_name": st.mode_name if st is not None else "?",
            "enabled": bool(st.enabled) if st is not None else None,
            "faulted": bool(st.faulted) if st is not None else None,
            "flags": int(st.flags) if st is not None else None,
            "joint_fault": int(st.joint_fault) if st is not None else None,
            "q": [], "dq": [], "tau": [],
            "t_mos": [], "t_coil": [], "err": [],
        }
        if st is not None:
            snap["q"] = [float(j.q) for j in st.joints]
            snap["dq"] = [float(j.dq) for j in st.joints]
            snap["tau"] = [float(j.tau) for j in st.joints]
            snap["t_mos"] = [float(j.t_mos) for j in st.joints]
            snap["t_coil"] = [float(j.t_coil) for j in st.joints]
            snap["err"] = [int(j.err) for j in st.joints]
        if hold is not None:
            snap["q"] = [float(v) for v in hold.q]
            snap["tau"] = [float(v) for v in hold.tau]
            snap["dq_max"] = [float(v) for v in hold.dq]
            snap["tau_spread"] = [float(v) for v in hold.spread]
            snap["hold_frames"] = int(hold.frames)
        return snap

    @staticmethod
    def _mean_snapshot(snaps):
        """对连续静止帧的快照取均值, 降低单帧力矩/温度噪声。"""
        def avg(key):
            rows = [s.get(key) or [] for s in snaps]
            if not rows or not rows[0]:
                return []
            n = min(len(r) for r in rows)
            return [sum(float(r[i]) for r in rows) / len(rows)
                    for i in range(n)]

        out = dict(snaps[-1])
        out["q"] = avg("q")
        out["tau"] = avg("tau")
        out["dq"] = avg("dq")
        out["t_mos"] = avg("t_mos")
        out["t_coil"] = avg("t_coil")
        out["t"] = snaps[-1].get("t")
        out["hold_frames"] = len(snaps)
        return out

    def _snapshot_cmd(self):
        """手动记录“当前状态”, 与本次测试起点对比。"""
        if self.arm is None:
            raise RuntimeError("先连接")
        self._set_busy(True, "记录机械臂状态……")
        try:
            tau_max = core._tau_max(self.arm)
            hold = self._sample_hold(10, 0.04, tau_max, "状态",
                                     dq_tol=STATE_DQ_TOL)
            st = self.arm.get_state(refresh=True).value
            post = self._snapshot(st, hold=hold, t=time.time())
            delta = (state_delta(self._pre_state, post)
                     if self._pre_state is not None else None)
            self._post_state = post
            self._post("post_state", state=post, delta=delta)
            if delta is not None:
                self._status("状态快照: max|Δq|=%.4f rad, max|Δτ|=%.3f N·m, "
                             "ΔTmax=%.1f°C%s"
                             % (delta["max_dq_rad"], delta["max_dtau_nm"],
                                delta["max_dt_c"],
                                " (漂移超阈值)" if delta["drifted"] else ""))
                self._update_json_state(post, delta)
        finally:
            self._set_busy(False)

    def _update_json_state(self, post, delta):
        """把复位状态补写进最近一次测试的 JSON。"""
        path = self._last_json_path
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                doc = json.load(f)
            doc["post_state"] = post
            doc["state_delta"] = delta
            with open(path, "w", encoding="utf-8") as f:
                json.dump(doc, f, ensure_ascii=False, indent=2)
                f.write("\n")
            self._status(f"复位状态已写入 {path}")
        except (OSError, ValueError) as exc:   # noqa: BLE001
            self._error(f"写复位状态失败: {exc}")

    def _peak_window_result(self, k: int = PEAK_WINDOW):
        """峰窗口中值: 以峰帧为锚、向前取 k 帧（含峰帧）做中值。

        算法见 ``force_filter.peak_window_median``; 这里补上时间戳和
        峰帧的关节角, 供 JSON/位姿记录使用。
        返回 None 表示没有可用的事件帧。
        """
        log = self._event_log
        if not log:
            return None
        res = peak_window_median(
            [r["F"] for r in log], [r["score"] for r in log], self._u, k=k)
        if res is None:
            return None
        p = int(res.pop("index"))
        lo = int(res.pop("lo"))
        res.update({
            "mode": "peak_window",
            "peak_t": float(log[p]["t"]),
            "window_t0": float(log[lo]["t"]),
            "window_t1": float(log[p]["t"]),
            "q": list(log[p]["q"]),
        })
        return res

    def _finish_recording(self):
        # 峰值帧单独写一行（无论是否 peak_only，便于事后核对）
        if self._csv_f is not None and self._peak is not None and not self._peak_written:
            pk = self._peak
            try:
                self._write_row(pk["t"], "peak", pk["state"], True, 1,
                                pk["tau_f"], pk["F"], pk["Fpar"], pk["Fperp"],
                                pk["rms"], pk["dq_max"], pk["cond"], pk["gauge"])
                self._peak_written = True
            except Exception as exc:     # noqa: BLE001
                self._error(f"写峰值行失败: {exc}")
        if self._csv_f is not None:
            try:
                self._csv_f.close()
            except Exception:            # noqa: BLE001
                pass
            self._csv_f = None
            self._csv_w = None
        csv_path = self._meta.get("csv")
        if not csv_path:
            return
        meta_path = os.path.splitext(csv_path)[0] + ".json"
        self._last_json_path = meta_path
        self._meta["stopped"] = datetime.now().isoformat(timespec="seconds")

        peak_res = None
        if self._peak is not None:
            pk = self._peak
            peak_res = {
                "F": list(map(float, pk["F"])),
                "norm": float(np.linalg.norm(pk["F"])),
                "Fpar": float(pk["Fpar"]),
                "Fperp": float(pk["Fperp"]),
                "score": float(pk["score"]),
                "t": float(pk["t"]),
                "n_above": int(pk["n_above"]),
            }

        pwin_res = None
        if self._meta.get("peak_window"):
            pwin_res = self._peak_window_result()

        med_res = None
        if self._event_F:
            win = self._event_F[-RESULT_WINDOW:]
            arr = np.asarray(win, dtype=float)
            mean = arr.mean(axis=0)
            med = np.median(arr, axis=0)
            std = arr.std(axis=0, ddof=1) if len(arr) > 1 else np.zeros(3)
            norm_med = float(np.linalg.norm(med))
            norm_mean = float(np.linalg.norm(mean))
            if self._u is None:
                fpar = fperp = float("nan")
            else:
                fpar = float(med @ self._u)
                fperp = float(np.linalg.norm(med - fpar * self._u))
            med_res = {
                "F": list(map(float, med)),
                "norm": norm_med,
                "F_mean": list(map(float, mean)),
                "norm_mean": norm_mean,
                "Fpar": fpar,
                "Fperp": fperp,
                "std": list(map(float, std)),
                "n": len(arr),
            }

        peak_only = bool(self._meta.get("peak_only", False))
        if pwin_res is not None:
            main = pwin_res
        elif peak_only and peak_res is not None:
            main = {
                "F": peak_res["F"],
                "norm": peak_res["norm"],
                "F_mean": peak_res["F"],
                "norm_mean": peak_res["norm"],
                "Fpar": peak_res["Fpar"],
                "Fperp": peak_res["Fperp"],
                "std": [0.0, 0.0, 0.0],
                "n": 1,
                "mode": "peak",
            }
        elif med_res is not None:
            main = dict(med_res, mode="median")
        else:
            main = None

        # 加载位姿: 主结果实际锚定的那一帧 q
        if main is not None and main.get("q"):
            self._meta["q1"] = [float(v) for v in main["q"]]
        elif self._peak is not None:
            self._meta["q1"] = [float(v) for v in self._peak["state"].q]

        if main is None:
            self._post("no_result")
        else:
            gauge = self._parse_number(self._gauge())
            err = (main["norm"] - gauge) if gauge is not None else None
            rel = (err / gauge) if (err is not None and gauge not in (None, 0.0)) else None
            self._meta["result_avg"] = {
                **main,
                "window": (1 if main["mode"] == "peak"
                           else main.get("n", RESULT_WINDOW)),
                "event_total": len(self._event_F),
                "gauge": gauge,
                "gauge_err": err,
                "gauge_rel": rel,
            }
            if peak_res is not None:
                self._meta["result_peak"] = peak_res
            if self._dyn_peak is not None:
                self._meta["result_dynamic_peak"] = self._dyn_peak
                self._meta["invalid_event_frames"] = \
                    self._invalid_event_frames
            self._post("result", mode=main["mode"],
                       F=main["F"], Fnorm=main["norm"],
                       F_mean=main["F_mean"], Fnorm_mean=main["norm_mean"],
                       Fpar=main["Fpar"], Fperp=main["Fperp"],
                       std=main["std"], n=main["n"],
                       peak_t=main.get("peak_t"),
                       window_t0=main.get("window_t0"),
                       window_t1=main.get("window_t1"),
                       dynamic_peak=self._dyn_peak,
                       invalid_event_frames=self._invalid_event_frames,
                       event_total=len(self._event_F),
                       gauge=gauge, err=err, rel=rel, peak=peak_res,
                       direction=self._meta.get("direction", ""),
                       q0=list(self._meta.get("q0") or []),
                       q1=list(self._meta.get("q1") or []),
                       test_id=self._meta.get("created", ""),
                       csv_path=csv_path)

        try:
            with open(meta_path, "w", encoding="utf-8") as f:
                json.dump(self._meta, f, ensure_ascii=False, indent=2)
                f.write("\n")
            self._post("saved", path=csv_path, meta=meta_path)
        except Exception as exc:     # noqa: BLE001
            self._error(f"写 JSON 失败: {exc}")
        finally:
            self._meta["csv"] = ""   # 防止重复保存

    def _start(self, cfg):
        if self.arm is None:
            raise RuntimeError("先连接")
        self._meta = {}
        self._event_F = []
        self._event_log = []
        self._event_total = 0
        self._peak = None
        self._peak_written = False
        self._u = None
        self._prev_event = False
        self._want_disconnect = False
        self._pre_state = None
        self._post_state = None
        self._settle_states = []
        self._had_event = False
        self._dyn_peak = None
        self._invalid_event_frames = 0
        self._set_busy(True, "准备测试……")
        try:
            direction = cfg["direction"]
            u = np.asarray(core.DIRECTIONS[direction], dtype=float)
            self._u = u
            tcp = cfg["tcp"]
            # 注意: Start 不回零、不 movej —— 就在当前位姿采基线
            baseline_s = float(cfg["baseline_s"])
            sample_hz = max(1.0, float(cfg["sample_hz"]))
            nominal_force = float(cfg["nominal_force"])
            event_only = bool(cfg.get("event_only", True))
            peak_only = bool(cfg.get("peak_only", False))
            peak_window = bool(cfg.get("peak_window", False))

            self.arm.set_tcp_offset(tuple(tcp), (0.0, 0.0, 0.0))
            st = self.arm.get_state(refresh=True).value
            if st is not None and st.faulted:
                raise pa.MotorFaultError(f"已有故障: {st.fault_detail}")
            if st is None or not st.enabled:
                self.arm.enable()
                core._wait_enabled(self.arm)
            self._status("当前位姿测试（不回零）；请保持不动, 准备采基线")
            time.sleep(0.5)

            tau_max = core._tau_max(self.arm)
            base_frames = max(5, int(round(baseline_s / 0.04)))
            self._status(f"采无外力基线 {baseline_s:.1f}s —— 现在不要拉")
            base = self._sample_hold(base_frames, 0.04, tau_max, "基线")
            # 起点状态: 姿态、静止力矩、温度、模式 —— 用于和下次起点/拉动后对比
            st_pre = self.arm.get_state(refresh=True).value
            pre = self._snapshot(st_pre, hold=base, t=time.time())
            pre_delta = (state_delta(self._prev_pre_state, pre)
                         if self._prev_pre_state is not None else None)
            self._pre_state = pre
            self._prev_pre_state = pre
            self._post("pre_state", state=pre, delta=pre_delta)
            if pre_delta is not None and pre_delta.get("drifted"):
                self._post("warn", text=(
                    "起点相对上次测试有漂移: max|Δq|=%.4f rad, "
                    "max|Δτ|=%.3f N·m, ΔTmax=%.1f°C —— "
                    "力结果差异可能来自机械臂状态, 而不是算法。"
                    % (pre_delta["max_dq_rad"], pre_delta["max_dtau_nm"],
                       pre_delta["max_dt_c"])))
            G0 = core._gravity(self.arm, base.q)
            _J0, Jv0, smin0, cond0 = core._jacobian(self.arm, base.q)
            tau_pn, pred, n_fric, cond, sigma_par = core._observability(
                Jv0, u, tau_max, nominal_force)
            obs_ok = (n_fric >= 3 and sigma_par <= 0.2 * max(nominal_force, 1e-9))
            # 同一姿态下各方向的可观测性, 方便操作者换一个更容易测的方向
            dir_scores = []
            for name, uu in sorted(core.DIRECTIONS.items()):
                _tpn, _pred, _nf, _c, _sp = core._observability(
                    Jv0, np.asarray(uu, dtype=float), tau_max, nominal_force)
                dir_scores.append({"direction": name,
                                   "n_fric": int(_nf),
                                   "sigma_par": float(_sp)})
            dir_scores.sort(key=lambda d: (-d["n_fric"], d["sigma_par"]))
            self._post("baseline", q=list(base.q), tau=list(base.tau),
                       spread=list(base.spread), sigma_par=sigma_par,
                       cond=cond, n_fric=n_fric, observable=obs_ok,
                       tau_per_n=list(tau_pn), pred=list(pred),
                       directions=dir_scores)
            if not obs_ok:
                self._post("warn",
                           text=("该姿态/方向可观测性差: 外力可能落在摩擦死区, "
                                 "F 只能当参考。建议换 +y 或弯肘姿态。"))
            else:
                self._status("可观测性检查通过")

            flt = TorqueEventFilter(base.tau, base.spread)
            sig = flt.sigma
            self._status("事件阈值 (N·m): "
                         + " ".join(f"{v:.3f}" for v in flt.thr))
            path = cfg["csv"]
            self._open_csv(path)
            self._meta = {
                "created": datetime.now().isoformat(timespec="seconds"),
                "firmware": self.arm.firmware,
                "direction": direction,
                "pose": "current",
                "tcp_m": list(tcp),
                "baseline_s": baseline_s,
                "sample_hz": sample_hz,
                "nominal_force": nominal_force,
                "event_only": event_only,
                "peak_only": peak_only,
                "peak_window": peak_window,
                "peak_window_frames": PEAK_WINDOW,
                "event_threshold": flt.thr.tolist(),
                "filter_sigma": flt.sigma.tolist(),
                "q0": list(base.q), "tau0": list(base.tau),
                "G0": G0.tolist(), "tau_max": list(tau_max),
                "baseline_spread": list(base.spread),
                "sigma_par": sigma_par, "cond": cond,
                "n_above_fric": n_fric, "observable": obs_ok,
                "pre_state": pre,
                "csv": path,
            }
            if pre_delta is not None:
                self._meta["pre_vs_prev"] = pre_delta
            # baseline 行: 均值, F 记 0
            base_state = types.SimpleNamespace(
                mode_name="BASELINE", enabled=True, faulted=False,
                q=base.q, dq=base.dq, tau=base.tau)
            self._write_row(0.0, "baseline", base_state, True, 0, base.tau,
                            np.zeros(3), 0.0, 0.0, 0.0, 0.0, cond, "")
            self.recording = True
            self._set_busy(False)
            self._post("recording", active=True, csv=path)
            self._status("开始记录: 请拉末端并保持不动 (松手会回位)")

            t0 = time.monotonic()
            period = 1.0 / sample_hz
            while self.recording:
                tick = time.monotonic()
                st = self.arm.get_state(refresh=True).value
                if st is None:
                    time.sleep(period)
                    continue
                if st.faulted:
                    self._error(f"采样中报故障: {st.fault_detail}")
                    break
                q = np.asarray(st.q, dtype=float)
                dq = np.asarray(st.dq, dtype=float)
                tau = np.asarray(st.tau, dtype=float)
                dq_max = float(np.max(np.abs(dq)))
                saturated = bool(np.any(np.abs(tau) >= 0.9 * np.asarray(tau_max)))
                valid = (not st.faulted) and dq_max < DQ_TOL and not saturated
                try:
                    G = core._gravity(self.arm, q)
                    _J, Jv, smin, cond = core._jacobian(self.arm, q)
                    tau_f, dtau, in_event, n_above, score = flt.update(
                        tau, G - G0)
                    F, r, rms, cov, sF = core._solve_force(Jv, dtau, sig)
                except (Exception, SystemExit) as exc:  # noqa: BLE001 - 单帧失败不终止
                    self._error(f"单帧解算失败: {type(exc).__name__}: {exc}")
                    time.sleep(period)
                    continue
                Fpar = float(F @ u)
                Fperp = float(np.linalg.norm(F - Fpar * u))
                t = tick - t0
                gauge = self._gauge()
                event = bool(in_event and valid)
                if event and not self._prev_event:
                    self._had_event = True
                    self._post_state = None      # 新一次拉动, 重新等待复位
                    self._settle_states = []
                    self._status(
                        f"事件开始: n_above={n_above}, score={score:.1f}, "
                        f"|F|={float(np.linalg.norm(F)):.2f} N")
                elif self._prev_event and not event:
                    why = []
                    if dq_max >= DQ_TOL:
                        why.append(f"dq_max={dq_max:.3f}≥{DQ_TOL}")
                    if saturated:
                        why.append("力矩饱和")
                    if st.faulted:
                        why.append("故障")
                    tail = f" [{', '.join(why)}]" if why else ""
                    self._status(
                        f"事件结束: n_above={n_above}, "
                        f"|F|={float(np.linalg.norm(F)):.2f} N{tail}")
                # 记录被有效门拒绝的高力帧: 静态结果可能因此偏低
                if in_event and not valid:
                    self._invalid_event_frames += 1
                    fn = float(np.linalg.norm(F))
                    if self._dyn_peak is None or fn > self._dyn_peak["norm"]:
                        self._dyn_peak = {
                            "t": float(t),
                            "norm": fn,
                            "F": list(map(float, F)),
                            "Fpar": float(Fpar),
                            "Fperp": float(Fperp),
                            "dq_max": float(dq_max),
                            "saturated": bool(saturated),
                            "n_above": int(n_above),
                        }
                self._prev_event = event
                if event:
                    self._event_F.append(np.asarray(F, dtype=float))
                    self._event_log.append({
                        "t": float(t),
                        "F": np.asarray(F, dtype=float).copy(),
                        "score": float(score),
                        "q": tuple(float(v) for v in st.q),
                    })
                    self._event_total += 1
                    if self._peak is None or score > self._peak["score"]:
                        self._peak = {
                            "score": float(score),
                            "t": float(t),
                            "F": np.asarray(F, dtype=float).copy(),
                            "Fpar": float(Fpar),
                            "Fperp": float(Fperp),
                            "rms": float(rms),
                            "dq_max": float(dq_max),
                            "cond": float(cond),
                            "tau_f": np.asarray(tau_f, dtype=float).copy(),
                            "gauge": gauge,
                            "n_above": int(n_above),
                            "state": types.SimpleNamespace(
                                mode_name=st.mode_name,
                                enabled=bool(st.enabled),
                                faulted=bool(st.faulted),
                                q=tuple(float(v) for v in st.q),
                                dq=tuple(float(v) for v in st.dq),
                                tau=tuple(float(v) for v in st.tau)),
                        }
                    win = self._event_F[-RESULT_WINDOW:]
                    arr = np.asarray(win, dtype=float)
                    emean = arr.mean(axis=0)
                    emed = np.median(arr, axis=0)
                    n_event = len(win)
                    mean_norm = float(np.linalg.norm(emean))
                    med_norm = float(np.linalg.norm(emed))
                else:
                    emean = emed = None
                    n_event = min(len(self._event_F), RESULT_WINDOW)
                    mean_norm = med_norm = float("nan")
                    # 事件结束后连续静止帧 -> 拉动后复位状态
                    if (self._had_event and valid and dq_max < STATE_DQ_TOL
                            and self._pre_state is not None
                            and self._post_state is None):
                        self._settle_states.append(
                            self._snapshot(st, t=time.time()))
                        if len(self._settle_states) >= POST_SETTLE_FRAMES:
                            post = self._mean_snapshot(self._settle_states)
                            delta = state_delta(self._pre_state, post)
                            self._post_state = post
                            self._meta["post_state"] = post
                            self._meta["state_delta"] = delta
                            self._post("post_state", state=post, delta=delta)
                            self._status(
                                "拉动后复位状态: max|Δq|=%.4f rad, "
                                "max|Δτ|=%.3f N·m, ΔTmax=%.1f°C%s"
                                % (delta["max_dq_rad"],
                                   delta["max_dtau_nm"],
                                   delta["max_dt_c"],
                                   " (漂移超阈值)"
                                   if delta["drifted"] else ""))
                            self._settle_states = []
                    else:
                        self._settle_states = []
                if peak_only:
                    pass                      # 峰值帧在停止时单独写一行
                elif (not event_only) or event:
                    self._write_row(t, "pull", st, valid, int(event), tau_f,
                                    F, Fpar, Fperp, rms, dq_max, cond, gauge)
                self._post("sample", t=t, valid=valid, event=event,
                           n_above=n_above, score=float(score),
                           F=list(map(float, F)),
                           Fn=float(np.linalg.norm(F)), Fpar=Fpar,
                           Fperp=Fperp, rms=float(rms),
                           dq_max=dq_max, cond=cond, gauge=gauge,
                           Favg=(None if emean is None else list(map(float, emean))),
                           Favg_norm=mean_norm,
                           Fmed=(None if emed is None else list(map(float, emed))),
                           Fmed_norm=med_norm, n_event=n_event,
                           peak_norm=(float(np.linalg.norm(self._peak["F"]))
                                      if self._peak else float("nan")),
                           peak_score=(float(self._peak["score"])
                                       if self._peak else float("nan")),
                           peak_t=(float(self._peak["t"])
                                   if self._peak else float("nan")),
                           mode=st.mode_name)
                # 记录期间处理 stop/gauge/quit
                while True:
                    try:
                        cmd, kw = self.cmd_q.get_nowait()
                    except queue.Empty:
                        break
                    if cmd == "stop":
                        self.recording = False
                        break
                    if cmd == "disconnect":
                        self.recording = False
                        self._want_disconnect = True
                        break
                    if cmd == "quit":
                        self.recording = False
                        self._running = False
                        break
                    if cmd == "gauge":
                        with self.gauge_lock:
                            self.gauge_value = str(kw.get("value", ""))
                dt = time.monotonic() - tick
                if dt < period:
                    time.sleep(period - dt)
                if not self._running:
                    break
        finally:
            self._finish_recording()
            self.recording = False
            self._set_busy(False)
            self._post("recording", active=False)
            if self._meta:
                self._status("测试结束; 数据已保存")
            if self._want_disconnect:
                self._want_disconnect = False
                self._disconnect()
            if not self._running:
                self._close()


# ---------------------------------------------------------------- GUI

def _pick_font(root, candidates, fallback):
    """按 Tk 真正能解析的字体选；解析不到会 fallback 成 fixed，要跳过。"""
    families = set(tkfont.families(root))
    for name in candidates:
        if name not in families:
            continue
        actual = tkfont.Font(root=root, family=name, size=10).actual("family")
        if str(actual).lower() == name.lower():
            return name
    return fallback


def _setup_fonts(root):
    """统一中英文字体，避免 Tk 默认点阵/宋体发虚。

    这台机器的 Tk 8.6 x11 只暴露 core X11 字体 (fixed/song ti/fangsong ti...),
    fontconfig 的 Noto 名字虽然 fc-list 能看到，但 Tk 解析不到，会静默退回 fixed。
    所以按实际解析结果选；有 Xft 的机器仍会优先 Noto。
    """
    ui = _pick_font(
        root,
        ("Noto Sans CJK SC", "Noto Sans CJK TC", "WenQuanYi Micro Hei",
         "Droid Sans Fallback", "song ti", "fangsong ti", "fixed"),
        "fixed")
    mono = _pick_font(
        root,
        ("Noto Sans Mono CJK SC", "Noto Sans Mono CJK TC",
         "DejaVu Sans Mono", "Liberation Mono", "fixed"),
        "fixed")
    size = 12
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont",
                 "TkHeadingFont", "TkCaptionFont", "TkSmallCaptionFont",
                 "TkIconFont", "TkTooltipFont"):
        try:
            tkfont.nametofont(name).configure(family=ui, size=size)
        except tk.TclError:
            pass
    try:
        tkfont.nametofont("TkFixedFont").configure(family=mono, size=size)
    except tk.TclError:
        pass
    style = ttk.Style(root)
    style.configure(".", font=(ui, size))
    style.configure("TButton", font=(ui, size))
    style.configure("TLabel", font=(ui, size))
    style.configure("TEntry", font=(ui, size))
    style.configure("TCombobox", font=(ui, size))
    style.configure("TLabelframe.Label", font=(ui, size, "bold"))
    style.configure("Treeview", font=(ui, size), rowheight=24)
    style.configure("Treeview.Heading", font=(ui, size, "bold"))
    return ui, mono


class JointControlWindow:
    """7 轴滑块控制窗口：拖动/±/输入目标角，发送 movej。"""

    def __init__(self, app):
        self.app = app
        self.win = tk.Toplevel(app.root)
        self.win.title("关节空间 J1-J7")
        self.win.geometry("780x450")
        self.win.minsize(700, 380)
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        self.auto_send = tk.BooleanVar(value=True)
        self._updating = False
        self._last_sent = None
        self.qmin = [-3.0] * 7
        self.qmax = [3.0] * 7
        self.vars = [tk.DoubleVar(value=0.0) for _ in range(7)]
        self.entries = [tk.StringVar(value="0.000") for _ in range(7)]
        self.pcts = [tk.StringVar(value="50%") for _ in range(7)]
        self.scales = []
        self.dots = []
        self._build()
        app.worker.submit("joint_info")

    def _build(self):
        head = ttk.Frame(self.win)
        head.pack(fill="x", padx=10, pady=8)
        ttk.Label(head, text="关节空间 J1–J7",
                  font=(self.app.ui_font, 13, "bold")).pack(side="left")
        ttk.Button(head, text="发送", command=self._send).pack(
            side="right", padx=6)
        ttk.Checkbutton(head, text="松手即下发",
                        variable=self.auto_send).pack(side="right", padx=10)

        body = ttk.Frame(self.win)
        body.pack(fill="both", expand=True, padx=10, pady=4)
        body.columnconfigure(3, weight=1)
        for i in range(7):
            dot = tk.Label(body, text="●", fg="#2a2",
                           font=(self.app.ui_font, 12))
            dot.grid(row=i, column=0, padx=(2, 2), pady=5)
            self.dots.append(dot)
            ttk.Label(body, text=f"关节 {i + 1}", width=7).grid(
                row=i, column=1, padx=4, sticky="w")
            ttk.Button(body, text="−", width=2,
                       command=lambda i=i: self._step(i, -1)).grid(
                row=i, column=2, padx=2)
            scale = ttk.Scale(
                body, from_=self.qmin[i], to=self.qmax[i],
                orient="horizontal", variable=self.vars[i],
                command=lambda v, i=i: self._on_slider(i, v))
            scale.grid(row=i, column=3, sticky="ew", padx=4)
            scale.bind("<ButtonRelease-1>", lambda _e, i=i: self._release(i))
            self.scales.append(scale)
            ttk.Button(body, text="+", width=2,
                       command=lambda i=i: self._step(i, 1)).grid(
                row=i, column=4, padx=2)
            ttk.Label(body, textvariable=self.pcts[i], width=6,
                      anchor="e").grid(row=i, column=5, padx=4)
            ent = ttk.Entry(body, textvariable=self.entries[i], width=10,
                            justify="right")
            ent.grid(row=i, column=6, padx=(4, 2))
            ent.bind("<Return>", lambda _e, i=i: self._commit_entry(i))
            ent.bind("<FocusOut>", lambda _e, i=i: self._commit_entry(i))

        ttk.Label(self.win,
                  text=("拖动滑块或点 ± 调整目标；勾选“松手即下发”时，"
                        "松开滑块/点 ± 会立即发送 movej；不勾选时点“发送”。"
                        " 测试记录中会拒绝发送。"),
                  foreground="#666", wraplength=740).pack(
            fill="x", padx=10, pady=(2, 8))

    def _pct(self, i, value):
        lo, hi = self.qmin[i], self.qmax[i]
        if hi <= lo:
            return 0.0
        return (float(value) - lo) / (hi - lo) * 100.0

    def _on_slider(self, i, value):
        if self._updating:
            return
        self._updating = True
        try:
            val = float(value)
            self.entries[i].set(f"{val:.3f}")
            self.pcts[i].set(f"{self._pct(i, val):.0f}%")
        finally:
            self._updating = False

    def _set_value(self, i, value):
        self._updating = True
        try:
            self.vars[i].set(value)
            self.entries[i].set(f"{value:.3f}")
            self.pcts[i].set(f"{self._pct(i, value):.0f}%")
        finally:
            self._updating = False

    def _step(self, i, sign):
        val = float(self.vars[i].get()) + sign * 0.01
        val = max(self.qmin[i], min(self.qmax[i], val))
        self._set_value(i, val)
        if self.auto_send.get():
            self._send()

    def _release(self, i):
        if self.auto_send.get():
            self._send()

    def _commit_entry(self, i):
        if self._updating:
            return
        try:
            val = float(self.entries[i].get())
        except ValueError:
            self._set_value(i, float(self.vars[i].get()))
            return
        val = max(self.qmin[i], min(self.qmax[i], val))
        self._set_value(i, val)
        if self.auto_send.get():
            self._send()

    def _send(self):
        if self.app._recording:
            messagebox.showwarning(
                "正在记录", "正在拉力测试，先停止再移动关节。", parent=self.win)
            return
        if not self.app._connected:
            messagebox.showwarning("未连接", "先连接机械臂。", parent=self.win)
            return
        pose = []
        for i in range(7):
            try:
                val = float(self.entries[i].get())
            except ValueError:
                val = float(self.vars[i].get())
            val = max(self.qmin[i], min(self.qmax[i], val))
            self._set_value(i, val)
            pose.append(val)
        if pose == self._last_sent:
            return
        self._last_sent = list(pose)
        self.app._log("关节控制发送: " + ", ".join(f"{v:+.3f}" for v in pose))
        self.app.worker.submit("move_pose", pose=pose)

    def update_info(self, q, qmin, qmax):
        self.qmin = [float(v) for v in qmin]
        self.qmax = [float(v) for v in qmax]
        for i in range(7):
            self.scales[i].configure(from_=self.qmin[i], to=self.qmax[i])
            self._set_value(i, float(q[i]))

    def set_connected(self, ok: bool):
        for dot in self.dots:
            dot.configure(fg="#2a2" if ok else "#aaa")

    def close(self):
        self.win.destroy()
        if self.app.joint_win is self:
            self.app.joint_win = None


class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.ui_font, self.mono_font = _setup_fonts(root)
        root.title("LiteArm 末端力测试")
        root.geometry("1120x700")
        root.minsize(1000, 650)
        self.ui_q: queue.Queue = queue.Queue()
        self.worker = ForceWorker(self.ui_q)
        self.worker.start()
        self._busy = False
        self._connected = False
        self._enabled = False
        self._recording = False
        self._rows = 0
        self.joint_win = None
        self.history = []
        self._history_editor = None
        # CSV 路径默认每测试自动新建; 用户手动输入/浏览后改为手动模式
        self._csv_auto = True
        self._csv_var_guard = False
        # 已分配给某次测试、但文件可能尚未创建的路径, 防止同一秒内重名
        self._reserved_csv = set()
        self._build()
        self._load_history()
        self._busy_ui(False)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._poll)

    # ---- 布局 ----
    def _build(self):
        pad = dict(padx=6, pady=4)
        top = ttk.Frame(self.root)
        top.pack(fill="x", **pad)
        ttk.Label(top, text="端口").pack(side="left")
        self.port_var = tk.StringVar(value="")
        ttk.Entry(top, textvariable=self.port_var, width=26).pack(side="left", padx=4)
        self.btn_connect = ttk.Button(top, text="连接", command=self._connect)
        self.btn_connect.pack(side="left", padx=2)
        self.btn_disconnect = ttk.Button(top, text="断开", command=self._disconnect)
        self.btn_disconnect.pack(side="left", padx=2)
        self.btn_log = ttk.Button(top, text="日志", command=self._show_log)
        self.btn_log.pack(side="left", padx=2)
        self.btn_joint = ttk.Button(top, text="关节控制",
                                    command=self._open_joint_control)
        self.btn_joint.pack(side="left", padx=6)
        self.lbl_conn = ttk.Label(top, text="未连接", foreground="#a00")
        self.lbl_conn.pack(side="left", padx=12)
        self.lbl_mode = ttk.Label(top, text="mode=-")
        self.lbl_mode.pack(side="left", padx=8)

        warn = tk.Label(
            self.root, text=("⚠ 开始测试不回零, 在当前位姿采基线; 先用【移动到姿态】/【回零】到位。 "
                             "当前弯肘姿态拉 ±y 只有 J2 受力; 优先用【位姿预设】的推荐姿态/方向 "
                             "(±x 或竖直下拉), 并确认日志里 n_above_fric ≥ 3"),
            fg="#a00", anchor="w", justify="left", wraplength=1080,
            font=(self.ui_font, 12, "bold"))
        warn.pack(fill="x", padx=10)

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill="both", expand=True, padx=6, pady=(0, 4))
        self.test_tab = ttk.Frame(self.notebook)
        self.results_tab = ttk.Frame(self.notebook)
        self.notebook.add(self.test_tab, text="测试")
        self.notebook.add(self.results_tab, text="结果记录")

        frm = ttk.LabelFrame(self.test_tab, text="测试参数")
        frm.pack(fill="x", **pad)
        r = 0

        def lab(text):
            nonlocal r
            ttk.Label(frm, text=text).grid(row=r, column=0, sticky="w",
                                           padx=4, pady=2)
            r += 1

        def ent(var, width=28, col=1):
            e = ttk.Entry(frm, textvariable=var, width=width)
            e.grid(row=r - 1, column=col, sticky="w", padx=4, pady=2)
            return e

        self.dir_var = tk.StringVar(value="+y")
        self.preset_var = tk.StringVar(value="自定义")
        self.preset_note_var = tk.StringVar(value="")
        self.pose_var = tk.StringVar(value="home")
        self._applying_preset = False
        self.pose_var.trace_add("write", self._on_pose_edit)
        self.tcp_var = tk.StringVar(value="0,0,0")
        self.base_var = tk.StringVar(value="1.0")
        self.hz_var = tk.StringVar(value="10")
        self.nom_var = tk.StringVar(value="10")
        self.csv_var = tk.StringVar(
            value=os.path.join(DATA_DIR,
                               f"ee_force_{datetime.now():%Y%m%d_%H%M%S}.csv"))
        self.csv_var.trace_add("write", self._on_csv_var_write)

        lab("方向 (基座系)"); ttk.Combobox(
            frm, textvariable=self.dir_var, values=sorted(core.DIRECTIONS),
            state="readonly", width=8).grid(row=r - 1, column=1, sticky="w", padx=4)
        lab("位姿预设 (只填姿态/方向)")
        self.preset_combo = ttk.Combobox(
            frm, textvariable=self.preset_var,
            values=["自定义"] + [p["name"] for p in POSE_PRESETS],
            state="readonly", width=30)
        self.preset_combo.grid(row=r - 1, column=1, sticky="w", padx=4)
        self.preset_combo.bind("<<ComboboxSelected>>", self._on_preset)
        ttk.Label(frm, textvariable=self.preset_note_var, foreground="#666",
                  justify="left", wraplength=560).grid(
                      row=r - 1, column=2, columnspan=2, sticky="w", padx=4)
        lab("目标姿态 (移动用; 开始测试不回零)"); ent(self.pose_var, 42)
        self.btn_move_pose = ttk.Button(
            frm, text="移动到姿态", command=self._move_pose)
        self.btn_move_pose.grid(row=r - 1, column=2, padx=4, pady=2)
        self.btn_read_pose = ttk.Button(
            frm, text="读取当前", command=self._read_pose)
        self.btn_read_pose.grid(row=r - 1, column=3, padx=4, pady=2)
        lab("抓握点 x,y,z (法兰系, m)"); ent(self.tcp_var, 20)
        lab("基线时长 s"); ent(self.base_var, 8)
        lab("采样率 Hz"); ent(self.hz_var, 8)
        lab("可观测性标称力 N"); ent(self.nom_var, 8)
        lab("CSV 路径 (默认每次测试新建)"); ent(self.csv_var, 66)
        ttk.Button(frm, text="浏览", command=self._browse_csv).grid(
            row=r - 1, column=2, padx=4)

        btns = ttk.Frame(self.test_tab)
        btns.pack(fill="x", **pad)
        self.event_only_var = tk.BooleanVar(value=False)
        self.peak_only_var = tk.BooleanVar(value=True)
        self.peak_window_var = tk.BooleanVar(value=True)
        self.btn_enable = ttk.Button(btns, text="使能", command=self._enable)
        self.btn_enable.pack(side="left", padx=3)
        self.btn_home = ttk.Button(btns, text="回零", command=self._home)
        self.btn_home.pack(side="left", padx=3)
        self.btn_start = ttk.Button(btns, text="▶ 开始测试 (当前位姿)",
                                    command=self._start)
        self.btn_start.pack(side="left", padx=12)
        self.btn_stop = ttk.Button(btns, text="■ 停止", command=self._stop,
                                    state="disabled")
        self.btn_stop.pack(side="left", padx=3)
        self.btn_disable = ttk.Button(btns, text="失能", command=self._disable)
        self.btn_disable.pack(side="left", padx=3)
        self.chk_event = ttk.Checkbutton(
            btns, text="只记录显著变化帧", variable=self.event_only_var)
        self.chk_event.pack(side="left", padx=10)
        self.chk_peak = ttk.Checkbutton(
            btns, text="只记峰值帧", variable=self.peak_only_var)
        self.chk_peak.pack(side="left", padx=6)
        self.chk_peak_window = ttk.Checkbutton(
            btns, text=f"峰窗口中值({PEAK_WINDOW}帧)",
            variable=self.peak_window_var)
        self.chk_peak_window.pack(side="left", padx=6)

        mid = ttk.Frame(self.test_tab)
        mid.pack(fill="both", expand=True, **pad)
        mid.columnconfigure(0, minsize=300)
        mid.columnconfigure(1, minsize=220)
        mid.columnconfigure(2, weight=1)
        mid.rowconfigure(1, weight=1)

        self.result_var = tk.StringVar(value="末端合力(自动): —")
        tk.Label(mid, textvariable=self.result_var, anchor="w",
                 font=(self.ui_font, 12, "bold"), fg="#003").grid(
            row=0, column=0, columnspan=3, sticky="ew", pady=(0, 4))

        live = ttk.LabelFrame(mid, text="实时")
        live.grid(row=1, column=0, sticky="nsew", padx=(0, 6))
        live.columnconfigure(1, weight=1)
        self.live_vars = {}
        fields = [("Fx", "0.000"), ("Fy", "0.000"), ("Fz", "0.000"),
                  ("|F|", "0.000"), ("F·u", "0.000"), ("F⊥", "0.000"),
                  ("残差 RMS", "0.000"), ("dq_max", "0.000"),
                  ("valid", "-"), ("cond", "-"), ("σ_par", "-")]
        for i, (k, v) in enumerate(fields):
            ttk.Label(live, text=k, width=10, anchor="e").grid(
                row=i, column=0, sticky="e", padx=(4, 2), pady=1)
            var = tk.StringVar(value=v)
            self.live_vars[k] = var
            ttk.Label(live, textvariable=var, width=12, anchor="w",
                      font=(self.mono_font, 12)).grid(
                row=i, column=1, sticky="w", padx=(2, 4))

        gauge = ttk.LabelFrame(mid, text="拉力计读数")
        gauge.grid(row=1, column=1, sticky="nsew", padx=(0, 6))
        self.gauge_var = tk.StringVar(value="")
        ttk.Entry(gauge, textvariable=self.gauge_var, width=14).pack(
            padx=6, pady=6)
        ttk.Button(gauge, text="记录读数", command=self._record_gauge).pack(
            padx=6, pady=2)
        self.lbl_gauge = ttk.Label(gauge, text="(空)")
        self.lbl_gauge.pack(padx=6, pady=4)
        ttk.Label(gauge, text="读数会写入后续采样行",
                  foreground="#666", wraplength=190).pack(padx=6, pady=(0, 2))
        ttk.Separator(gauge, orient="horizontal").pack(fill="x", padx=6, pady=4)
        ttk.Label(gauge, text="本次结果", font=(self.ui_font, 11, "bold")).pack(
            anchor="w", padx=6)
        self.final_var = tk.StringVar(value="尚未测试")
        ttk.Label(gauge, textvariable=self.final_var, anchor="w", justify="left",
                  wraplength=190, font=(self.mono_font, 10)).pack(
            fill="x", padx=6, pady=(2, 4))

        right = ttk.Frame(mid)
        right.grid(row=1, column=2, sticky="nsew")
        cols = ("t", "valid", "Fx", "Fy", "Fz", "Fn", "Fpar", "dq", "gauge")
        self.tree = ttk.Treeview(right, columns=cols, show="headings", height=8)
        widths = dict(t=60, valid=45, Fx=65, Fy=65, Fz=65, Fn=65,
                      Fpar=65, dq=65, gauge=70)
        for c in cols:
            self.tree.heading(c, text=c)
            self.tree.column(c, width=widths[c], minwidth=40,
                             anchor="e", stretch=True)
        self.tree.pack(fill="both", expand=True)
        self.tree.tag_configure("event", background="#e6f4e6")
        state = ttk.LabelFrame(
            self.test_tab, text="机械臂状态对比 (起点 / 上次 / 拉动后复位)")
        state.pack(fill="x", padx=8, pady=(0, 4))
        self.state_pre_var = tk.StringVar(value="起点: -")
        self.state_prev_var = tk.StringVar(value="与上次起点: -")
        self.state_post_var = tk.StringVar(value="拉动后复位: -")
        for var in (self.state_pre_var, self.state_prev_var,
                    self.state_post_var):
            ttk.Label(state, textvariable=var, anchor="w",
                      justify="left", wraplength=1050,
                      font=(self.mono_font, 10)).pack(
                          fill="x", padx=6, pady=1)
        ttk.Button(state, text="记录当前状态 (松手回位后)",
                   command=self._record_state).pack(
                       anchor="e", padx=6, pady=(0, 3))
        self.log = ScrolledText(self.test_tab, height=5, state="disabled",
                                font=(self.ui_font, 12))
        self.log.pack(fill="x", expand=False, padx=8, pady=(0, 8))

        self._build_results_tab()

    # ---- 结果记录页 ----
    def _build_results_tab(self):
        head = ttk.Frame(self.results_tab)
        head.pack(fill="x", padx=10, pady=(8, 4))
        ttk.Label(head, text="测试结果记录",
                  font=(self.ui_font, 13, "bold")).pack(side="left")
        ttk.Button(head, text="导出 CSV",
                   command=self._export_history).pack(side="right", padx=4)
        ttk.Button(head, text="清空",
                   command=self._clear_history).pack(side="right", padx=4)
        ttk.Button(head, text="删除记录",
                   command=self._delete_selected_history).pack(
                       side="right", padx=4)
        ttk.Button(head, text="编辑方向",
                   command=self._edit_selected_gauge_direction).pack(
                       side="right", padx=4)
        ttk.Button(head, text="编辑读数",
                   command=self._edit_selected_gauge).pack(side="right", padx=4)
        ttk.Label(
            self.results_tab,
            text=("每次测试结束自动记录 |F| 和测试位姿；双击“拉力计 (N)”列"
                  "输入读数，双击“拉力计方向”列输入实际拉力方向，回车或失焦"
                  "后保存。选中行后按 Delete 或点“删除记录”可删除。"
                  "历史保存到 force_history.json。"),
            foreground="#666", wraplength=1050).pack(
            fill="x", padx=10, pady=(0, 4))

        frame = ttk.Frame(self.results_tab)
        frame.pack(fill="both", expand=True, padx=10, pady=(0, 4))
        cols = ("idx", "time", "pose", "direction", "gauge_dir",
                "mode", "Fnorm", "gauge", "error", "rel")
        self._history_columns = cols
        style = ttk.Style(self.root)
        style.configure("History.Treeview", font=(self.ui_font, 12),
                        rowheight=26)
        style.configure("History.Treeview.Heading",
                        font=(self.ui_font, 12, "bold"))
        self.history_tree = ttk.Treeview(
            frame, columns=cols, show="headings", style="History.Treeview")
        headings = {"idx": "#", "time": "时间", "pose": "测试位姿 (rad)",
                    "direction": "所选方向", "gauge_dir": "拉力计方向",
                    "mode": "模式", "Fnorm": "|F| (N)",
                    "gauge": "拉力计 (N)", "error": "误差 (N)",
                    "rel": "相对误差"}
        widths = {"idx": 40, "time": 145, "pose": 300, "direction": 70,
                  "gauge_dir": 120, "mode": 65, "Fnorm": 85,
                  "gauge": 105, "error": 85, "rel": 85}
        for c in cols:
            self.history_tree.heading(c, text=headings[c])
            self.history_tree.column(
                c, width=widths[c], minwidth=40,
                anchor=("w" if c == "pose" else
                        "center" if c in ("idx", "direction", "gauge_dir",
                                          "mode") else "e"),
                stretch=(c in ("time", "pose")))
        scroll = ttk.Scrollbar(frame, orient="vertical",
                               command=self.history_tree.yview)
        hscroll = ttk.Scrollbar(frame, orient="horizontal",
                                command=self.history_tree.xview)
        self.history_tree.configure(yscrollcommand=scroll.set,
                                    xscrollcommand=hscroll.set)
        hscroll.pack(side="bottom", fill="x")
        self.history_tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        self.history_tree.bind("<Double-1>", self._begin_history_edit)
        self.history_tree.bind(
            "<Delete>", lambda _e: self._delete_selected_history())
        ttk.Label(self.results_tab, text=HISTORY_PATH,
                  foreground="#888").pack(fill="x", padx=10, pady=(0, 6))

    @staticmethod
    def _parse_num(text):
        match = re.search(r"[-+]?\d+(?:\.\d+)?", str(text or ""))
        return float(match.group()) if match else None

    def _recalc_history(self, rec):
        gauge = self._parse_num(rec.get("gauge"))
        if gauge is None:
            rec["error"] = None
            rec["rel"] = None
            return
        error = float(rec["Fnorm"]) - gauge
        rec["error"] = error
        rec["rel"] = (error / gauge * 100.0) if gauge != 0 else None

    def _history_values(self, i):
        rec = self.history[i]
        self._recalc_history(rec)
        gauge = rec.get("gauge", "")
        if isinstance(gauge, float):
            gauge = f"{gauge:.3f}"
        error = rec.get("error")
        rel = rec.get("rel")
        mode = {"peak": "峰值", "median": "中值",
                "peak_window": "峰窗口中值"}.get(
            rec.get("mode", ""), rec.get("mode", ""))
        q0 = rec.get("q0") or []
        pose = (", ".join(f"{float(v):.3f}" for v in q0)
                if len(q0) == 7 else "-")
        return (
            i + 1,
            rec.get("time", ""),
            pose,
            rec.get("direction", ""),
            rec.get("gauge_direction", ""),
            mode,
            f"{float(rec['Fnorm']):.3f}",
            gauge,
            f"{error:+.3f}" if error is not None else "-",
            f"{rel:+.1f}%" if rel is not None else "-",
        )

    def _insert_history_row(self, i):
        self.history_tree.insert("", "end", iid=str(i),
                                 values=self._history_values(i))

    def _refresh_history_row(self, i):
        if self.history_tree.exists(str(i)):
            self.history_tree.item(str(i), values=self._history_values(i))

    def _load_history(self):
        try:
            with open(HISTORY_PATH, encoding="utf-8") as f:
                doc = json.load(f)
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:
            self._log(f"读取历史失败: {exc}")
            return
        if not isinstance(doc, list):
            self._log("历史文件格式不对: 顶层不是数组")
            return
        for rec in doc:
            if not isinstance(rec, dict) or "Fnorm" not in rec:
                continue
            self.history.append(rec)
            self._insert_history_row(len(self.history) - 1)
        if self.history:
            self.history_tree.see(str(len(self.history) - 1))
        # 旧版本每次测试复用同一个 CSV 路径, 后一次会覆盖前一次.
        # 这里只提示, 不修改历史; 新版本已改为每次测试新建文件.
        shared = {}
        for rec in self.history:
            path = str(rec.get("csv") or "")
            if path:
                shared[path] = shared.get(path, 0) + 1
        shared = {p: n for p, n in shared.items() if n > 1}
        if shared:
            path, n = max(shared.items(), key=lambda kv: kv[1])
            self._log(
                f"注意: 历史中有 {n} 条记录指向同一 CSV "
                f"({os.path.basename(path)}); 旧版本会覆盖文件, "
                "这些测试的逐帧原始数据可能已丢失。")

    def _save_history(self):
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            tmp = HISTORY_PATH + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(self.history, f, ensure_ascii=False, indent=2)
                f.write("\n")
            os.replace(tmp, HISTORY_PATH)
        except OSError as exc:
            self._log(f"写历史失败: {exc}")

    def _add_history_result(self, p):
        test_id = str(p.get("test_id") or p.get("csv_path") or "")
        if test_id and any(str(r.get("test_id", "")) == test_id
                           for r in self.history):
            return
        gauge = p.get("gauge")
        rec = {
            "test_id": test_id,
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "direction": p.get("direction", ""),
            # 测试位姿(基线 q0) 与加载位姿(峰值帧 q1); 后续可追溯
            "q0": [float(v) for v in (p.get("q0") or [])],
            "q1": [float(v) for v in (p.get("q1") or [])],
            # 拉力计实际拉力方向: 由操作者手动填写, 默认留空
            "gauge_direction": "",
            "mode": p.get("mode", ""),
            "Fnorm": float(p.get("Fnorm", 0.0)),
            "gauge": "" if gauge is None else f"{float(gauge):.3f}",
            "error": None,
            "rel": None,
            "csv": p.get("csv_path", ""),
        }
        self._recalc_history(rec)
        self.history.append(rec)
        self._insert_history_row(len(self.history) - 1)
        self.history_tree.see(str(len(self.history) - 1))
        self._save_history()

    def _edit_selected_gauge(self):
        selection = self.history_tree.selection()
        if not selection:
            messagebox.showinfo("选择记录", "先在结果表里选中一行。")
            return
        iid = selection[0]
        try:
            i = int(iid)
            rec = self.history[i]
        except (IndexError, ValueError):
            return
        value = simpledialog.askstring(
            "拉力计读数", "输入拉力计读数 (N):",
            initialvalue=str(rec.get("gauge", "")), parent=self.root)
        if value is None:
            return
        rec["gauge"] = value.strip()
        self._recalc_history(rec)
        self._refresh_history_row(i)
        self._save_history()

    def _edit_selected_gauge_direction(self):
        selection = self.history_tree.selection()
        if not selection:
            messagebox.showinfo("选择记录", "先在结果表里选中一行。")
            return
        iid = selection[0]
        try:
            i = int(iid)
            rec = self.history[i]
        except (IndexError, ValueError):
            return
        value = simpledialog.askstring(
            "拉力计方向", "输入拉力计实际拉力方向 (如 +y、-x、0,1,0):",
            initialvalue=str(rec.get("gauge_direction", "")), parent=self.root)
        if value is None:
            return
        rec["gauge_direction"] = value.strip()
        self._refresh_history_row(i)
        self._save_history()

    def _begin_history_edit(self, event):
        if self.history_tree.identify("region", event.x, event.y) != "cell":
            return
        colid = self.history_tree.identify_column(event.x)
        try:
            key = self._history_columns[int(colid.lstrip("#")) - 1]
        except (ValueError, IndexError):
            return
        if key not in ("gauge", "gauge_dir"):
            return
        iid = self.history_tree.identify_row(event.y)
        if not iid:
            return
        bbox = self.history_tree.bbox(iid, colid)
        if not bbox:
            return
        self._cancel_cell_edit()
        x, y, w, h = bbox
        entry = ttk.Entry(self.history_tree,
                          justify="right" if key == "gauge" else "left")
        entry.place(x=x, y=y, width=w, height=h)
        rec = self.history[int(iid)]
        initial = (rec.get("gauge", "") if key == "gauge"
                   else rec.get("gauge_direction", ""))
        entry.insert(0, str(initial))
        entry.select_range(0, "end")
        entry.focus_set()
        entry.bind("<Return>",
                   lambda _e: self._commit_cell_edit(iid, entry, key))
        entry.bind("<FocusOut>",
                   lambda _e: self._commit_cell_edit(iid, entry, key))
        entry.bind("<Escape>", lambda _e: self._cancel_cell_edit())
        self._history_editor = entry

    def _commit_cell_edit(self, iid, entry, key):
        if self._history_editor is not entry:
            return
        text = entry.get().strip()
        self._history_editor = None
        entry.destroy()
        try:
            rec = self.history[int(iid)]
        except (IndexError, ValueError):
            return
        if key == "gauge":
            rec["gauge"] = text
            self._recalc_history(rec)
        else:
            rec["gauge_direction"] = text
        self._refresh_history_row(int(iid))
        self._save_history()

    def _cancel_cell_edit(self):
        if self._history_editor is not None:
            self._history_editor.destroy()
            self._history_editor = None

    def _rebuild_history_tree(self, focus: int | None = None):
        """按 self.history 重建表格；行的 iid 始终等于列表下标。"""
        for iid in self.history_tree.get_children():
            self.history_tree.delete(iid)
        for i, _rec in enumerate(self.history):
            self._insert_history_row(i)
        if focus is not None and 0 <= focus < len(self.history):
            self.history_tree.selection_set(str(focus))
            self.history_tree.focus(str(focus))
            self.history_tree.see(str(focus))

    def _delete_selected_history(self):
        selection = self.history_tree.selection()
        if not selection:
            messagebox.showinfo("选择记录", "先在结果表里选中要删除的行。")
            return
        try:
            indexes = sorted({int(iid) for iid in selection})
        except ValueError:
            return
        indexes = [i for i in indexes if 0 <= i < len(self.history)]
        if not indexes:
            return

        if len(indexes) == 1:
            rec = self.history[indexes[0]]
            detail = (f"时间: {rec.get('time', '-')}\n"
                      f"|F|: {float(rec.get('Fnorm', 0.0)):.3f} N")
            question = (f"删除这条测试记录？\n\n{detail}\n\n"
                        "历史文件会同步更新。")
        else:
            question = (f"删除选中的 {len(indexes)} 条记录？\n\n"
                        "历史文件会同步更新。")
        if not messagebox.askyesno("删除记录", question):
            return

        self._cancel_cell_edit()
        drop = set(indexes)
        # 行的 iid 就是 self.history 的下标；删掉一条后后面的行都会前移，
        # 所以必须整表重建，不能只删掉 Treeview 里的那一行。
        self.history = [rec for i, rec in enumerate(self.history)
                        if i not in drop]
        focus = min(indexes[0], len(self.history) - 1)
        self._rebuild_history_tree(focus if focus >= 0 else None)
        self._save_history()
        self._log(f"已删除 {len(indexes)} 条测试结果记录")

    def _clear_history(self):
        if not self.history:
            return
        if not messagebox.askyesno(
                "清空历史", "清空所有测试结果记录？历史文件也会被清空。"):
            return
        self._cancel_cell_edit()
        self.history = []
        for iid in self.history_tree.get_children():
            self.history_tree.delete(iid)
        self._save_history()
        self._log("测试结果记录已清空")

    def _export_history(self):
        if not self.history:
            messagebox.showinfo("没有记录", "还没有测试结果。")
            return
        path = filedialog.asksaveasfilename(
            initialdir=DATA_DIR, defaultextension=".csv",
            initialfile=f"force_history_{datetime.now():%Y%m%d_%H%M%S}.csv",
            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time"]
                           + [f"pose_j{i + 1}_rad" for i in range(7)]
                           + ["direction", "gauge_direction", "mode",
                              "Fnorm_N", "gauge_N", "error_N",
                              "rel_percent", "csv"])
                for rec in self.history:
                    self._recalc_history(rec)
                    q0 = rec.get("q0") or []
                    pose = ([f"{float(v):.6f}" for v in q0]
                            if len(q0) == 7 else [""] * 7)
                    w.writerow([rec.get("time", "")]
                               + pose
                               + [rec.get("direction", ""),
                                  rec.get("gauge_direction", ""),
                                  rec.get("mode", ""),
                                  f"{float(rec['Fnorm']):.6f}",
                                  rec.get("gauge", ""),
                                  "" if rec.get("error") is None
                                  else f"{rec['error']:.6f}",
                                  "" if rec.get("rel") is None
                                  else f"{rec['rel']:.3f}",
                                  rec.get("csv", "")])
        except OSError as exc:
            messagebox.showerror("导出失败", str(exc))
            return
        self._log(f"测试结果记录已导出: {path}")

    # ---- GUI 事件 ----
    def _busy_ui(self, busy: bool):
        self._busy = busy
        self.btn_connect.configure(state="disabled" if busy else "normal")
        self.btn_disconnect.configure(
            state="normal" if (self._connected and not busy) else "disabled")
        act = "normal" if (self._connected and not busy
                            and not self._recording) else "disabled"
        self.btn_enable.configure(state=act)
        self.btn_home.configure(state=act)
        self.btn_move_pose.configure(state=act)
        self.btn_read_pose.configure(state=act)
        self.btn_joint.configure(state=act)
        self.btn_start.configure(state=act)
        self.btn_disable.configure(state=act)
        self.btn_stop.configure(state="normal" if self._recording else "disabled")

    def _connect(self):
        self.worker.submit("connect", port=self.port_var.get().strip())

    def _enable(self):
        self.worker.submit("enable")

    def _home(self):
        self.worker.submit("home")

    def _move_pose(self):
        txt = self.pose_var.get().strip()
        if txt.lower() == "home":
            pose = None
        else:
            try:
                pose = [float(v) for v in txt.replace(" ", "").split(",")]
            except ValueError:
                messagebox.showerror("姿态错误", "输入 home 或 7 个逗号分隔的关节角")
                return
            if len(pose) != 7:
                messagebox.showerror("姿态错误", f"需要 7 个关节角, 收到 {len(pose)} 个")
                return
        self.worker.submit("move_pose", pose=pose)

    def _read_pose(self):
        self.worker.submit("read_pose")

    def _on_preset(self, _event=None):
        """选预设: 只填目标姿态和方向, 不移动机械臂。"""
        name = self.preset_var.get()
        preset = next((p for p in POSE_PRESETS if p["name"] == name), None)
        if preset is None:
            self.preset_note_var.set("")
            return
        q = preset["q"]
        self._applying_preset = True
        try:
            self.pose_var.set(
                q if isinstance(q, str)
                else ", ".join(f"{v:.4f}" for v in q))
        finally:
            self._applying_preset = False
        if preset.get("direction"):
            self.dir_var.set(preset["direction"])
        self.preset_note_var.set(
            preset.get("note", "") + "  ｜ 先点【移动到姿态】再开始测试")

    def _on_pose_edit(self, *_):
        """手动改目标姿态时, 预设回到“自定义”。"""
        if getattr(self, "_applying_preset", False):
            return
        if self.preset_var.get() != "自定义":
            self.preset_var.set("自定义")
            self.preset_note_var.set("")

    def _open_joint_control(self):
        if not self._connected:
            messagebox.showinfo("未连接", "先连接机械臂。", parent=self.root)
            return
        if self.joint_win is not None:
            self.joint_win.win.lift()
            self.joint_win.win.focus_force()
            return
        self.joint_win = JointControlWindow(self)
        self.joint_win.set_connected(True)

    def _disable(self):
        if not messagebox.askyesno(
                "确认失能", "失能后位置环不再托住臂; 回零舒展姿可能下坠。\n"
                            "确定失能?"):
            return
        self.worker.submit("disable")

    def _disconnect(self):
        if not self._connected:
            return
        if self._recording:
            if not messagebox.askyesno(
                    "断开", "正在记录。停止并保存后断开?"):
                return
            self.worker.submit("stop")
        else:
            if not messagebox.askyesno(
                    "断开", "断开只关闭串口; 臂保持当前使能持位。\n确定断开?"):
                return
        self.worker.submit("disconnect")

    def _on_csv_var_write(self, *_):
        """用户手动改写路径 -> 停止自动命名; 程序内写回由 guard 屏蔽。"""
        if not self._csv_var_guard:
            self._csv_auto = False

    def _set_csv_var(self, path: str):
        self._csv_var_guard = True
        try:
            self.csv_var.set(path)
        finally:
            self._csv_var_guard = False

    def _resolve_csv_path(self) -> str:
        """每次测试开始前解析本次 CSV 路径。

        - 自动模式(默认/清空输入框): 用当前时间新建 ee_force_<timestamp>.csv
        - 手动模式(用户输入/浏览): 尊重用户路径, 但文件已存在时自动加 _2/_3…
        """
        path = self.csv_var.get().strip()
        if not path:
            self._csv_auto = True
        if self._csv_auto:
            path = csv_paths.claim_path(
                csv_paths.new_csv_path(DATA_DIR), self._reserved_csv)
            self._set_csv_var(path)
            return path
        new_path = csv_paths.claim_path(path, self._reserved_csv)
        if new_path != path:
            self._log(f"CSV 路径已被使用，自动换名: "
                      f"{os.path.basename(new_path)}")
            self._set_csv_var(new_path)
        return new_path

    def _browse_csv(self):
        path = filedialog.asksaveasfilename(
            initialdir=DATA_DIR, defaultextension=".csv",
            filetypes=[("CSV", "*.csv")])
        if path:
            self._csv_auto = False
            self._set_csv_var(path)

    def _record_gauge(self):
        val = self.gauge_var.get().strip()
        self.worker.submit("gauge", value=val)
        self.lbl_gauge.configure(text=val or "(空)")

    def _record_state(self):
        """松手回位后手动采一次状态, 与本次测试起点/上次起点对比。"""
        if not self._connected:
            messagebox.showinfo("状态快照", "先连接机械臂。")
            return
        if self._recording:
            messagebox.showinfo(
                "状态快照", "记录中：先停止测试, 松手回位后再记录。")
            return
        self.worker.submit("snapshot")

    def _start(self):
        try:
            direction = self.dir_var.get()
            tcp = [float(v) for v in self.tcp_var.get().replace(" ", "").split(",")]
            if len(tcp) != 3:
                raise ValueError("抓握点需要 3 个数")
            baseline_s = float(self.base_var.get())
            sample_hz = float(self.hz_var.get())
            nominal_force = float(self.nom_var.get())
            # 参数都通过后再占用路径, 避免参数错误也消耗一个文件名
            csv_path = self._resolve_csv_path()
            cfg = dict(direction=direction, tcp=tcp,
                       baseline_s=baseline_s,
                       sample_hz=sample_hz,
                       nominal_force=nominal_force,
                       event_only=bool(self.event_only_var.get()),
                       peak_only=bool(self.peak_only_var.get()),
                       peak_window=bool(self.peak_window_var.get()),
                       csv=csv_path)
            if not cfg["csv"]:
                raise ValueError("CSV 路径不能为空")
        except Exception as exc:          # noqa: BLE001
            messagebox.showerror("参数错误", str(exc))
            return
        self._rows = 0
        for item in self.tree.get_children():
            self.tree.delete(item)
        self.final_var.set("测试中……")
        self.result_var.set("末端合力(自动): 采基线……")
        self.state_pre_var.set("起点: 采基线……")
        self.state_prev_var.set("与上次起点: -")
        self.state_post_var.set("拉动后复位: -")
        self.worker.submit("start", **cfg)
        self._recording = True
        self._busy_ui(True)
        self.btn_stop.configure(state="normal", text="■ 停止")

    def _stop(self):
        self.worker.submit("stop")

    def _on_close(self):
        if self._recording:
            if not messagebox.askyesno("退出", "正在记录。停止并退出?"):
                return
        if not messagebox.askyesno(
                "退出", "退出后臂会保持当前使能持位。\n确定退出?"):
            return
        self.worker.submit("quit")
        self.root.after(300, self.root.destroy)

    # ---- worker -> GUI ----
    def _log(self, text: str):
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            with open(LOG_PATH, "a", encoding="utf-8") as f:
                f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + text + "\n")
        except OSError:
            pass
        self.log.configure(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _reload_log(self, txt):
        try:
            with open(LOG_PATH, encoding="utf-8") as f:
                content = f.read()
        except OSError as exc:
            content = f"(无法读取日志: {exc})"
        txt.configure(state="normal")
        txt.delete("1.0", "end")
        txt.insert("end", content)
        txt.see("end")
        txt.configure(state="disabled")

    def _show_log(self):
        win = tk.Toplevel(self.root)
        win.title("日志 - " + LOG_PATH)
        win.geometry("900x600")
        txt = ScrolledText(win, font=(self.ui_font, 12))
        txt.pack(fill="both", expand=True)
        self._reload_log(txt)
        bar = ttk.Frame(win)
        bar.pack(fill="x")
        ttk.Button(bar, text="刷新",
                   command=lambda: self._reload_log(txt)).pack(
            side="left", padx=6, pady=4)
        ttk.Button(bar, text="关闭", command=win.destroy).pack(
            side="left", padx=6, pady=4)
        ttk.Label(bar, text=LOG_PATH).pack(side="left", padx=10)

    def _poll(self):
        try:
            while True:
                kind, p = self.ui_q.get_nowait()
                if kind == "status":
                    self._log(p.get("text", ""))
                elif kind == "error":
                    self._log("错误: " + p.get("text", ""))
                    if p.get("traceback"):
                        self._log(p["traceback"])
                elif kind == "warn":
                    self._log("⚠ " + p.get("text", ""))
                elif kind == "busy":
                    self._busy_ui(p.get("busy", False))
                    if p.get("text"):
                        self._log(p["text"])
                elif kind == "connected":
                    self._connected = True
                    self.lbl_conn.configure(
                        text=f"已连接 {p.get('firmware')}", foreground="#080")
                    self.lbl_mode.configure(text=f"mode={p.get('mode')}")
                    self._enabled = bool(p.get("enabled"))
                    self._busy_ui(False)
                    if self.joint_win is not None:
                        self.joint_win.set_connected(True)
                        self.worker.submit("joint_info")
                elif kind == "enabled":
                    self._enabled = bool(p.get("enabled"))
                elif kind == "pose_now":
                    self.pose_var.set(
                        ", ".join(f"{v:.4f}" for v in p.get("q", [])))
                elif kind == "joint_info":
                    if self.joint_win is not None:
                        self.joint_win.update_info(
                            p.get("q", []), p.get("qmin", []), p.get("qmax", []))
                elif kind == "pre_state":
                    self.state_pre_var.set(_fmt_state("起点", p.get("state")))
                    d = p.get("delta")
                    self.state_prev_var.set(
                        _fmt_state_delta("与上次起点", d) if d
                        else "与上次起点: 首次测试, 无参考")
                    self._log(_fmt_state("起点", p.get("state")))
                    if d is not None:
                        self._log(_fmt_state_delta("与上次起点", d))
                elif kind == "post_state":
                    self.state_post_var.set(
                        _fmt_state("拉动后复位", p.get("state")))
                    d = p.get("delta")
                    self._log(_fmt_state("拉动后复位", p.get("state")))
                    if d is not None:
                        self._log(_fmt_state_delta("复位 vs 起点", d))
                elif kind == "baseline":
                    self.live_vars["cond"].set(f"{p.get('cond', 0):.1f}")
                    self.live_vars["σ_par"].set(f"{p.get('sigma_par', 0):.3f}")
                    self.result_var.set("末端合力(自动): 已采基线, 等待拉……")
                    self.final_var.set("测试中……")
                    obs = "可观测" if p.get("observable") else "不可观测"
                    self._log(f"基线: q={['%.4f' % v for v in p.get('q', [])]}")
                    self._log(f"基线 spread={['%.3f' % v for v in p.get('spread', [])]}")
                    self._log(f"可观测性: {obs}, n_above_fric={p.get('n_fric')}")
                    pred = p.get("pred") or []
                    fric = getattr(core, "FRICTION_NM", ())
                    if pred and fric:
                        self._log("  关节  预力矩(N·m)  2×摩擦(N·m)  是否出死区")
                        for i, (v, f) in enumerate(zip(pred, fric), 1):
                            self._log(f"  J{i}   {v:+9.3f}   {2 * f:9.3f}   "
                                      f"{'✓' if abs(v) > 2 * f else '·'}")
                    dirs = p.get("directions") or []
                    if dirs:
                        self._log("  方向可观测性: " + " | ".join(
                            f"{d['direction']} n={d['n_fric']} "
                            f"σ={d['sigma_par']:.3f}" for d in dirs))
                elif kind == "recording":
                    self._recording = bool(p.get("active"))
                    if self._recording:
                        self._log(f"记录中 -> {p.get('csv')}")
                        self.btn_stop.configure(state="normal")
                    else:
                        self.btn_stop.configure(state="disabled")
                        self._busy_ui(False)
                elif kind == "sample":
                    self.live_vars["Fx"].set(f"{p['F'][0]:+.3f}")
                    self.live_vars["Fy"].set(f"{p['F'][1]:+.3f}")
                    self.live_vars["Fz"].set(f"{p['F'][2]:+.3f}")
                    self.live_vars["|F|"].set(f"{p['Fn']:.3f}")
                    self.live_vars["F·u"].set(f"{p['Fpar']:+.3f}")
                    self.live_vars["F⊥"].set(f"{p['Fperp']:.3f}")
                    self.live_vars["残差 RMS"].set(f"{p['rms']:.3f}")
                    self.live_vars["dq_max"].set(f"{p['dq_max']:.3f}")
                    if p.get("event"):
                        self.live_vars["valid"].set("事件")
                    elif p["valid"]:
                        self.live_vars["valid"].set("有效")
                    else:
                        self.live_vars["valid"].set("动态/无效")
                    self.live_vars["cond"].set(f"{p['cond']:.1f}")
                    self.lbl_mode.configure(text=f"mode={p.get('mode')}")
                    fmed = p.get("Fmed")
                    peak_txt = ""
                    if (p.get("peak_norm") is not None
                            and math.isfinite(float(p["peak_norm"]))):
                        peak_txt = f"  |  峰值 |F|={p['peak_norm']:.3f} N"
                    if fmed is not None:
                        self.result_var.set(
                            f"末端合力(自动): 当前 |F|={p['Fn']:.3f} N  |  "
                            f"事件帧中值 |F|={p['Fmed_norm']:.3f} N, "
                            f"均值 |F|={p['Favg_norm']:.3f} N  "
                            f"(n={p['n_event']})" + peak_txt)
                    else:
                        self.result_var.set(
                            f"末端合力(自动): 当前 |F|={p['Fn']:.3f} N  |  "
                            f"当前帧无显著事件  (n_event={p['n_event']})"
                            + peak_txt)
                    ev = "事件" if p.get("event") else ("有效" if p["valid"] else "动态")
                    self.tree.insert(
                        "", 0,
                        values=(f"{p['t']:.2f}", ev,
                                f"{p['F'][0]:+.2f}", f"{p['F'][1]:+.2f}",
                                f"{p['F'][2]:+.2f}", f"{p['Fn']:.2f}",
                                f"{p['Fpar']:+.2f}", f"{p['dq_max']:.3f}",
                                p.get("gauge", "")),
                        tags=("event",) if p.get("event") else ())
                    self._rows += 1
                    for child in self.tree.get_children()[60:]:
                        self.tree.delete(child)
                elif kind == "gauge_saved":
                    self.lbl_gauge.configure(text=p.get("value") or "(空)")
                elif kind == "saved":
                    self._log(f"已保存: {p.get('path')} / {p.get('meta')}")
                elif kind == "result":
                    mode = p.get("mode", "median")
                    peak = p.get("peak")
                    label = {"peak": "峰值帧",
                             "peak_window": "峰窗口中值",
                             "median": "事件帧中值"}.get(mode, mode)
                    self._log("===== 本次测试结果 =====")
                    self._log(
                        f"{label}: F=({p['F'][0]:+.3f}, "
                        f"{p['F'][1]:+.3f}, {p['F'][2]:+.3f}), "
                        f"|F|={p['Fnorm']:.3f} N, n={p['n']}, "
                        f"事件总={p['event_total']}")
                    if mode == "peak_window" and p.get("window_t0") is not None:
                        self._log(
                            f"峰窗口: t={p['window_t0']:.2f}.."
                            f"{p['window_t1']:.2f}s, "
                            f"峰帧 t={p['peak_t']:.2f}s, n={p['n']}")
                    self._log(f"{label} 沿所选方向 {p['Fpar']:+.3f} N, "
                              f"垂直所选方向 {p['Fperp']:.3f} N")
                    if peak is not None and mode != "peak":
                        self._log(
                            f"峰值帧: t={peak['t']:.2f}s, "
                            f"score={peak['score']:.1f}, "
                            f"F=({peak['F'][0]:+.3f}, {peak['F'][1]:+.3f}, "
                            f"{peak['F'][2]:+.3f}), |F|={peak['norm']:.3f} N, "
                            f"沿所选方向={peak['Fpar']:+.3f}, "
                            f"垂直所选方向={peak['Fperp']:.3f}")
                    dp = p.get("dynamic_peak")
                    if dp is not None:
                        self._log(
                            f"动态峰值(valid=0): t={dp['t']:.2f}s, "
                            f"|F|={dp['norm']:.3f} N, "
                            f"dq_max={dp['dq_max']:.3f}, "
                            f"饱和={dp['saturated']}, "
                            f"被拒帧={p.get('invalid_event_frames')}")
                        if dp["norm"] - p["Fnorm"] > max(1.0,
                                                         0.1 * p["Fnorm"]):
                            self._log(
                                "⚠ 高力帧被有效门拒绝: 静态结果可能偏低; "
                                "拉到位后请保持不动再读, "
                                "或把动态峰值与拉力计对比")
                    text = (f"末端合力(自动, {label}): |F|={p['Fnorm']:.3f} N, "
                            f"沿所选方向 {p['Fpar']:+.3f} N, "
                            f"垂直所选方向 {p['Fperp']:.3f} N  "
                            f"(n={p['n']}, 事件总={p['event_total']})")
                    lines = [f"{label} |F| = {p['Fnorm']:.3f} N",
                             f"F = ({p['F'][0]:+.3f}, {p['F'][1]:+.3f}, "
                             f"{p['F'][2]:+.3f}) N",
                             f"沿所选方向 = {p['Fpar']:+.3f} N",
                             f"垂直所选方向 = {p['Fperp']:.3f} N",
                             f"n = {p['n']} (事件总 {p['event_total']})"]
                    if dp is not None:
                        lines.append(
                            f"动态峰值(无效帧) |F| = {dp['norm']:.3f} N")
                        text += f"  |  动态峰值 {dp['norm']:.2f} N (valid=0)"
                    if mode != "peak":
                        lines.append(f"均值 |F| = {p['Fnorm_mean']:.3f} N")
                    if peak is not None and mode != "peak":
                        lines.append(f"峰值帧 |F| = {peak['norm']:.3f} N")
                    if p.get("gauge") is not None:
                        err_label = {"peak": "峰值",
                                     "peak_window": "峰窗口中值"}.get(
                                         mode, "中值")
                        self._log(
                            f"拉力计 {p['gauge']:.3f} N, "
                            f"误差({err_label}) {p['err']:+.3f} N"
                            + (f" ({p['rel'] * 100:+.1f}%)"
                               if p.get("rel") is not None else ""))
                        text += f"  |  拉力计 {p['gauge']:.3f} N"
                        lines.append(f"拉力计 = {p['gauge']:.3f} N")
                        lines.append(
                            f"误差({err_label}) = {p['err']:+.3f} N"
                            + (f" ({p['rel'] * 100:+.1f}%)"
                               if p.get("rel") is not None else ""))
                    self.result_var.set(text)
                    self.final_var.set("\n".join(lines))
                    self._add_history_result(p)
                elif kind == "no_result":
                    self.final_var.set("无显著事件帧\n(加大力/保持不动)")
                    self.result_var.set(
                        "末端合力(自动): 无显著力矩事件帧 —— 力太小/一直在动/不可观测")
                    self._log("本次测试无显著事件帧: 力矩变化未过事件阈值, "
                              "或记录期间一直在动")
                elif kind == "disconnected":
                    self._recording = False
                    self._connected = False
                    self._enabled = False
                    self.lbl_conn.configure(text="未连接", foreground="#a00")
                    self.lbl_mode.configure(text="mode=-")
                    if self.joint_win is not None:
                        self.joint_win.set_connected(False)
                    for key in ("Fx", "Fy", "Fz", "|F|", "F·u", "F⊥",
                                "残差 RMS", "dq_max", "valid", "cond", "σ_par"):
                        self.live_vars[key].set("-")
                    self._busy_ui(False)
                    self._log("已断开")
                elif kind == "busy_done":
                    self._busy_ui(False)
        except queue.Empty:
            pass
        self.root.after(100, self._poll)


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
