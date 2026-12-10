"""Firmware `kin.c` 的 FK/Jacobian 封装 —— 不依赖 pinocchio。

为什么需要它:
  SDK 的 `arm.kinematics.jacobian()` 依赖 numpy + pinocchio。这里把固件同一份
  `kin.c` 随包带在 `_kin/`，用 gcc 编成 ctypes 共享库，API 与 SDK 的
  `frame="flange"` 世界系雅可比一致。这样只装 SDK 本身也能算雅可比。

  `test_firmware_model_consistency.py` 已经保证 `kin.c` 与 SDK 随包 URDF 的
  FK/Jacobian 一致；所以这条路径和 `arm.kinematics` 是同一个模型。
  固件运动学模型更新时，需要同步替换 `_kin/kin.c`、`_kin/kin.h`、
  `_kin/kin_model_data.h`。

编译产物放在 `$XDG_CACHE_HOME/litearm-force-accuracy/`（默认
`~/.cache/litearm-force-accuracy/`），不写进安装目录。

工具点:
  `kin_jacobian` 给的是法兰 (ee_link) 处的 6x7 世界系雅可比。
  手抓在法兰前方 `tcp_xyz` (法兰系, 米) 时:
      Jv_tool = Jv_flange + ω × r,  r = R_flange @ tcp_xyz
  与 SDK `_jacobian_array` 的 tool 分支同式。
"""
from __future__ import annotations

import ctypes
import os
import subprocess
import tempfile

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_KIN_INC = os.path.join(_HERE, "_kin")
_KIN_C = os.path.join(_KIN_INC, "kin.c")


def _build_dir() -> str:
    configured = os.environ.get("LITEARM_FORCE_BUILD")
    if configured:
        return configured
    base = os.environ.get("XDG_CACHE_HOME") or os.path.join(
        os.path.expanduser("~"), ".cache")
    path = os.path.join(base, "litearm-force-accuracy")
    try:
        os.makedirs(path, exist_ok=True)
        return path
    except OSError:
        fallback = os.path.join(tempfile.gettempdir(),
                                "litearm-force-accuracy")
        os.makedirs(fallback, exist_ok=True)
        return fallback


_BUILD = _build_dir()
_LIB = os.path.join(_BUILD, "liblitearm_kin.so")

_N = 7
_lib = None


def build(force: bool = False) -> str:
    """编译 `_kin/kin.c` 到缓存目录；返回 .so 路径。"""
    if not os.path.isfile(_KIN_C):
        raise FileNotFoundError(f"找不到随包的 kin.c: {_KIN_C}")
    src_mtime = max(os.path.getmtime(p) for p in (
        _KIN_C,
        os.path.join(_KIN_INC, "kin.h"),
        os.path.join(_KIN_INC, "kin_model_data.h"),
    ) if os.path.isfile(p))
    if (not force and os.path.isfile(_LIB)
            and os.path.getmtime(_LIB) >= src_mtime):
        return _LIB
    os.makedirs(_BUILD, exist_ok=True)
    cmd = ["gcc", "-shared", "-fPIC", "-O2", "-o", _LIB, _KIN_C, "-lm",
           "-I", _KIN_INC]
    try:
        subprocess.run(cmd, check=True, capture_output=True, text=True)
    except FileNotFoundError as exc:
        raise RuntimeError("找不到 gcc；无法编译随包 kin.c") from exc
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(
            f"编译 kin.c 失败:\n{exc.stderr or exc.stdout}") from exc
    return _LIB


def _load():
    global _lib
    if _lib is None:
        lib = ctypes.CDLL(build())
        lib.kin_fk.argtypes = [
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        lib.kin_jacobian.argtypes = [
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        _lib = lib
    return _lib


def _q_array(q) -> ctypes.Array:
    vals = [float(v) for v in q]
    if len(vals) != _N:
        raise ValueError(f"q 需要 {_N} 个, 收到 {len(vals)} 个")
    return (ctypes.c_float * _N)(*vals)


def fk_flange(q):
    """返回 (pos3, R3x3)，法兰在基座系的位姿。"""
    lib = _load()
    cq = _q_array(q)
    pos = (ctypes.c_float * 3)()
    rot = (ctypes.c_float * 9)()
    lib.kin_fk(cq, pos, rot)
    return (np.asarray(pos, dtype=float),
            np.asarray(rot, dtype=float).reshape(3, 3))


def jacobian_flange(q):
    """法兰处的 6x7 世界系几何雅可比。"""
    lib = _load()
    cq = _q_array(q)
    jac = (ctypes.c_float * (6 * _N))()
    lib.kin_jacobian(cq, jac)
    return np.asarray(jac, dtype=float).reshape(6, _N)


def jacobian_tool(q, tcp_xyz=(0.0, 0.0, 0.0)):
    """手抓点处的 6x7 雅可比; tcp_xyz 为法兰系 (m)。"""
    J = jacobian_flange(q)
    r = np.asarray(tcp_xyz, dtype=float)
    if r.shape != (3,):
        raise ValueError("tcp_xyz 需要 3 个数")
    if float(np.linalg.norm(r)) == 0.0:
        return J
    _pos, R = fk_flange(q)
    r_world = R @ r
    Jv = J[:3].copy()
    for i in range(_N):
        Jv[:, i] += np.cross(J[3:, i], r_world)
    return np.vstack((Jv, J[3:]))


def sigma_min(J) -> float:
    sv = np.linalg.svd(np.asarray(J, float), compute_uv=False)
    return float(sv[-1]) if sv.size else 0.0


if __name__ == "__main__":
    # 快速自检: q=0 的 FK/雅可比
    q = [0.0] * 7
    pos, R = fk_flange(q)
    J = jacobian_flange(q)
    print("pos", np.round(pos, 5))
    print("R\n", np.round(R, 5))
    print("J\n", np.round(J, 4))
    print("sigma_min", sigma_min(J), "cond(JvJvT)",
          np.linalg.cond(J[:3] @ J[:3].T))
