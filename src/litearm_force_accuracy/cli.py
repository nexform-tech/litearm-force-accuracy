#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""末端力测试 CLI · 用关节力矩反解末端力 (真机, 需 --go)

仓库: litearm-force-accuracy
流程:
  1) enable -> home (或 --pose 指定姿态) -> 等 0.5~1s 进入稳定持位
  2) 无外力基线: 在持位姿态停驻采样 q0 / tau0
  3) 提示操作者用手/拉力计拉到目标位置, **保持不动**, 回车后采样 q1 / tau1
  4) Δτ = tau1 - tau0, 再减去 G(q1)-G(q0), 解 J_v(q1)ᵀ F = Δτ

⚠ 这是**静态**反解, 不是"拖动示教":
  * 末端必须**按住不动** (全轴 |dq| < 0.05 rad/s); 持续拖动时 τ 里还有
    惯性/科氏/动摩擦项, 本脚本会拒采。
  * 位置保持下臂会抵抗, 松手会自己回位; 采样窗口内必须一直按住。
  * 回零是 URDF 零位"舒展姿", 手臂接近竖直; 沿 +z 向上拉是沿臂轴方向,
    J_v 的竖直行很小, 力会落在 J4 静摩擦死区里。回零时建议拉 ±y,
    或先用 --pose 移到弯肘姿态再向上拉。

依赖:
  * litearm-python SDK (`litearm` 模块)
  * numpy
  * gcc (编译随包的 `_kin/kin.c`); 没有 gcc 时退回 SDK 的 pinocchio 路径

运行 (从仓库根目录):
  litearm-force-cli                                        # 只读: 打印计划/可观测性
  litearm-force-cli --go                                   # 回零 + 拖末端
  litearm-force-cli --go --direction +y                    # 回零后水平拉
  python -m litearm_force_accuracy.cli --go --direction +y # 等价写法

安全: 全程保持使能持位; 收尾**刻意不 disable** (回零舒展姿失能会因自重下坠)。
急停放手边; 手拖时不要超过各轴 following_error / 软限位。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from datetime import datetime

try:
    import numpy as np
except ImportError:                     # pragma: no cover
    raise SystemExit("需要 numpy: pip install numpy") from None


def _bootstrap_litearm() -> None:
    """开发时从同仓库/相邻仓库找 litearm-python；安装版直接 import。"""
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))       # src/.. = 仓库根
    candidates = [
        os.environ.get("LITEARM_PYTHON_SRC"),
        os.path.join(repo, "vendor", "litearm-python", "src"),
        os.path.join(os.path.dirname(repo), "litearm-python", "src"),
        os.path.join(os.path.dirname(os.path.dirname(repo)),
                     "litearm-python", "src"),
    ]
    for candidate in candidates:
        if candidate and os.path.isdir(os.path.join(candidate, "litearm")):
            if candidate not in sys.path:
                sys.path.insert(0, candidate)
            return


try:
    import litearm as pa
except ImportError:
    _bootstrap_litearm()
    try:
        import litearm as pa
    except ImportError as exc:          # pragma: no cover
        raise SystemExit(
            "需要 litearm-python SDK。安装方式：\n"
            "  pip install litearm-python\n"
            "或从相邻仓库：pip install -e ../litearm-python\n"
            "或设置 LITEARM_PYTHON_SRC=/path/to/litearm-python/src"
        ) from exc

#: 逐轴库仑摩擦量级 (N·m), 来自 litearm-stm32/FRICTION_CALIB_REPORT.md。
#: 只用于"这个方向的预力矩是否已经在摩擦死区里"的提示, 不参与解算。
FRICTION_NM = (1.844, 1.658, 0.371, 0.558, 0.040, 0.147, 0.165)

#: 可观测性预检用的标称逐轴力矩噪声 (N·m); 实际解算用采样 spread, 这里只做方向判断。
TAU_NOISE_NM = 0.05

DIRECTIONS = {
    "+x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0),
    "+y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0),
    "+z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0),
}

GO_HELP = "真正 enable/home/采样 (默认只读连接, 不动臂)"


def _build_parser(desc: str) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=desc)
    ap.add_argument("--port", default=None,
                    help="串口, 或 TCP 目标 tcp://host:port (默认自动找 1d50:606f)")
    ap.add_argument("--go", action="store_true", help=GO_HELP)
    ap.add_argument("--speed", type=float, default=0.3, help="movej 速度倍率 0~1")
    return ap


def _make_arm(args):
    port = args.port or os.environ.get("LITEARM_PORT") or None
    return pa.Arm(port=port).connect()


def _wait_enabled(arm, timeout: float = 1.0) -> None:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        st = arm.get_state(refresh=True).value
        if st is not None:
            if st.faulted:
                raise pa.MotorFaultError(f"使能后检测到故障: {st.fault_detail}")
            if st.enabled:
                return
        time.sleep(0.01)
    raise pa.LiteArmError(f"{timeout}s 内状态帧没有确认使能")


def _tau_max(arm) -> list[float]:
    return [float(arm.params.get_joint_param(i).value.tau_max)
            for i in range(arm.n)]


def _sample_or_retry(arm, tau_max, *, frames: int, period: float,
                     tag: str, tries: int = 6):
    """停驻采样; 手还在动时 sample_hold 会把帧全拒掉 —— 提示后重试。"""
    for k in range(tries):
        try:
            return pa.payload.sample_hold(
                arm, frames=frames, period=period, tau_max=tau_max)
        except pa.MotorFaultError:
            raise
        except pa.LiteArmError as exc:
            print(f"  [{tag}] 采样未通过: {exc}")
            print("  请把末端**按住不动** (不要松手、不要继续拖), 2s 后重试……")
            time.sleep(2.0)
    raise pa.LiteArmError(f"[{tag}] 连续 {tries} 次采样都没稳住")


def _gravity(arm, q) -> np.ndarray:
    msg = arm.model.get_gravity([float(v) for v in q])
    g = msg.value
    if g is None or len(g) != arm.n:
        raise pa.TransportError(f"G(q) 应答畸形: {g!r}")
    return np.asarray(g, dtype=float)


def _jacobian(arm, q):
    """返回 (J 6x7, Jv 3x7, sigma_min, cond(Jv Jv^T))。

    优先用同仓库固件 `kin.c` 编出来的 ctypes 库 (不需要 pinocchio);
    失败时再退回 SDK 的 `arm.kinematics`。
    """
    tcp = tuple(arm.tcp_offset.xyz)
    try:
        try:
            from . import firmware_kin
        except ImportError:
            import firmware_kin
        J = firmware_kin.jacobian_tool(q, tcp)
        Jv = J[:3]
        return (J, Jv, firmware_kin.sigma_min(J),
                float(np.linalg.cond(Jv @ Jv.T)))
    except Exception as fw_exc:          # noqa: BLE001 - 退回 SDK 路径
        try:
            res = arm.kinematics.jacobian([float(v) for v in q], frame="tool")
        except ImportError as exc:
            raise SystemExit(
                "雅可比计算失败: 固件 kin.c 路径不可用 "
                f"({type(fw_exc).__name__}: {fw_exc}); "
                "SDK 路径又缺依赖。\n"
                "请在测试环境里装 numpy + pinocchio: "
                "`pip install scipy pin` 或 "
                "`pip install -e \"litearm-python[robotics]\"`。\n"
                f"原始错误: {exc}") from None
        J = np.asarray(res.matrix, dtype=float)
        Jv = J[:3]
        return J, Jv, float(res.sigma_min), float(np.linalg.cond(Jv @ Jv.T))


def _solve_force(Jv: np.ndarray, dtau: np.ndarray, sigma: np.ndarray):
    """加权最小二乘解 JvᵀF = dtau; 返回 F, 残差, 加权残差 RMS, 协方差。"""
    w = 1.0 / np.maximum(np.asarray(sigma, float), 0.02) ** 2
    sw = np.sqrt(w)
    Jw = Jv * sw[None, :]          # 3x7, 每个关节按 1/sigma 加权
    dtw = dtau * sw
    F, _res, _rank, _sv = np.linalg.lstsq(Jw.T, dtw, rcond=None)
    r = dtau - Jv.T @ F
    rw = r * sw
    A = Jw @ Jw.T
    cov = np.linalg.pinv(A)
    sigma_F = np.sqrt(np.maximum(np.diag(cov), 0.0))
    return F, r, float(np.sqrt(np.mean(rw ** 2))), cov, sigma_F


def _observability(Jv, u, tau_max, nominal_force: float):
    """沿 u 方向: 每牛对应的关节力矩、按标称力预估的力矩、与摩擦/上限的比较。"""
    tau_per_n = Jv.T @ u
    pred = tau_per_n * nominal_force
    n_above_fric = 0
    for i, v in enumerate(pred):
        if abs(v) > 2.0 * FRICTION_NM[i]:
            n_above_fric += 1
    cond = float(np.linalg.cond(Jv @ Jv.T))
    # 方向相关的统计不确定度: uᵀ·cov·u, cov = (JvJvᵀ)⁻¹·σ²
    cov = np.linalg.pinv(Jv @ Jv.T) * TAU_NOISE_NM ** 2
    sigma_par = float(math.sqrt(max(float(u @ cov @ u), 0.0)))
    return tau_per_n, pred, n_above_fric, cond, sigma_par


def _print_observability(Jv, u, tau_max, nominal_force: float) -> bool:
    tau_per_n, pred, n_above_fric, cond, sigma_par = _observability(
        Jv, u, tau_max, nominal_force)
    print(f"  可观测性 (方向 {u}, 标称力 {nominal_force:.1f} N):")
    print("    关节   tau/N(N·m/N)   pred(N·m)  摩擦(N·m)  tau_max(N·m)")
    for i in range(len(pred)):
        print(f"    J{i + 1}    {tau_per_n[i]:+10.4f}   {pred[i]:+9.3f}   "
              f"{FRICTION_NM[i]:8.3f}   {tau_max[i]:9.1f}")
    print(f"    方向统计不确定度 σ_par(τ噪声 {TAU_NOISE_NM:.2f} N·m) = "
          f"{sigma_par:.3f} N")
    ok = True
    if n_above_fric < 3:
        print(f"    ⚠ 只有 {n_above_fric} 个轴的预力矩超过 2×摩擦 —— "
              "这个姿态/方向的可观测性很差, 外力可能落在静摩擦死区里, "
              "下面的 F_est 只能当参考。")
        print("      建议: 换一个肘部弯起来的 --pose, 或改拉水平方向。")
        ok = False
    if sigma_par > 0.2 * max(nominal_force, 1e-9):
        print(f"    ⚠ 沿该方向的统计不确定度 {sigma_par:.3f} N 超过标称力的 20% —— "
              "解算会把关节噪声放大到这个方向。")
        ok = False
    if cond > 100.0:
        print(f"    ℹ cond(Jv Jvᵀ) = {cond:.1f} > 100 (整体 3D 可观测性差; "
              "若上面的 σ_par 不大, 当前方向仍可做)。")
    if not ok:
        print("    ⚠ 结果不可信: 不是脚本 bug, 是几何/摩擦决定的。")
    return ok


def _check_joint_limits(arm, q, margin: float = 0.02) -> None:
    bad = []
    for i, v in enumerate(q):
        jp = arm.params.get_joint_param(i).value
        if not (jp.q_min + margin <= v <= jp.q_max - margin):
            bad.append(f"J{i + 1}={v:+.3f} (限位 {jp.q_min:+.3f}..{jp.q_max:+.3f})")
    if bad:
        raise SystemExit("--pose 超出软限位余量: " + "; ".join(bad))


def _check_pose_collision(q) -> None:
    try:
        cm = pa.CollisionModel()
        if cm.in_collision(q):
            raise SystemExit(f"--pose 自碰撞: {cm.colliding_pairs(q)}")
        print(f"--pose 自碰撞最小距离 {cm.minimum_distance(q) * 1000.0:.1f} mm")
    except ImportError as exc:
        print(f"(自碰撞检查跳过: {exc})")


def _parse_vec(text: str, n: int, label: str) -> list[float]:
    try:
        vals = [float(v) for v in text.split(",")]
    except ValueError:
        raise SystemExit(f"{label} 需要逗号分隔的 {n} 个数字, 收到: {text!r}")
    if len(vals) != n:
        raise SystemExit(f"{label} 需要 {n} 个数, 收到 {len(vals)} 个")
    if not all(math.isfinite(v) for v in vals):
        raise SystemExit(f"{label} 不能含 NaN/Inf")
    return vals


def _save_csv(path: str, base, pull, tau_max) -> str:
    full = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(full) or ".", exist_ok=True)
    with open(full, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        header = ["phase"]
        for i in range(len(base.q)):
            header += [f"q{i + 1}", f"dq{i + 1}", f"tau{i + 1}"]
        header += ["tau_max_total"]
        w.writerow(header)
        for tag, s in (("baseline", base), ("pull", pull)):
            row = [tag]
            for i in range(len(s.q)):
                row += [f"{s.q[i]:.8f}", f"{s.dq[i]:.8f}", f"{s.tau[i]:.8f}"]
            row.append(",".join(f"{v:.1f}" for v in tau_max))
            w.writerow(row)
    return full


def main() -> int:
    ap = _build_parser(__doc__)
    ap.add_argument("--direction", choices=sorted(DIRECTIONS), default="+z",
                    help="拉的方向 (基座系; 默认 +z 向上)")
    ap.add_argument("--pose", default="home",
                    help="home 或 7 个逗号分隔的关节角 (rad); 默认 home")
    ap.add_argument("--tcp", default="0,0,0",
                    help="手抓握点相对法兰的 x,y,z (米, 法兰系); 默认 0,0,0")
    ap.add_argument("--nominal-force", type=float, default=10.0,
                    help="可观测性提示用的标称力 (N), 默认 10")
    ap.add_argument("--frames", type=int, default=25,
                    help="停驻采样帧数, 默认 25")
    ap.add_argument("--period", type=float, default=0.04,
                    help="帧间隔 s, 默认 0.04")
    ap.add_argument("--csv", default=None, help="原始两段样本 CSV 路径")
    ap.add_argument("--json", default=None, help="结果 JSON 路径")
    args = ap.parse_args()

    u = np.asarray(DIRECTIONS[args.direction], dtype=float)
    tcp = _parse_vec(args.tcp, 3, "--tcp")
    pose = None
    if args.pose.strip().lower() != "home":
        pose = _parse_vec(args.pose, 7, "--pose")

    arm = _make_arm(args)
    try:
        if arm.n != 7:
            raise SystemExit(f"本样例只支持 7 轴整臂, 当前 arm.n={arm.n}")
        st = arm.get_state(refresh=True).value
        if st is None:
            raise pa.TransportError("取不到状态帧")
        print(f"固件={arm.firmware} n={arm.n} 当前 mode={st.mode_name} "
              f"enabled={st.enabled} faulted={st.faulted}")

        # 先把工具点设到抓握点; 只改本进程内存, 不动固件.
        arm.set_tcp_offset(tuple(tcp), (0.0, 0.0, 0.0))
        print(f"TCP/抓握点 (法兰系) = {tuple(tcp)} m")
        if pose is not None:
            _check_joint_limits(arm, pose)
            _check_pose_collision(pose)

        if not args.go:
            print("\n只读计划 (加 --go 才动臂):")
            print("  1) enable -> " + ("home" if pose is None else f"movej({pose})"))
            print("  2) 无外力基线: sample_hold")
            print("  3) 手拖末端到目标位置并保持不动, 再 sample_hold")
            print("  4) Δτ - ΔG = JvᵀF, 输出 F、残差、协方差")
            print("\n可观测性预检:")
            check_q = [0.0] * 7 if pose is None else list(pose)
            if pose is not None:
                print(f"  (使用 --pose 指定姿态: {pose})")
            try:
                _J, Jv0, sigma0, cond0 = _jacobian(arm, check_q)
                print(f"  sigma_min(6D)={sigma0:.4f}  cond(Jv Jvᵀ)={cond0:.1f}")
                _print_observability(Jv0, u, _tau_max(arm), args.nominal_force)
            except SystemExit as exc:
                print(f"  (跳过: {exc})")
            print("\n加 --go 才真跑; 急停放手边。")
            return 0

        if st.faulted:
            raise pa.MotorFaultError(f"开始前已有故障: {st.fault_detail}")
        if not st.enabled:
            print("使能持位……")
            arm.enable()
            _wait_enabled(arm)

        if pose is None:
            print("回零 (CMD_HOME, 固件低速 0.10)……")
            arm.home()
        else:
            print(f"movej 到指定姿态 (speed {args.speed})……")
            arm.movej(pose, speed=args.speed)
        time.sleep(1.0)                     # 等 0.2s 到位增刚过渡 + 稳定

        tau_max = _tau_max(arm)
        base = _sample_or_retry(arm, tau_max, frames=args.frames,
                                period=args.period, tag="baseline")
        print(f"基线: {base}")

        _J, Jv, sigma_min, cond = _jacobian(arm, base.q)
        print(f"基线雅可比: sigma_min(6D)={sigma_min:.4f} "
              f"cond(Jv Jvᵀ)={cond:.1f}")
        obs_ok = _print_observability(Jv, u, tau_max, args.nominal_force)

        print(f"\n请用手把末端沿 {args.direction} 拖到一个位置, "
              "然后**保持不动** (不要松手)。")
        input("稳定后按回车采样……")
        pull = _sample_or_retry(arm, tau_max, frames=args.frames,
                                period=args.period, tag="pull")
        print(f"加载态: {pull}")

        # --- 解算 ---
        dtau = np.asarray(pull.tau, float) - np.asarray(base.tau, float)
        G1 = _gravity(arm, pull.q)
        G0 = _gravity(arm, base.q)
        dtau_corr = dtau - (G1 - G0)

        _, Jv, sigma_min, cond = _jacobian(arm, pull.q)
        sig = np.asarray(
            [(a + b) / (2.0 * math.sqrt(3.0))
             for a, b in zip(base.spread, pull.spread)], dtype=float)
        F, r, rms, cov, sigma_F = _solve_force(Jv, dtau_corr, sig)
        Fn = float(np.linalg.norm(F))
        Fpar = float(F @ u)
        Fperp = float(np.linalg.norm(F - Fpar * u))
        angle = math.degrees(math.atan2(Fperp, Fpar)) if Fn > 0 else float("nan")

        print("\n逐关节对账:")
        print("  关节   tau0      tau1      dtau      -dG       dtau_corr  JvᵀF      resid     |tau|/tau_max")
        for i in range(arm.n):
            jtf = float(Jv[:, i] @ F)
            print(f"  J{i + 1}   {base.tau[i]:+8.3f}  {pull.tau[i]:+8.3f}  "
                  f"{dtau[i]:+8.3f}  {-(G1[i] - G0[i]):+8.3f}  "
                  f"{dtau_corr[i]:+8.3f}  {jtf:+8.3f}  {r[i]:+8.3f}  "
                  f"{max(abs(pull.tau[i]) / tau_max[i], 0.0):6.2f}")

        print(f"\nΔq_max = {max(abs(a - b) for a, b in zip(pull.q, base.q)):.4f} rad "
              f"(>0.05 rad 时重力搬运误差会变大)")
        print(f"F_est = [{F[0]:+.3f}, {F[1]:+.3f}, {F[2]:+.3f}] N")
        print(f"|F|   = {Fn:.3f} N")
        print(f"沿 {args.direction} 分量 = {Fpar:+.3f} N, "
              f"垂直分量 = {Fperp:.3f} N, 夹角 = {angle:.1f}°")
        print(f"σ_F (统计, 未含摩擦) = [{sigma_F[0]:.3f}, {sigma_F[1]:.3f}, "
              f"{sigma_F[2]:.3f}] N")
        print(f"加权残差 RMS = {rms:.4f} N·m, cond(Jv Jvᵀ) = {cond:.1f}")
        if not obs_ok:
            print("⚠ 上面已判定该姿态/方向可观测性差: F_est 不可信, 先换 --pose/--direction。")
        if Fpar < 0:
            print(f"⚠ 估计力与 {args.direction} 相反; 检查手套/钩点是否在 TCP, "
                  "以及外力方向定义 (F 是环境作用在臂上的力)。")

        if args.csv:
            print("CSV ->", _save_csv(args.csv, base, pull, tau_max))
        if args.json:
            doc = {
                "created": datetime.now().isoformat(timespec="seconds"),
                "firmware": arm.firmware,
                "pose": "home" if pose is None else pose,
                "direction": args.direction,
                "tcp_m": tcp,
                "q0": list(base.q), "q1": list(pull.q),
                "tau0": list(base.tau), "tau1": list(pull.tau),
                "G0": G0.tolist(), "G1": G1.tolist(),
                "dtau_corr": dtau_corr.tolist(),
                "F_est_N": F.tolist(), "sigma_F_N": sigma_F.tolist(),
                "residual_Nm": r.tolist(), "weighted_rms_Nm": rms,
                "cond_JvJvT": cond, "observable": obs_ok,
            }
            full = os.path.abspath(os.path.expanduser(args.json))
            os.makedirs(os.path.dirname(full) or ".", exist_ok=True)
            with open(full, "w", encoding="utf-8") as f:
                json.dump(doc, f, ensure_ascii=False, indent=2)
                f.write("\n")
            print("JSON ->", full)

        print("\n结束: 刻意不 disable —— 回零舒展姿失能会因自重下坠。"
              "请按现场安全流程处理。")
        return 0
    except pa.LiteArmError as exc:
        print(f"\n[错误] {type(exc).__name__}: {exc}")
        return 1
    finally:
        arm.close()
        print("已断开")


if __name__ == "__main__":
    raise SystemExit(main())
