[English](architecture.md) | 简体中文

本文说明 litearm-force-accuracy 如何把关节力矩样本变成末端力估计，以及 GUI、CLI 和数据文件如何配合。

# 架构

## 背景

本仓库测量 LiteArm 末端在保持位姿时受到的外力。它不提供机械臂固件、LiteArm SDK 或力/力矩传感器驱动。硬件验证使用 7 轴机械臂上的固件 `Litearm1.11.0-7J`。其他固件或模型版本尚未验证。

## 组件

| 组件 | 职责 | 依赖 |
|---|---|---|
| `litearm_force_accuracy.cli` | 使能、回零或移动、采基线/拉力、解力、写 CSV/JSON | `litearm`、numpy、`firmware_kin` |
| `litearm_force_accuracy.gui` | Tkinter GUI、worker 线程、关节控制滑块、事件记录、结果记录页历史、状态快照 | `cli`、`force_filter`、`state_check`、Tkinter |
| `litearm_force_accuracy.force_filter` | 5 帧中值滤波和力矩变化事件检测 | numpy |
| `litearm_force_accuracy.state_check` | 起点/复位状态快照对比与漂移判定 | 无 |
| `litearm_force_accuracy.firmware_kin` | 通过 ctypes 编译并调用随包 `kin.c` | numpy、gcc |
| `_kin` | 固件 `kin.c`、`kin.h`、`kin_model_data.h` | LiteArm 固件模型 |
| `tests` | 无硬件的滤波和运动学检查 | pytest、numpy |

## 数据流

1. 机械臂使能并保持在某个位姿。GUI 开始测试时不回零；CLI 在没有 `--pose` 时回零。
2. 基线采样器在短静态窗口内记录 `q0` 和 `tau0`。`|dq| >= 0.05 rad/s` 或力矩饱和的帧被拒绝。
3. CLI 用 `payload.sample_hold` 采一次基线均值和一次拉力均值，然后解算一次。GUI worker 采样状态帧、滤波力矩、计算重力差。
4. GUI 事件检测器比较 `dtau = tau_f - tau0 - (G(q) - G0)` 与逐关节阈值。
5. GUI 对每个有效事件帧用加权最小二乘从 `J_v(q)^T F = dtau` 求 `F`。CLI 只从拉力均值解算一次。
6. GUI 停止时，主结果默认是“峰窗口中值”：按 `F·u` 投影中位数确定拉力主符号，取该侧投影极值的事件帧为峰，取峰前最多 10 帧（含峰帧）的逐分量中值。也可切回最近 20 个事件帧的中值，或单帧峰值帧。CLI 报告单次拉力解算结果。
7. GUI 在采基线后记录起点状态快照（7 轴 q、静止力矩、电机/线圈温度、模式/故障位），并与上一次测试起点比较；事件结束后的连续静止帧记录复位快照，写入 JSON 的 `pre_state` / `pre_vs_prev` / `post_state` / `state_delta`。
8. GUI 写 CSV、JSON 和日志，并向结果记录页历史（`force_history.json`）追加一行。CLI 只写 `--csv` 和 `--json` 指定的路径。机械臂保持使能。

## 静态模型

```text
tau_meas = G(q) + J_v(q)^T F_ext + tau_friction + tau_wall + tau_bias
```

差分形式抵消机械臂重力和常值模型偏置：

```text
dtau = tau_loaded - tau_baseline
dtau_corr = dtau - (G(q_loaded) - G(q_baseline))
J_v(q_loaded)^T F = dtau_corr
```

`J_v` 是 TCP 处的 3×7 平动雅可比。解算器使用 7 个方程，返回基座系中的三维力。

## 事件滤波

| 参数 | 值 |
|---|---|
| 中值窗口 | 5 帧 |
| 基线 sigma | `max(峰峰值 / 4, 0.02 N.m)` |
| 事件阈值 | `max(4 * sigma, 0.05 N.m)` |
| 最少超阈值关节数 | 2 |
| 退出帧数 | 5 |

滤波器抑制单帧尖峰。持续的多关节力矩变化进入事件；结果使用事件帧，而不是所有有效帧。

## 方向模型

`F_par = F . u`，`F_perp = ||F - F_par u||`，其中 `u` 是所选的基座系坐标轴。所选轴不是测量到的绳索方向。回零姿态下 `+z` 沿臂轴，主要落在 J4 摩擦内；可观测性数值见 README。

## 数据目录

- 源码或 editable 安装：仓库根目录下的 `data/`。
- 安装版：`$XDG_DATA_HOME/litearm-force-accuracy/` 或
  `~/.local/share/litearm-force-accuracy/`。
- 覆盖：`LITEARM_FORCE_DATA`。
- `force_history.json`：结果记录页的行，包含 `|F|`、拉力计、误差和相对误差。
- 运动学编译缓存：`$XDG_CACHE_HOME/litearm-force-accuracy/` 或
  `~/.cache/litearm-force-accuracy/`；用 `LITEARM_FORCE_BUILD` 覆盖。

## 边界

- 本仓库负责测量流程、力矩到力的解算、事件滤波和报告。
- 机械臂控制和串口协议属于 `litearm-python`。
- 固件和运动学模型属于 `litearm-stm32`。
- 未实现拉力计串口协议。GUI 记录手工输入的拉力计读数。

## 决策

- 使用差分基线。绝对力矩相减对模型和摩擦偏置太敏感。
- 随包携带 `kin.c`，用户不需要固件仓库或 pinocchio。
- GUI 默认只记峰值帧：勾选“只记峰值帧”，不勾选“只记录显著变化帧”。取消“只记峰值帧”后可记录事件帧或全部帧。
- 原始抖动帧对稳态力结果没有帮助，因此不是默认记录模式。
- 保留单帧峰值结果用于瞬态对比。主结果默认使用峰窗口中值（对松手后按 Stop 和单帧噪声更稳）；取消“峰窗口中值”后回到事件中值。
- 退出时保持机械臂使能。回零姿态下失能可能导致机械臂下坠。
