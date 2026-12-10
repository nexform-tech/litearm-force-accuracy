[English](README.md) | 简体中文

一个 Python 工具：在 LiteArm 机械臂保持静态位姿时，用 7 个关节力矩估计末端受到的外力。它面向需要把手/拉力计参考与基于力矩的力估计做对比、比较不同位姿和方向，并为每次测试保留带时间戳记录的机器人工程师。

# litearm-force-accuracy

工具让机械臂保持一个位姿，先采集无外力力矩基线，再采集人拉或拉力计拉末端时的关节力矩。它对基线做差分、补偿重力、用雅可比的加权最小二乘解外力、对力矩抖动做滤波，并记录事件帧、中值结果和峰值帧结果。GUI 和 CLI 使用 LiteArm Python SDK；运动学雅可比由随包固件 `kin.c` 编译，不强制依赖 pinocchio。

## 1. 依赖

- Python 3.9 或更高版本。
- LiteArm Python SDK（`litearm-python`），需要单独安装。
- `numpy` 和 `pyserial`。
- `gcc`，用于编译随包的 `_kin/kin.c`。
- Tkinter，用于 GUI。
- 一台 7 轴 LiteArm，以及拉力计或固定拉点。

SDK 不随本仓库打包。用 pip 安装，或从相邻仓库安装：

```bash
pip install litearm-python
# 或，当两个仓库是相邻目录时：
pip install -e ../litearm-python
```

如果 SDK 已经安装，跳过这条命令。如果 SDK 源码在别的位置，把 `LITEARM_PYTHON_SRC` 指向它的 `src` 目录。

## 2. 安装

在仓库根目录（包含 `pyproject.toml` 的目录）执行：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
pip install -e ../litearm-python   # 或：pip install litearm-python
```

如果 `gcc` 不可用，雅可比会退回 SDK 的 pinocchio 路径。需要时安装：

```bash
pip install -e "../litearm-python[robotics]"
```

验证包和随包运动学：

```bash
pytest -q
litearm-force-gui
litearm-force-cli --help
```

如果 shell source 过 ROS，pytest 可能加载 ROS 的 `launch_testing` 插件并失败。对本仓库关闭插件自动加载：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

## 3. 运行 GUI

在仓库根目录启动：

```bash
litearm-force-gui
```

等价的模块命令是：
`python -m litearm_force_accuracy.gui`。

1. 选择串口并点 Connect。串口留空时自动发现。
2. 点 Enable。
3. 移动到测试位姿。可以使用目标姿态输入框和 Move to pose、Home 按钮，或关节控制窗口。

测试参数里的“位姿预设”提供几组推荐姿态和方向（前伸下拉 `-z`、侧向低摩擦 `±x`、当前姿态侧拉 `±x`、基座转 90° 拉 `+y`、动 J2 拉 `+y` 次选）。选中后自动填入目标姿态和方向，但**不会自动移动机械臂**，仍需点“移动到姿态”。预设说明里给出 `n_fric`、`sigma_par` 和摩擦等效力估算值。
4. 设置方向、TCP 点、基线时长、采样率和 CSV 路径。
5. 点 Start test。测试不回零，也不移动机械臂；它在当前位姿采集基线。
6. 拉末端并保持不动。`valid=1` 的帧是静态帧。运动或饱和帧会被拒绝或标记。
7. 点 Stop。结果面板、CSV 和 JSON 写入数据目录。
8. 点 Disconnect 关闭串口。机械臂保持使能并保持位姿。

关节控制窗口提供 7 个滑块，带减号和加号按钮、百分比、弧度输入、Send 和松手即下发。它用 `movej` 发送目标姿态，在拉力测试记录期间拒绝发送。

GUI 默认勾选“只记峰值帧”，不勾选“只记录显著变化帧”。此模式 CSV 只有基线和一行峰值帧。取消“只记峰值帧”后，可以勾选“只记录显著变化帧”记录事件帧，或不勾选记录全部帧。

“峰窗口中值”默认勾选：先按 `F·u` 投影的中位数确定拉力主符号（解出的 `F` 是手拉力的反作用力，符号可能与所选方向相反），取该侧投影极值的帧为峰，再取峰前最多 10 个事件帧（含峰帧）做中值。单侧窗口不会伸进松手后的释放下降段，所以松手后再按 Stop 也不会被拖低；中值还能抵消单帧峰的“选大”偏差。取消勾选则回到原来的“最后 20 个事件帧中值”或“单帧峰值”。

每次开始测试会自动记录**起点状态快照**（7 轴 `q`、静止力矩、电机/线圈温度、模式/故障位），并与上一次测试的起点比较，超过阈值时在日志提示“起点漂移”。事件结束后连续 10 帧 `|dq| < 0.02 rad/s` 会自动记录**拉动后复位状态**；如果已按 Stop，也可以在松手回位后点“记录当前状态”手动采一次。对比结果用于判断两次力结果差异是否来自机械臂本身（姿态、残余力矩、温度），而不是滤波或解算。

如果拉到位时机械臂仍在缓慢蠕动/振荡，`|dq| ≥ 0.05 rad/s` 的高力帧会被 `valid` 门拒绝，静态结果可能明显低于拉力计读数。此时日志会打印 `事件结束 ... [dq_max=...]`，并在结果里报告 **动态峰值（valid=0）** 和 `invalid_event_frames`；它只用于诊断，不参与静态结果。

“结果记录”页面自动记录每次测试的时间、测试位姿（基线 7 个关节角）、所选方向、模式、`|F|`。双击“拉力计 (N)”单元格输入读数，双击“拉力计方向”单元格输入拉力计实际拉力方向（如 `+y`、`0,1,0`），误差和相对误差自动更新。历史保存到 `force_history.json`，可导出 CSV 或清空。

不要在机械臂还在运动时开始测试。基线门会拒绝运动帧，但会浪费时间，基线也可能不可靠。

不要在回零姿态直接失能。零位是伸展、接近竖直的位姿；失能会移除位置保持，机械臂可能下坠。

## 4. 运行 CLI

省略 `--pose` 时，CLI 仍然会回零。使用 `--pose` 可以在测试前移动到指定的 7 轴目标。

```bash
litearm-force-cli
litearm-force-cli --go --direction +y
litearm-force-cli --go --direction +z \
  --pose 1.681,0.477,0.034,-1.366,0.57,-0.338,-0.052
litearm-force-cli --go --csv /tmp/force.csv --json /tmp/force.json
```

CLI 在只读模式下打印计划。只有带 `--go` 时才会使能机械臂、移动和采样。

## 5. 估计原理

静止时，关节速度和加速度接近零，实测关节力矩满足：

```text
tau_meas = G(q) + J_v(q)^T F_ext + tau_friction + tau_wall + tau_bias
```

工具使用差分测量，而不是绝对方程：

```text
dtau = tau_loaded - tau_baseline
dtau_corr = dtau - (G(q_loaded) - G(q_baseline))
J_v(q_loaded)^T F = dtau_corr
```

`J_v` 是 TCP 处的 3×7 平动雅可比。求解是对 7 个关节的加权最小二乘。基线抵消机械臂重力与常值模型偏置；重力补偿处理加载后的微小位姿偏移。

CLI 用 `payload.sample_hold` 采一次基线均值和一次拉力均值，然后解算一次。GUI 额外执行：

- 对每个关节力矩做 5 帧中值滤波。
- 事件阈值 `max(4 * sigma_i, 0.05 N.m)`，其中 `sigma_i` 是基线峰峰值除以 4，并设 0.02 N.m 下限。
- 至少两个关节超过阈值时进入事件。所有关节回落到阈值内并持续 5 帧后退出。
- 对最近 20 个事件帧取中值和均值，并额外选出归一化力矩变化最大的单帧作为峰值帧。
- 可选的峰窗口中值：按 `F·u` 投影中位数确定拉力主符号，取该侧投影极值的帧为峰，对峰前最多 10 个事件帧（含峰帧）取中值。单侧窗口避开释放段，中值抵消单帧峰的选大偏差。

完整的力向量 `F` 在基座系中报告。所选方向 `u` 只是投影轴：

```text
F_par = F . u
F_perp = ||F - F_par * u||
|F| = sqrt(F_par^2 + F_perp^2)
```

当拉力计沿实际绳索方向时，用 `|F|` 与拉力计比较。只有当 `u` 与实际方向一致时，才使用 `F_par`。

## 6. 方向与可观测性

GUI 的方向选项是基座系坐标轴：`+x`、`-x`、`+y`、`-y`、`+z`、`-z`。它们不是从绳索测出来的。

回零姿态下机械臂接近竖直。向上拉（`+z`）沿臂轴，对 J4 只有约 0.038 m 的力臂：10 N 拉力约产生 0.38 N.m，低于 J4 约 0.56 N.m 的库仑摩擦。请使用 `+y` 之类的水平方向，或先移动到弯肘姿态再向上拉。

不要把回零 `+z` 姿态下的大 `|F|` 当成有效测量。该力落在摩擦死区内，`cond(J_v J_v^T)` 约为 498。

与拉力计对比之前，先在 TCP 挂已知质量。1 kg 质量应产生约 `(0, 0, -9.81) N`。如果符号相反，先修正符号约定，再采集测试数据。

### 坐标参考系

力向量 `F`、`F_par`、`F_perp` 和 GUI 方向选项使用 URDF `base_link` 系。该系是右手系：`x × y = z`。`+z` 是关节 1 轴，基座水平时向上。固件重力向量在该系为 `(0, 0, -9.81)`。

`+x` 和 `+y` 由 CAD 基座固定，不是通用的“前”或“左”。要确认物理方向，沿一个基座轴命令 10 mm 移动并观察末端。随包运动学返回基座系坐标：

```bash
python -c "from litearm_force_accuracy import firmware_kin; print(firmware_kin.fk_flange([0.0] * 7)[0])"
```

`--tcp` 偏移在法兰系，不是基座系。关节角和力矩在关节空间。`F` 是环境作用在机械臂上的力：正分量表示沿所选基座轴，负分量表示反向。

如果基座倾斜，设置固件重力向量。否则 `+z` 不是真实竖直，重力补偿会出错。

## 7. 数据与日志

从 editable 安装或源码目录运行时，GUI 把数据写到 `data/`。安装版使用
`$XDG_DATA_HOME/litearm-force-accuracy/` 或
`~/.local/share/litearm-force-accuracy/`。设置 `LITEARM_FORCE_DATA` 可以覆盖位置。

每次 GUI 测试写入：

- `ee_force_<timestamp>.csv`：每个记录帧一行，包含 `valid`、`event`、关节角、速度、原始力矩、滤波后力矩、`Fx`、`Fy`、`Fz`、`Fn`、`Fpar`、`Fperp`、残差、`cond` 和拉力计读数。
- `ee_force_<timestamp>.json`：基线、重力、阈值、`result_avg`（`median` / `peak` / `peak_window` 模式）、`result_peak`、拉力计误差和可观测性；以及起点/复位状态 `pre_state`、`pre_vs_prev`、`post_state`、`state_delta`。如果存在被有效门拒绝的高力帧，还会写入 `result_dynamic_peak`（`valid=0` 时的最大 `|F|`、`dq_max`、是否饱和）和 `invalid_event_frames`。
- `gui.log`：GUI 与 worker 日志，跨会话追加。
- `force_history.json`：“结果记录”页历史，包含 `|F|`、拉力计、误差、相对误差、模式、方向和 CSV 路径。跨会话保留。

默认每次点击“开始测试”都会按当前时间新建 `ee_force_<timestamp>.csv`，不会复用上一次的文件名。手动输入或浏览选择已存在的路径时，GUI 会自动追加 `_2`/`_3` 后缀，不覆盖旧测试；对应的 JSON 和历史记录 `csv` 路径也随实际文件走。

CLI 只写 `--csv` 和 `--json` 指定的路径。这些文件包含基线和拉力均值，不是逐帧事件数据。

默认只记峰值帧模式下，CSV 包含基线行和一行 `phase=peak`。使用事件记录时，还会包含 `phase=pull` 事件行。

CSV 中 `event=1` 的行是通过力矩变化事件测试的帧。JSON 的 `result_avg.mode` 是 `median`、`peak` 或 `peak_window`。峰值帧是单帧，比事件中值更容易受过渡影响；`peak_window` 对峰前若干帧取中值，对松手后按 Stop 和单帧噪声都更稳。

## 8. 仓库结构

| 路径 | 职责 |
|---|---|
| `src/litearm_force_accuracy/cli.py` | CLI 采样、解算、可观测性检查 |
| `src/litearm_force_accuracy/gui.py` | Tkinter GUI、worker 线程、关节控制窗口 |
| `src/litearm_force_accuracy/force_filter.py` | 中值滤波与事件检测 |
| `src/litearm_force_accuracy/firmware_kin.py` | 编译并调用随包 `kin.c` 雅可比 |
| `src/litearm_force_accuracy/_kin/` | 随包的 `kin.c`、`kin.h`、`kin_model_data.h` |
| `tests/` | 滤波与运动学单元测试 |
| `docs/` | 安装与架构说明 |

## 9. 开发

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

单元测试不需要机械臂、SDK 或 pinocchio。运动学测试用 gcc 编译随包 C 源码；gcc 不可用时跳过。硬件运行需要手动完成。

不要从不同臂型手工更新 `_kin/`。这些文件必须与 LiteArm 固件运动学模型一致；从
`litearm-stm32/User/litearm/kinematics/` 复制，并重新运行测试。

## 10. 限制

- 解算是静态的。它假设机械臂没有加速度，所有关节速度低于 0.05 rad/s。
- 关节摩擦、静摩擦、背隙和力矩反馈标定仍是误差源，尤其在几牛顿以下。
- 在信任绝对值之前，必须检查 TCP 偏移、绳索方向、基座刚性和电机力矩比例。
- 该估计是诊断测量，不是经过标定的力传感器。
- 峰值帧结果是单帧；稳态拉力看事件中值，Stop 时机不确定时看峰窗口中值，瞬态对比看峰值帧。

## 许可证

Apache-2.0。见 [LICENSE](LICENSE)。
