[English](setup.md) | 简体中文

本指南安装 litearm-force-accuracy、它的 LiteArm SDK 依赖，以及验证本包所需的工具。

# 安装

## 1. 前提条件

- Python 3.9 或更高版本。
- Git。
- gcc，用于随包的 `_kin/kin.c`。
- Tkinter，用于 GUI。
- LiteArm Python SDK 源码目录，或已安装的 `litearm-python` 包。
- 用于硬件测试的 LiteArm 7 轴机械臂。

## 2. 创建环境

在仓库根目录执行：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
```

## 3. 安装 LiteArm SDK

SDK 不随本仓库打包。用 pip 安装，或从相邻仓库安装：

```bash
pip install litearm-python
# 或，当两个仓库是相邻目录时：
pip install -e ../litearm-python
```

如果 SDK 已经安装，跳过这一步。如果 SDK 源码在别的位置，让工具指向它：

```bash
export LITEARM_PYTHON_SRC=/path/to/litearm-python/src
```

如果 gcc 不可用，安装 SDK 的 pinocchio 可选依赖，让雅可比退回 `arm.kinematics`：

```bash
pip install -e "../litearm-python[robotics]"
```

## 4. 验证

```bash
pytest -q
litearm-force-cli --help
```

单元测试覆盖事件滤波和随包运动学。它们不需要机械臂或 SDK。gcc 不可用时，运动学测试会跳过。

如果 shell source 过 ROS，pytest 可能在收集测试前加载 ROS `launch_testing` 插件并失败。关闭插件自动加载：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

## 5. 运行 GUI

```bash
litearm-force-gui
```

模块形式为 `python -m litearm_force_accuracy.gui`。

1. 连接机械臂。
2. 使能机械臂。
3. 用目标姿态输入框、Home 或关节控制窗口移动到测试位姿。
4. 设置方向、TCP、基线时长、采样率和 CSV 路径。
5. 开始测试。它在当前位姿采集基线，不回零。
6. 拉末端并保持不动。
7. 停止测试，查看结果面板、CSV 和 JSON。
8. 断开连接后机械臂保持使能。
9. “结果记录”页记录每次测试的 `|F|`。双击拉力计单元格输入读数，误差和相对误差自动更新。历史保存到 `force_history.json`。

## 6. 运行 CLI

```bash
litearm-force-cli
litearm-force-cli --go --direction +y
```

CLI 在没有 `--pose` 时会回零。需要测量向上力时，使用弯肘姿态和 `+z`。

## 7. 故障排查

**GUI 无法启动**

检查当前 Python 是否安装了 Tkinter：

```bash
python3 -c "import tkinter; print(tkinter.TkVersion)"
```

**工具无法导入 `litearm`**

安装 SDK，或把 `LITEARM_PYTHON_SRC` 指向它的 `src` 目录。导入错误会列出两种方式。

**gcc 不可用**

在 SDK 环境中安装 pinocchio：

```bash
pip install -e "../litearm-python[robotics]"
```

**数据文件写到了意外目录**

把 `LITEARM_FORCE_DATA` 设为期望目录。源码目录使用 `data/`；安装版使用用户数据目录。

**pytest 因 `launch_testing` 失败**

运行 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q`，或在不 source ROS 的 shell 中运行。
