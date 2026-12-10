[English](index.md) | 简体中文

本目录说明 LiteArm 末端力测量工具：如何安装、基于力矩的估计如何工作，以及 GUI、CLI 和数据文件如何配合。

# 文档

## 从这里开始

- [安装](setup.zh-CN.md)：安装本包和 LiteArm SDK、验证测试、运行 GUI 或 CLI。
- [架构](architecture.zh-CN.md)：模块、数据流、事件滤波和边界。

## 参考

- [README](../README.zh-CN.md)：快速开始、GUI 和 CLI 用法、方向注意事项和数据格式。
- [英文 README](../README.md)：权威英文版。

## 仓库事实

- Python 包：`litearm_force_accuracy`。
- GUI 命令：`litearm-force-gui`。
- CLI 命令：`litearm-force-cli`。
- 运动学：随包固件 `kin.c`，用 gcc 编译；不强制依赖 pinocchio。
- 数据：源码目录下为 `data/`；安装版为用户数据目录。
