[English](architecture.md) | 简体中文

本文档描述 litearm-force-accuracy 的架构。

# 架构

## 背景

本仓库测量 LiteArm 机械臂指令末端力与实际末端力之间的误差，并输出力控精度；
不提供机械臂固件、LiteArm SDK 或力/力矩传感器驱动。

## 组件

| 组件 | 职责 | 依赖 |
|---|---|---|
| `litearm_force_accuracy` | 测量流程编排与误差报告 | litearm-python（计划中）、litearm-peripherals（计划中） |

## 数据流

测量流程尚未实现。预期路径为：下发目标末端力，读取实测力，输出误差。

## 边界

- 本仓库负责测量流程、指标与报告。
- 机械臂控制属于 litearm-python 或 litearm-cpp。
- 力/力矩传感器访问属于 litearm-peripherals。

## 决策

- 测量流程使用 Python，以复用 LiteArm Python SDK。
