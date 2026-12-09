English | [简体中文](architecture.zh-CN.md)

This document describes the architecture of litearm-force-accuracy.

# Architecture

## Context

The repository measures the error between commanded and actual end-effector
forces on LiteArm arms and reports force-control accuracy. It does not provide
the arm firmware, the LiteArm SDK, or the force/torque sensor driver.

## Components

| Component | Responsibility | Depends on |
|---|---|---|
| `litearm_force_accuracy` | Measurement orchestration and error reporting | litearm-python (planned), litearm-peripherals (planned) |

## Data flow

The measurement pipeline is not implemented yet. The intended path is: command
a target end-effector force, read the measured force, and report the error.

## Boundaries

- This repository owns measurement procedures, metrics, and reports.
- Arm control belongs to litearm-python or litearm-cpp.
- Force/torque sensor access belongs to litearm-peripherals.

## Decisions

- Keep the measurement pipeline in Python so it can reuse the LiteArm Python SDK.
