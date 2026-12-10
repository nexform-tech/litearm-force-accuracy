English | [简体中文](index.zh-CN.md)

This directory documents the LiteArm end-effector force measurement tool: how
to install it, how the torque-based estimate works, and how the GUI, CLI, and
data files fit together.

# Documentation

## Start here

- [Setup](setup.md): install the package and the LiteArm SDK, verify the tests,
  and run the GUI or CLI.
- [Architecture](architecture.md): modules, data flow, event filtering, and
  boundaries.

## Reference

- [README](../README.md): quick start, GUI and CLI usage, direction caveats,
  and data formats.
- [README in Chinese](../README.zh-CN.md): full Chinese translation.

## Repository facts

- Python package: `litearm_force_accuracy`.
- GUI command: `litearm-force-gui`.
- CLI command: `litearm-force-cli`.
- Kinematics: vendored firmware `kin.c` compiled with gcc; no pinocchio
  requirement.
- Data: `data/` in a source checkout, or the user data directory for an
  installed package.
