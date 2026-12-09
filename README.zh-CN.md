[English](README.md) | 简体中文

用于测量 LiteArm 机械臂系列末端力误差与力控精度的工具。

# litearm-force-accuracy

本仓库提供工具，用于测量 LiteArm 机械臂指令末端力与实际末端力之间的偏差，
并输出力控精度。测量流程仍在开发中；当前脚手架包含包结构、文档与 CI。

## 安装

```bash
pip install -e ".[test]"
```

## 用法

```bash
python -c "import litearm_force_accuracy; print(litearm_force_accuracy.__version__)"
```

## 文档

- [文档索引](docs/index.zh-CN.md)

## 许可证

Apache-2.0，见 [LICENSE](LICENSE)。
