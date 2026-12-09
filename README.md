English | [简体中文](README.zh-CN.md)

Tooling to measure end-effector force error and force-control accuracy of the
LiteArm robotic manipulator series.

# litearm-force-accuracy

This repository provides tooling to measure the difference between commanded
and actual end-effector forces on LiteArm arms and to report force-control
accuracy. The measurement pipeline is under development. This initial scaffold
contains the package layout, documentation, and CI.

## Install

```bash
pip install -e ".[test]"
```

## Usage

```bash
python -c "import litearm_force_accuracy; print(litearm_force_accuracy.__version__)"
```

## Documentation

- [Documentation index](docs/index.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
