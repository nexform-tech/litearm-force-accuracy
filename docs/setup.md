English | [简体中文](setup.zh-CN.md)

This guide installs litearm-force-accuracy, its LiteArm SDK dependency, and
the tools used to verify the package.

# Setup

## 1. Prerequisites

- Python 3.9 or newer.
- Git.
- gcc, for the vendored `_kin/kin.c`.
- Tkinter, for the GUI.
- A LiteArm Python SDK checkout or an installed `litearm-python` package.
- A LiteArm 7-axis arm for hardware tests.

## 2. Create the environment

Run these commands from the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
```

## 3. Install the LiteArm SDK

The SDK is not bundled. Install it with pip, or from a sibling checkout:

```bash
pip install litearm-python
# or, when both repositories are siblings:
pip install -e ../litearm-python
```

If the SDK is already installed, skip this step. If the SDK source is at a
different path, point the tool at it:

```bash
export LITEARM_PYTHON_SRC=/path/to/litearm-python/src
```

If gcc is unavailable, install the SDK's pinocchio extra so the Jacobian can
fall back to `arm.kinematics`:

```bash
pip install -e "../litearm-python[robotics]"
```

## 4. Verify

```bash
pytest -q
litearm-force-cli --help
```

The unit tests cover the event filter and the vendored kinematics. They do not
need the arm or the SDK. The kinematics test skips if gcc is unavailable.

If the shell has ROS sourced, pytest may load the ROS `launch_testing` plugin
and fail before it collects tests. Disable plugin auto-load:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

## 5. Run the GUI

```bash
litearm-force-gui
```

The module form is `python -m litearm_force_accuracy.gui`.

1. Connect to the arm.
2. Enable the arm.
3. Move to the test pose with the target-pose entry, Home, or the
   joint-control window.
4. Set the direction, TCP, baseline duration, sample rate, and CSV path.
5. Start the test. It captures the baseline at the current pose and does not
   home.
6. Pull the end effector and hold it still.
7. Stop the test and inspect the result panel, CSV, and JSON.
8. Disconnect keeps the arm enabled.
9. The Results tab records each test's `|F|`. Double-click the gauge cell to
   enter a reading; the error and relative error update. The history is saved
   to `force_history.json`.

## 6. Run the CLI

```bash
litearm-force-cli
litearm-force-cli --go --direction +y
```

The CLI homes unless `--pose` is provided. Use a bent pose and `+z` when the
upward force is the quantity under test.

## 7. Troubleshooting

**The GUI does not start**

Check that Tkinter is installed for the active Python:

```bash
python3 -c "import tkinter; print(tkinter.TkVersion)"
```

**The tool cannot import `litearm`**

Install the SDK or set `LITEARM_PYTHON_SRC` to its `src` directory. The import
error lists both options.

**gcc is unavailable**

Install pinocchio in the SDK environment:

```bash
pip install -e "../litearm-python[robotics]"
```

**Data files go to an unexpected directory**

Set `LITEARM_FORCE_DATA` to the desired directory. Source checkouts use
`data/`; installed packages use the user data directory.

**pytest fails with `launch_testing`**

Run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q` or start a shell without ROS
sourced.
