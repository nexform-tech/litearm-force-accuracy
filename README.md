English | [简体中文](README.zh-CN.md)

A Python tool that estimates the force applied to a LiteArm end effector from
the seven joint torques while the arm holds a static pose. It is for robotics
engineers who need to validate a torque-based force estimate against a hand
pull or an inline force gauge, compare poses and directions, and keep a
timestamped record of each test.

# litearm-force-accuracy

The tool holds the arm in a pose, captures an unloaded torque baseline, then
captures joint torques while a person or a force gauge pulls the end effector.
It subtracts gravity and baseline bias, solves the external force with a
weighted least-squares fit of the Jacobian, filters torque jitter, and records
event frames, a median result, and a peak-frame result. The GUI and CLI use
the LiteArm Python SDK. The kinematic Jacobian is built from a vendored copy of
the firmware `kin.c`, so pinocchio is not required.

## 1. Requirements

- Python 3.9 or newer.
- LiteArm Python SDK (`litearm-python`), installed separately.
- `numpy` and `pyserial`.
- `gcc`, used to compile the vendored `_kin/kin.c`.
- Tkinter, for the GUI.
- A LiteArm 7-axis arm and a force gauge or a fixed pull point.

The SDK is not bundled. Install it with pip, or from a sibling checkout:

```bash
pip install litearm-python
# or, when both repositories are siblings:
pip install -e ../litearm-python
```

If the SDK is already installed, skip that command. If the SDK source is in a
different location, set `LITEARM_PYTHON_SRC` to its `src` directory.

## 2. Install

Run these commands from the repository root, the directory that contains
`pyproject.toml`:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
pip install -e ../litearm-python   # or: pip install litearm-python
```

If `gcc` is unavailable, the Jacobian falls back to the SDK's pinocchio path.
Install it when needed:

```bash
pip install -e "../litearm-python[robotics]"
```

Verify the package and the vendored kinematics:

```bash
pytest -q
litearm-force-gui
litearm-force-cli --help
```

If the shell has ROS sourced, pytest may load the ROS `launch_testing` plugin
and fail. Disable plugin auto-load for this repository:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

## 3. Run the GUI

Start the GUI from the repository root:

```bash
litearm-force-gui
```

The equivalent module command is:
`python -m litearm_force_accuracy.gui`.

1. Select the serial port and click Connect. An empty port uses auto-discovery.
2. Click Enable.
3. Move to the test pose. Use the target-pose entry with Move to pose, the
   Home button, or the joint-control window.

The Pose preset selector in the test parameters fills in a recommended pose
and direction (forward pull-down `-z`, low-friction side pull `±x`,
current-pose side pull `±x`, base-rotated `+y`, and a J2-tilt `+y` fallback).
It only fills the fields; it does not move the arm. Click Move to pose
afterward. Each preset note lists the estimated `n_fric`, `sigma_par`, and
friction-equivalent error.
4. Set the direction, TCP point, baseline duration, sample rate, and CSV path.
5. Click Start test. The test does not home and does not move the arm; it
   captures the baseline at the current pose.
6. Pull the end effector and hold it still. Frames with `valid=1` are static
   frames. Moving or saturated frames are rejected or marked.
7. Click Stop. The result panel, CSV, and JSON are written under the data
   directory.
8. Click Disconnect to close the serial port. The arm stays enabled and holds
   its pose.

The joint-control window provides seven sliders with minus and plus buttons,
a percentage, a radians entry, Send, and Send on release. It sends the target
pose with `movej` and refuses to send while a test is recording.

The GUI opens with Only peak frame checked and Only significant-change frames
unchecked. In this mode the CSV contains the baseline and one peak row.
Uncheck Only peak frame to record event frames (check Only significant-change
frames) or all frames (leave it unchecked).

Peak-window median is checked by default. It first takes the sign of the
median projection `F·u` to find the dominant pull direction (the solved `F` is
the reaction to the hand pull, so its sign may be opposite to the selected
axis), then picks the extreme frame on that side. The result is the median of
up to 10 event frames ending at that peak. The one-sided window never extends
into the release drop, so the result stays usable if Stop is pressed after the
pull is released; the median also removes the single-frame peak's upward
selection bias. Uncheck it to fall back to the last-20-event-frame median or
the single peak frame.

Each Start also records a **pre-test state snapshot** (seven joint angles,
static torques, MOS/coil temperatures, mode and fault bits) and compares it
with the previous test's start; drift beyond the thresholds is logged as a
warning. After an event ends, 10 consecutive frames with `|dq| < 0.02 rad/s`
trigger an automatic **post-pull reset snapshot**. If Stop was already
pressed, use "记录当前状态" after releasing and settling to capture one
manually. The comparison tells you whether a different force result comes from
the arm itself (pose, residual torque, temperature) rather than from filtering
or solving.

If the arm is still creeping or oscillating when the force is applied, frames
with `|dq| >= 0.05 rad/s` are rejected by the valid gate and the static result
can be well below the gauge. The log then prints `事件结束 ... [dq_max=...]`,
and the result reports the **dynamic peak (valid=0)** plus
`invalid_event_frames`. The dynamic peak is diagnostic only and never enters
the static result.

The Results tab records every test automatically: time, the test pose (the
seven baseline joint angles), selected direction, mode, and calculated `|F|`.
Double-click the gauge cell to enter a gauge reading, or the gauge-direction
cell to enter the actual pull direction (for example `+y` or `0,1,0`); the
error and relative error update. The history is saved to
`force_history.json` and can be exported as CSV or cleared.

Do not start a test while the arm is still moving. The baseline gate rejects
moving frames, but the run wastes time and the baseline may be poor.

Do not disable the arm at the home pose. The zero pose is an extended,
near-vertical pose; disabling removes the position hold and the arm may fall.

## 4. Run the CLI

The CLI still homes when `--pose` is omitted. Use `--pose` to move to a
specific 7-axis target before the test.

```bash
litearm-force-cli
litearm-force-cli --go --direction +y
litearm-force-cli --go --direction +z \
  --pose 1.681,0.477,0.034,-1.366,0.57,-0.338,-0.052
litearm-force-cli --go --csv /tmp/force.csv --json /tmp/force.json
```

The CLI prints the plan in read-only mode. It only enables the arm, moves,
and samples when `--go` is present.

## 5. How the estimate works

At rest, with joint velocity and acceleration near zero, the measured joint
torque is:

```text
tau_meas = G(q) + J_v(q)^T F_ext + tau_friction + tau_wall + tau_bias
```

The tool uses a differential measurement instead of the absolute equation:

```text
dtau = tau_loaded - tau_baseline
dtau_corr = dtau - (G(q_loaded) - G(q_baseline))
J_v(q_loaded)^T F = dtau_corr
```

`J_v` is the 3-by-7 linear Jacobian at the TCP. The solve is a weighted
least-squares fit over the seven joints. The baseline removes the arm's
gravity and constant model bias; the gravity correction handles the small
pose shift under load.

The CLI samples one baseline mean and one pull mean with
`payload.sample_hold`, then solves once. The GUI adds the following
event-based processing:

- A 5-frame median filter to each joint torque.
- An event threshold `max(4 * sigma_i, 0.05 N.m)`, where `sigma_i` is the
  baseline peak-to-peak spread divided by 4 with a 0.02 N.m floor.
- An event when at least two joints exceed their thresholds. The event ends
  when every joint is below its threshold for 5 frames.
- A median and mean over the last 20 event frames, plus a single peak frame
  selected by the largest normalized torque change.
- An optional peak-window median: the median of up to 10 event frames ending
  at the peak. The peak side is set by the sign of the median `F·u` (the
  solved force is a reaction, so its sign may be opposite the selected axis)
  and the extreme frame on that side is used. The one-sided window avoids the
  release drop, and the median suppresses the single-frame peak's selection
  bias.

The full force vector `F` is reported in the base frame. The selected
direction `u` is only a projection axis:

```text
F_par = F . u
F_perp = ||F - F_par * u||
|F| = sqrt(F_par^2 + F_perp^2)
```

Compare `|F|` with the gauge when the gauge is along the actual cable
direction. Use `F_par` only when `u` matches that direction.

## 6. Direction and observability

The GUI direction choices are base-frame axes: `+x`, `-x`, `+y`, `-y`, `+z`,
and `-z`. They are not measured from the cable.

At the home pose the arm is nearly vertical. An upward pull (`+z`) is along
the arm axis and produces only about 0.038 m of lever on J4: a 10 N pull gives
about 0.38 N.m, below J4's roughly 0.56 N.m Coulomb friction. Use a horizontal
direction such as `+y`, or move to a bent pose before pulling upward.

Do not treat a large `|F|` in the home `+z` pose as a valid measurement. The
force is inside the friction dead band and `cond(J_v J_v^T)` is about 498.

Before comparing with a gauge, hang a known mass at the TCP. A 1 kg mass
should produce about `(0, 0, -9.81) N`. If the sign is reversed, fix the sign
convention before collecting test data.

### Coordinate frames

The force vector `F`, `F_par`, `F_perp`, and the GUI direction choices use the
URDF `base_link` frame. The frame is right-handed: `x × y = z`. `+z` is the
joint-1 axis and points up when the base is level. The firmware gravity vector
is `(0, 0, -9.81)` in this frame.

The `+x` and `+y` directions are fixed by the CAD base. They are not a
universal "forward" or "left". To identify them physically, command a 10 mm
move along one base axis and watch the TCP. The vendored kinematics returns
base-frame coordinates:

```bash
python -c "from litearm_force_accuracy import firmware_kin; print(firmware_kin.fk_flange([0.0] * 7)[0])"
```

The `--tcp` offset is in the flange frame, not the base frame. Joint angles and
torques are in joint space. `F` is the force applied by the environment on the
robot: a positive component means the force points along the selected base
axis, and a negative component means it points opposite.

If the base is tilted, set the firmware gravity vector. Otherwise `+z` is not
the true vertical and the gravity correction is wrong.

## 7. Data and logs

The GUI writes data to `data/` when run from an editable or source checkout.
An installed package uses
`$XDG_DATA_HOME/litearm-force-accuracy/` or
`~/.local/share/litearm-force-accuracy/`. Set `LITEARM_FORCE_DATA` to override
the location.

Each GUI test writes:

- `ee_force_<timestamp>.csv`: one row per recorded frame with `valid`,
  `event`, joint angles, velocities, raw torques, filtered torques, `Fx`,
  `Fy`, `Fz`, `Fn`, `Fpar`, `Fperp`, residual, `cond`, and the gauge value.
- `ee_force_<timestamp>.json`: baseline, gravity, thresholds, `result_avg`
  (`median`, `peak`, or `peak_window` mode), `result_peak`, gauge error,
  observability, and the state snapshots `pre_state`, `pre_vs_prev`,
  `post_state`, and `state_delta`. If high-force frames were rejected by the
  valid gate, `result_dynamic_peak` (largest `|F|` with `valid=0`, `dq_max`,
  saturation) and `invalid_event_frames` are also written.
- `gui.log`: the GUI and worker log, appended across sessions.
- `force_history.json`: the Results tab history with `|F|`, gauge, error,
  relative error, mode, direction, and CSV path. It persists across sessions.

By default each test starts with a fresh `ee_force_<timestamp>.csv`; the path
is regenerated when you click Start. If you enter or browse to a path that
already exists, the GUI adds a `_2`/`_3` suffix instead of overwriting the old
test. The JSON file and the history `csv` field follow the actual CSV path.

The CLI writes only the paths passed to `--csv` and `--json`. Those files
contain the baseline and pull means, not per-frame event data.

With the default peak-only mode, the CSV contains the baseline row and one
`phase=peak` row. With event recording, it also contains `phase=pull` event
rows.

The CSV `event=1` rows are the frames that passed the torque-change event
test. The JSON `result_avg.mode` is `median`, `peak`, or `peak_window`. The
peak frame is a single frame and is more sensitive to transients than the
event median. `peak_window` uses a median over frames ending at the peak, so
it is less sensitive to a release drop after Stop and to single-frame noise.

## 8. Repository layout

| Path | Responsibility |
|---|---|
| `src/litearm_force_accuracy/cli.py` | CLI sampling, solver, observability checks |
| `src/litearm_force_accuracy/gui.py` | Tkinter GUI, worker thread, joint-control window |
| `src/litearm_force_accuracy/force_filter.py` | Median filter and event detector |
| `src/litearm_force_accuracy/firmware_kin.py` | Builds and calls the vendored `kin.c` Jacobian |
| `src/litearm_force_accuracy/_kin/` | Vendored `kin.c`, `kin.h`, `kin_model_data.h` |
| `tests/` | Unit tests for filtering and kinematics |
| `docs/` | Setup and architecture notes |

## 9. Development

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[test]"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```

The unit tests do not need the arm, the SDK, or pinocchio. The kinematics test
compiles the vendored C source with gcc and skips if gcc is unavailable.
Hardware runs are manual.

Do not update `_kin/` by hand from a different arm model. The files must match
the LiteArm firmware kinematic model; copy them from
`litearm-stm32/User/litearm/kinematics/` and rerun the tests.

## 10. Limitations

- The solver is static. It assumes the arm is not accelerating and all joint
  velocities are below 0.05 rad/s.
- Joint friction, stiction, backlash, and torque-feedback calibration remain
  error sources, especially below a few newtons.
- The TCP offset, cable direction, base rigidity, and motor torque scale must
  be checked before trusting absolute values.
- The estimate is a diagnostic measurement, not a calibrated force sensor.
- The peak-frame result is a single frame; use the event median for steady
  pulls, the peak-window median when Stop timing is uncertain, and the peak
  frame for transient comparison.

## License

Apache-2.0. See [LICENSE](LICENSE).
