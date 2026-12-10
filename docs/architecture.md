English | [简体中文](architecture.zh-CN.md)

This document describes how litearm-force-accuracy turns joint torque samples
into an end-effector force estimate and how the GUI, CLI, and data files fit
together.

# Architecture

## Context

The repository measures the external force applied to a LiteArm end effector
while the arm holds a pose. It does not provide the arm firmware, the LiteArm
SDK, or a force/torque sensor driver. Hardware validation used firmware
`Litearm1.11.0-7J` on a 7-axis arm. Other firmware or model versions are
unverified.

## Components

| Component | Responsibility | Depends on |
|---|---|---|
| `litearm_force_accuracy.cli` | Enable, home or move, sample baseline and pull, solve force, write CSV/JSON | `litearm`, numpy, `firmware_kin` |
| `litearm_force_accuracy.gui` | Tkinter GUI, worker thread, joint-control sliders, event recording, Results tab history, state snapshots | `cli`, `force_filter`, `state_check`, Tkinter |
| `litearm_force_accuracy.force_filter` | 5-frame median filter and torque-change event detector | numpy |
| `litearm_force_accuracy.state_check` | Pre-test / reset state snapshot comparison and drift verdict | none |
| `litearm_force_accuracy.firmware_kin` | Compile and call the vendored `kin.c` through ctypes | numpy, gcc |
| `_kin` | Firmware `kin.c`, `kin.h`, `kin_model_data.h` | LiteArm firmware model |
| `tests` | Filter and kinematics checks without hardware | pytest, numpy |

## Data flow

1. The arm is enabled and held at a pose. The GUI does not home when the test
   starts; the CLI homes unless `--pose` is provided.
2. The baseline sampler records `q0` and `tau0` over a short static window.
   Frames with `|dq| >= 0.05 rad/s` or torque saturation are rejected.
3. The CLI samples one baseline mean and one pull mean with
   `payload.sample_hold`, then solves once. The GUI worker samples frames,
   filters the torque, and computes the gravity difference.
4. In the GUI, the event detector compares
   `dtau = tau_f - tau0 - (G(q) - G0)` with the per-joint thresholds.
5. The GUI solver computes `F` for every valid event frame from
   `J_v(q)^T F = dtau` with weighted least squares. The CLI solves once from
   the pull mean.
6. In the GUI, the stop result defaults to the peak-window median. The sign of
   the median `F·u` sets the peak side (the solved force is a reaction, so it
   may be opposite the selected axis), and the extreme frame on that side is
   the anchor. The result is the component-wise median of up to 10 frames
   ending at that peak. You can switch back to the last-20-event-frame median
   or the single peak frame. The CLI reports its single pull solve.
7. After baseline sampling, the GUI records a pre-test state snapshot (seven
   joint angles, static torques, MOS/coil temperatures, mode and fault bits)
   and compares it with the previous test's start. Consecutive still frames
   after an event record a post-pull reset snapshot. They are written to
   `pre_state`, `pre_vs_prev`, `post_state`, and `state_delta`.
8. The GUI writes the CSV, JSON, and log, and appends a row to the Results
   tab history (`force_history.json`). The CLI writes the paths passed to
   `--csv` and `--json`. The arm is left enabled.

## Static model

```text
tau_meas = G(q) + J_v(q)^T F_ext + tau_friction + tau_wall + tau_bias
```

The differential form cancels the arm gravity and constant model bias:

```text
dtau = tau_loaded - tau_baseline
dtau_corr = dtau - (G(q_loaded) - G(q_baseline))
J_v(q_loaded)^T F = dtau_corr
```

`J_v` is the 3-by-7 linear Jacobian at the TCP. The solver uses the seven
equations and returns a three-dimensional force in the base frame.

## Event filter

| Parameter | Value |
|---|---|
| Median window | 5 frames |
| Baseline sigma | `max(peak-to-peak / 4, 0.02 N.m)` |
| Event threshold | `max(4 * sigma, 0.05 N.m)` |
| Minimum joints above threshold | 2 |
| Release frames | 5 |

The filter suppresses single-frame spikes. A sustained multi-joint torque
change enters an event; the result uses event frames, not every valid frame.

## Direction model

`F_par = F . u` and `F_perp = ||F - F_par u||`, where `u` is the selected
base-frame axis. The selected axis is not the measured cable direction. At the
home pose, `+z` is along the arm and mostly inside J4 friction; see the README
for the observability numbers.

## Data directories

- Source or editable install: `data/` under the repository root.
- Installed package: `$XDG_DATA_HOME/litearm-force-accuracy/` or
  `~/.local/share/litearm-force-accuracy/`.
- Override: `LITEARM_FORCE_DATA`.
- `force_history.json`: Results tab rows with `|F|`, gauge, error, and
  relative error.
- Kinematics build cache: `$XDG_CACHE_HOME/litearm-force-accuracy/` or
  `~/.cache/litearm-force-accuracy/`; override with `LITEARM_FORCE_BUILD`.

## Boundaries

- This repository owns the measurement procedure, the torque-to-force solver,
  the event filter, and the reports.
- Arm control and the serial protocol belong to `litearm-python`.
- Firmware and the kinematic model belong to `litearm-stm32`.
- Force-gauge serial protocols are not implemented. The GUI records a manual
  gauge reading.

## Decisions

- Use a differential baseline. Absolute torque subtraction is too sensitive to
  model and friction bias.
- Vendor `kin.c` so users do not need the firmware repository or pinocchio.
- The GUI defaults to peak-only recording: Only peak frame is checked and Only
  significant-change frames is unchecked. Uncheck Only peak frame to record
  event frames or all frames.
- Raw jitter frames are not useful for a steady force result, so they are not
  the default recording mode.
- Keep a single-frame peak result for transient comparison. The primary result
  is the peak-window median by default (more robust to a release drop after
  Stop and to single-frame noise); uncheck Peak-window median to use the
  event median instead.
- Keep the arm enabled on exit. Disabling at the home pose can drop the arm.
