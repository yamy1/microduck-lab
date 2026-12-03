# STS3215 actuator port — implementation notes

## Scope

This branch adds an STS3215-only actuator path to the existing Microduck CPU/MuJoCo + SB3 trainer. XL330 remains the upstream default and must remain bit-identical. No XL330 actuator model or controller constants may be selected by the STS3215 path.

## Audited target contract

- Repo baseline: `main`, `microduck_local/` (CPU MuJoCo + Stable-Baselines3).
- Microduck deployment contract: 61 observations, 14 actions, 50 Hz. Do not change it.
- Physics integration: MuJoCo timestep 5 ms, four substeps per 50 Hz control step.
- Existing `BamXL330Actuator` hardcodes XL330 motor/controller assumptions (XL330 error gain, PWM/current limit, nominal voltage). Passing STS3215 friction JSON into that class is NOT a valid migration.

## STS3215 parameter source

The staged JSON is copied verbatim from:

- Repository: [LuwuDynamics/xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl)
- Pinned commit: `326d77a1122870bdefa2c36403937502c958e69c`
- Source path: `src/mjlab_microduck/robot/xgoduck/params/1910_m6.json`
- Source file SHA-256 recorded by the source project: `ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb`
- License: Apache-2.0 (retain upstream attribution and license notice).

The source configuration identifies `model=m6` and `actuator=sts3215`. Its `q_offset` is a testbench/mounting calibration; it must NOT be silently applied to MicroDuck joint zeroes. `max_velocity=100` disables the BAM goal-slew limiter; it is not a measured free speed. `command_delay` is an identification datum (~6.0 ms), not automatically the same as the local training bus-delay randomization (3–6 × 5 ms).

## Required implementation before enabling training

1. Port the BAM Feetech STS3215 controller law separately from the XL330 law. Resolve the native STS3215 error-to-PWM gain, PWM clamp, current/torque limiting and voltage assumptions from the pinned BAM implementation; do not reuse `XL330_ERROR_GAIN`, XL330's 885 PWM limit or 1.75 A current limit.
2. Generalize the CPU BAM integration only where the equations are genuinely shared: voltage/back-EMF, load-dependent friction, MuJoCo DOF friction rows, per-environment delay state, reset isolation and torque publication.
3. Keep the STS3215 path explicit (e.g. `actuator="sts3215"`) and reject unsupported robot/actuator combinations. Keep `xml` and `bam` semantics unchanged.
4. Add unit tests for parameter provenance, controller saturation, torque sign/back-EMF, friction budget, delay, reset isolation, finite rollout, and XL330 regression parity.
5. Run the full Microduck contract suite and a short CPU PPO smoke test on Apple Silicon. Record measured runtime and rollout stability; do not claim walk training success from a smoke test.
6. Treat exported ONNX as simulation/prototyping output only until the official sim2real training path and hardware calibration have been completed.

## Current status

- Repository access and push permission verified for `yamy1/microduck-lab`.
- Development branch created from `main`.
- Source parameter file staged; the actual STS3215 controller law and env selector are not yet implemented.
