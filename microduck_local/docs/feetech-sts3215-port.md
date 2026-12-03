# Feetech STS3215 7.4 V actuator port

## Hardware target

- 14 × Feetech STS3215 servos
- Nominal supply: 7.4 V
- Bus: USB-to-TTL half-duplex serial adapter
- Host training: Apple Silicon Mac, CPU MuJoCo + Stable-Baselines3 PPO
- Policy contract remains 61 observations / 14 actions / 50 Hz

## Model provenance

The STS3215 fit in this branch is vendored from the official BAM repository:

- Repository: [Rhoban/bam](https://github.com/Rhoban/bam)
- Pinned source commit: `279c4828c466e7e19b631c45203b0e3582be9869`
- Source: `bam/params/feetech_sts3215_7_4V/m6.json`
- Upstream license: Apache-2.0; retain attribution and license terms when redistributing the vendored parameters and derived implementation
- Controller: `bam/feetech/actuator.py`, class `STS3215Actuator`
- Model: `m6`
- Nominal voltage: 7.4 V
- Controller P gain: `kp=32`
- Position-error to duty gain: `error_gain=0.166`
- Firmware PWM clamp: `max_pwm=0.97`
- Learned gain multiplier: `error_gain_ratio=1.1616979929275297`
- Identified internal target speed: `5.095754044445978 rad/s`
- Identified command delay: `4.9807526194816515 ms`

The previous staged `1910_m6.json` was an XGO 1910 M6 fit and is not used as the STS3215 fit. The parameter file has been replaced with the official Feetech STS3215 7.4 V M6 values.

## Implementation

`microduck_local/src/microduck_local/sts3215_actuator.py` adds `BamSTS3215Actuator`.

It reuses only the shared BAM motor/friction integration from `BamXL330Actuator`, and overrides the XL330-specific control law:

1. Stateful internal target-position rate limiter, reset to measured joint position.
2. STS3215 position P controller: duty = error × 32 × 0.166 × error_gain_ratio.
3. Duty saturation at ±0.97.
4. 7.4 V DC motor equation with back-EMF.
5. Official STS3215 M6 load-dependent friction, armature and viscous damping.
6. 4.98 ms command delay represented as one 5 ms MuJoCo physics substep at the current 200 Hz physics integration rate.
7. Voltage-derived torque envelope from 7.4 × kt / R.

No XL330 PWM gain, 885 PWM register limit, current limit, voltage randomization or battery-sag distribution is applied to STS3215. The XL330 `bam` path remains unchanged.

The `q_offset` in the BAM parameter file is a testbench mounting calibration. It is deliberately not applied to MicroDuck joint zeroes. Joint offsets must be measured on the assembled robot.

## Environment and training selection

- `MicroduckWalkEnv(actuator="sts3215")`
- `train-walk --actuator sts3215`
- `MICRODUCK_ACTUATOR=sts3215` for the environment/lab process

The selection is MicroDuck-only for now. XML and XL330 BAM remain available as separate paths.

## Validation added

`tests/test_sts3215_params.py` validates parameter identity and values.

`tests/test_sts3215_actuator.py` covers:
- official parameter provenance and 7.4 V controller constants
- STS3215 motor/back-EMF equation
- finite torque and voltage-derived output clamp
- target slew-rate limit and reset reseeding
- 61-observation / 14-action environment contract
- 25-step finite rollout
- explicit CLI selection
- continued availability of XML and XL330 BAM paths

## Validation status and limitations

The GitHub contents API can commit source and test files, but it does not execute Python. The tests have been authored but have NOT yet been run in the user's Apple Silicon environment or a CI runner. Do not describe the port as runtime-verified until the test suite and PPO smoke test pass.

The model is an identified BAM fit, not a per-unit guarantee. The current MJCF still uses the upstream MicroDuck body masses and inertias; it does not yet add the mass/inertia of the 14 STS3215 units, their horns, brackets or cable routing. Measure and update those rigid-body properties before treating the gait simulation as hardware-faithful. Verify the actual servo firmware, register configuration, power-supply voltage under 14-servo load, bus timing and per-joint calibration. A 7.4 V bench supply must have sufficient transient current capacity; never power the servos from the Mac USB port.

## Serial bus reference

The STS3215 product specification lists half-duplex asynchronous serial, 8 data bits, 1 stop bit, no parity, a configurable 38,400 bit/s–1 Mbit/s baud range, and 1 Mbit/s as the factory default. The encoder specification is 4096 counts/revolution with 2048 as the nominal midpoint. These are starting references only: read each servo's actual ID, baud and mode before writing configuration. See the [Feetech STS3215 product specification](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf).

The current branch implements the simulation actuator only. It does NOT yet open the USB serial port, encode/decode packets, discover IDs, write goal positions, or read present position/current/voltage/temperature. Those hardware operations are intentionally separate from the MuJoCo model and require the exact adapter and installed servo settings.

## Hardware bring-up safety

1. Start with one servo, current-limited bench supply and the USB-TTL half-duplex adapter.
2. Confirm UART voltage level, baud rate, parity/stop bits, bus direction control, servo ID and read/write registers from the exact STS3215 manual/firmware.
3. Confirm position mode and low speed/acceleration limits before any movement.
4. Test feedback and direction with the horn unloaded; then verify mechanical zero and joint range.
5. Connect the 14-servo bus only after measuring peak supply current and voltage sag. Use a properly sized supply, common signal ground and suitable power distribution.
6. Do not apply an unvalidated PPO checkpoint to a standing robot. Sim2Real calibration and a low-torque suspended test are still required.
