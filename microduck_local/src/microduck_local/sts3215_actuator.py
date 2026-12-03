"""CPU/MuJoCo port of the official Feetech STS3215 7.4 V BAM actuator.

The controller law and M6 parameters follow Rhoban/BAM's
`bam/feetech/actuator.py` and `bam/params/feetech_sts3215_7_4V/m6.json`.
This class reuses only the shared motor/friction plumbing from
`BamXL330Actuator`; it overrides the STS3215 controller and stateful target
rate limiter. XL330 controller constants are never used by this class.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .bam_actuator import BamXL330Actuator


STS3215_VIN = 7.4
STS3215_KP_FW = 32.0
STS3215_ERROR_GAIN = 0.166
STS3215_MAX_PWM = 0.97


def load_sts3215_params() -> tuple[dict[str, float], str]:
    """Load the vendored official STS3215 7.4 V M6 parameter set."""
    path = Path(__file__).resolve().parent / "actuator_params" / "feetech_sts3215_m6.json"
    with path.open("r", encoding="utf-8") as fh:
        data = json.load(fh)
    required = (
        "kt", "R", "armature", "error_gain_ratio", "max_velocity",
        "command_delay", "friction_base", "friction_stribeck",
        "load_friction_motor", "load_friction_external",
        "load_friction_motor_stribeck", "load_friction_external_stribeck",
        "load_friction_motor_quad", "load_friction_external_quad",
        "dtheta_stribeck", "alpha", "friction_viscous",
    )
    missing = [key for key in required if key not in data]
    if missing:
        raise ValueError(f"STS3215 M6 parameter file is missing: {missing}")
    if data.get("actuator") != "sts3215" or data.get("model") != "m6":
        raise ValueError("parameter file must identify actuator=sts3215, model=m6")
    if any(not np.isfinite(float(data[k])) for k in required):
        raise ValueError("STS3215 M6 parameters must all be finite")
    if float(data["kt"]) <= 0 or float(data["R"]) <= 0:
        raise ValueError("STS3215 kt and R must be positive")
    return {k: float(data[k]) for k in required} | {
        "q_offset": float(data.get("q_offset", 0.0))
    }, "Rhoban/BAM feetech_sts3215_7_4V/m6.json"


class BamSTS3215Actuator(BamXL330Actuator):
    """STS3215 motor + firmware model, sharing only BAM's M6 friction pipeline.

    The source BAM controller is stateful: it rate-limits its internal position
    target before applying a P controller. The measured 4.98 ms command delay
    is represented as one 5 ms MuJoCo substep at this environment's timestep.
    No XL330 current limit, PWM gain, voltage range or motor constants apply.
    """

    def __init__(
        self,
        model,
        data,
        joint_names,
        *,
        dt: float,
        rng: np.random.Generator | None = None,
        vin: float = STS3215_VIN,
        kp_fw: float = STS3215_KP_FW,
        delay_min_lag: int = 1,
        delay_max_lag: int = 1,
        friction_scale_range: tuple[float, float] | None = None,
        params: dict[str, float] | None = None,
    ):
        if not np.isclose(vin, STS3215_VIN):
            raise ValueError(
                f"this parameter set is identified at 7.4 V, got {vin:g} V"
            )
        if params is None:
            params, source = load_sts3215_params()
        else:
            source = "caller-supplied"
        super().__init__(
            model, data, joint_names,
            dt=dt,
            rng=rng,
            kp_fw=kp_fw,
            vin_range=(float(vin), float(vin)),
            vin_drop_gain_range=None,
            vin_min=None,
            delay_min_lag=delay_min_lag,
            delay_max_lag=delay_max_lag,
            max_current=None,
            stiff_frictionloss=True,
            friction_scale_range=friction_scale_range,
            params=params,
        )
        self.params_source = source
        # Parent BAM reads MICRODUCK_BAM_VIN for XL330 experiments. This
        # STS3215 identification is specifically at 7.4 V, so never inherit
        # that unrelated process-wide override.
        self.vin_nominal = float(vin)
        self.error_gain = STS3215_ERROR_GAIN * float(self.p["error_gain_ratio"])
        self.max_pwm = STS3215_MAX_PWM
        self.max_current = None
        self.max_velocity = float(self.p["max_velocity"])
        self.command_delay_s = float(self.p["command_delay"])
        self._q_target_smooth: np.ndarray | None = None
        # The parent class has an XL330-specific fused kernel. Force its
        # readable NumPy path so the STS3215 law cannot enter that kernel.
        self._fused = None

    def reset(self, q_target: np.ndarray | None = None) -> None:
        super().reset(q_target)
        q = (self.data.qpos[self.qpos_adr] if q_target is None
             else np.asarray(q_target, dtype=np.float64))
        self._q_target_smooth = np.array(q, dtype=np.float64, copy=True)

    def compute_motor_torque(
        self, q: np.ndarray, dq: np.ndarray, q_target: np.ndarray,
        vin: float | np.ndarray,
    ) -> np.ndarray:
        """STS3215 firmware P controller + DC motor/back-EMF model."""
        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)
        q_target = np.asarray(q_target, dtype=np.float64)
        duty = (q_target - q) * self.kp_fw * self.error_gain
        duty = np.clip(duty, -self.max_pwm, self.max_pwm)
        volts = float(vin) * duty
        return self._kt * volts / self._R - (self._kt ** 2) * dq / self._R

    def before_step(self) -> np.ndarray:
        """One STS3215 physics substep, including stateful firmware slew limit."""
        d = self.data
        dix = self._dof_ix
        q = d.qpos[self._qpos_ix]
        dq = d.qvel[dix]

        if self._delay is not None:
            self._delay.append(self._target)
            delayed_target = self._delay.compute()
        else:
            delayed_target = self._target

        if self._q_target_smooth is None:
            self._q_target_smooth = np.array(q, dtype=np.float64, copy=True)
        max_step = self.max_velocity * self.dt
        q_target = np.clip(
            delayed_target,
            self._q_target_smooth - max_step,
            self._q_target_smooth + max_step,
        )
        self._q_target_smooth = np.asarray(q_target, dtype=np.float64).copy()

        # The 7.4 V bench supply is pinned; no unmeasured XL330 battery-sag
        # distribution is borrowed. Add supply impedance only after measuring it.
        vin = self.vin_nominal
        self.last_vin = vin
        motor_torque = self.compute_motor_torque(q, dq, q_target, vin)
        self._prev_motor_torque = motor_torque

        friction = self.friction_budget(
            self._applied_torque, self.external_torque(), dq
        )
        self.last_frictionloss = friction
        self.model.dof_frictionloss[dix] = friction
        self.model.dof_damping[dix] = self._fvisc

        torque = np.clip(motor_torque, -self.force_limit, self.force_limit)
        self._applied_torque = torque
        d.qfrc_applied[dix] = torque
        return torque
