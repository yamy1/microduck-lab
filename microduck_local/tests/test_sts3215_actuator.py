"""STS3215-specific BAM actuator and MicroDuck integration tests."""

import numpy as np
import pytest
import mujoco

from microduck_local import contract as C
from microduck_local.sts3215_actuator import (
    BamSTS3215Actuator,
    STS3215_ERROR_GAIN,
    STS3215_KP_FW,
    STS3215_MAX_PWM,
    STS3215_VIN,
    load_sts3215_params,
)
from microduck_local.walk_env import MicroduckWalkEnv


@pytest.fixture(autouse=True)
def _clear_actuator_override(monkeypatch):
    monkeypatch.delenv("MICRODUCK_ACTUATOR", raising=False)


def _make_actuator(seed=0):
    model = mujoco.MjModel.from_xml_path(str(C.SCENE_WALK_XML))
    model.opt.timestep = C.PHYSICS_DT
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    actuator = BamSTS3215Actuator(
        model, data, C.JOINT_NAMES, dt=C.PHYSICS_DT,
        rng=np.random.default_rng(seed),
        delay_min_lag=0, delay_max_lag=0,
    )
    actuator.reset(data.qpos[actuator.qpos_adr])
    return actuator


def test_official_7v4_m6_parameter_provenance_and_values():
    p, source = load_sts3215_params()
    assert "Rhoban/BAM" in source
    assert p["kt"] == pytest.approx(1.2753202369175398)
    assert p["R"] == pytest.approx(2.753421214375944)
    assert p["max_velocity"] == pytest.approx(5.095754044445978)
    assert p["command_delay"] == pytest.approx(0.0049807526194816515)


def test_controller_constants_are_sts3215_not_xl330():
    a = _make_actuator()
    assert a.vin_nominal == pytest.approx(7.4)
    assert a.kp_fw == pytest.approx(STS3215_KP_FW)
    assert a.error_gain == pytest.approx(
        STS3215_ERROR_GAIN * a.p["error_gain_ratio"]
    )
    assert a.max_pwm == pytest.approx(STS3215_MAX_PWM)
    assert a.max_current is None
    assert a.force_limit == pytest.approx(
        STS3215_VIN * a.p["kt"] / a.p["R"]
    )


def test_motor_torque_matches_sts3215_voltage_control_law():
    a = _make_actuator()
    q = np.zeros(C.NUM_JOINTS)
    dq = np.linspace(-4.0, 4.0, C.NUM_JOINTS)
    target = np.linspace(-0.3, 0.3, C.NUM_JOINTS)
    duty = np.clip(
        (target - q) * 32.0 * 0.166 * a.p["error_gain_ratio"],
        -0.97, 0.97,
    )
    expected = (
        a.p["kt"] * (7.4 * duty) / a.p["R"]
        - (a.p["kt"] ** 2) * dq / a.p["R"]
    )
    np.testing.assert_allclose(a.compute_motor_torque(q, dq, target, 7.4),
                               expected, rtol=1e-12, atol=1e-12)


def test_motor_torque_is_finite_and_voltage_bounded():
    a = _make_actuator()
    rng = np.random.default_rng(11)
    q = rng.uniform(-1.0, 1.0, 5000)
    dq = rng.uniform(-30.0, 30.0, 5000)
    target = rng.uniform(-3.0, 3.0, 5000)
    tau = a.compute_motor_torque(q, dq, target, 7.4)
    assert np.isfinite(tau).all()
    # Back-EMF can make regenerative torque exceed stall torque; the physical
    # output clamp is applied by before_step().
    a.set_target(q + 0.2)
    a.before_step()
    assert np.abs(a.applied_torque).max() <= a.force_limit + 1e-10


def test_target_slew_rate_is_limited_and_reset_reseeds_state():
    a = _make_actuator()
    q = a.data.qpos[a.qpos_adr].copy()
    a.set_target(q + 0.5)
    a.before_step()
    assert a._q_target_smooth is not None
    assert np.max(np.abs(a._q_target_smooth - q)) <= (
        a.max_velocity * C.PHYSICS_DT + 1e-12
    )
    new_q = q + 0.1
    a.reset(new_q)
    np.testing.assert_array_equal(a._q_target_smooth, new_q)


def test_sts3215_env_preserves_microduck_contract_and_finite_rollout():
    env = MicroduckWalkEnv(
        actuator="sts3215",
        obs_noise=False,
        domain_rand=False,
        action_delay=True,
        random_yaw=False,
        seed=3,
        terminate_on_fall=False,
    )
    try:
        obs, _ = env.reset(seed=3)
        assert obs.shape == (C.OBS_DIM,)
        assert isinstance(env.bam, BamSTS3215Actuator)
        assert env.action_space.shape == (C.NUM_JOINTS,)
        for i in range(25):
            action = np.full(C.NUM_JOINTS, 0.1 * np.sin(i / 4), np.float32)
            obs, reward, terminated, truncated, _ = env.step(action)
            assert obs.shape == (C.OBS_DIM,)
            assert np.isfinite(obs).all()
            assert np.isfinite(reward)
            assert np.isfinite(env.bam.applied_torque).all()
            assert np.max(np.abs(env.bam.applied_torque)) <= env.bam.force_limit + 1e-9
            assert env.bam.current_lag in (0, 1)
    finally:
        env.close()


def test_xml_and_xl330_bam_selection_remain_available():
    xml = MicroduckWalkEnv(actuator="xml", seed=0)
    xl = MicroduckWalkEnv(actuator="bam", seed=0)
    try:
        assert xml.bam is None
        assert xl.bam is not None
        assert not isinstance(xl.bam, BamSTS3215Actuator)
    finally:
        xml.close()
        xl.close()


def test_train_cli_selects_sts3215_explicitly():
    from microduck_local.train import env_kwargs_from_args, parse_args

    args = parse_args(["--actuator", "sts3215"])
    kwargs = env_kwargs_from_args(args)
    assert kwargs["actuator_force"] == "sts3215"


def test_train_cli_selects_sts3215_explicitly():
    from microduck_local.train import env_kwargs_from_args, parse_args

    args = parse_args(["--actuator", "sts3215"])
    kwargs = env_kwargs_from_args(args)
    assert kwargs["actuator_force"] == "sts3215"
