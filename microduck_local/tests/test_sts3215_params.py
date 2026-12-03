import json
from pathlib import Path

import pytest

PARAMS = Path(__file__).parents[1] / "src/microduck_local/actuator_params/feetech_sts3215_m6.json"


def test_sts3215_m6_source_identity_and_required_fields():
    data = json.loads(PARAMS.read_text())
    assert data["model"] == "m6"
    assert data["actuator"] == "sts3215"
    for key in (
        "kt", "R", "armature", "friction_base", "friction_stribeck",
        "load_friction_motor", "load_friction_external",
        "load_friction_motor_stribeck", "load_friction_external_stribeck",
        "load_friction_motor_quad", "load_friction_external_quad",
        "dtheta_stribeck", "alpha", "friction_viscous",
        "error_gain_ratio", "max_velocity",
    ):
        assert key in data
        assert data[key] > 0, key


def test_sts3215_parameters_are_not_xl330_defaults():
    data = json.loads(PARAMS.read_text())
    assert data["kt"] == pytest.approx(1.2753202369175398)
    assert data["R"] == pytest.approx(2.753421214375944)
    assert data["error_gain_ratio"] == pytest.approx(1.1616979929275297)
