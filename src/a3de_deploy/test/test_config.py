"""Guards the two mistakes that cost a whole experiment round in simulation:
a parameter file keyed by the exact node name (launch overrides stop working)
and a missing/wrong robot parameter."""
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
YAML = os.path.join(HERE, "..", "config", "robot.yaml")

REQUIRED = [
    "cloud_topic", "imu_topic", "odom_topic", "use_odom_twist", "drive_mode",
    "v_max", "v_min", "scan_enabled", "scan_rate", "log_csv",
    "twist_topic", "v_scale", "w_scale",
]


def _params():
    with open(YAML) as f:
        doc = yaml.safe_load(f)
    return doc


def test_uses_the_wildcard_key():
    doc = _params()
    assert "/**" in doc, "robot.yaml must use the /** wildcard key"
    assert "a3d_e_node" not in doc, (
        "an exact node-name block would silently defeat every launch override")
    assert "ros__parameters" in doc["/**"]


def test_required_parameters_present():
    params = _params()["/**"]["ros__parameters"]
    missing = [k for k in REQUIRED if k not in params]
    assert not missing, f"missing robot parameters: {missing}"


def test_no_simulation_leftovers():
    params = _params()["/**"]["ros__parameters"]
    assert params["use_sim_time"] is False
    assert params["startup_spin"] is False, "the node-level scan replaces it"
    assert params["v_max"] <= 0.29, "track limit is ~0.298 m/s at 1.9 rps"
    assert params["v_min"] < params["v_max"]


def test_scan_is_configured_for_a_full_turn():
    params = _params()["/**"]["ros__parameters"]
    assert params["scan_angle_deg"] >= 350.0
    assert params["scan_rate"] > 0.0
    # 360 deg at scan_rate must fit inside the timeout
    assert params["scan_angle_deg"] / (params["scan_rate"] * 57.2958) < params["scan_timeout"]
