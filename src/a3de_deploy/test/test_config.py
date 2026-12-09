"""Guards the two mistakes that cost a whole experiment round in simulation:
a parameter file keyed by the exact node name (launch overrides stop working)
and a missing/wrong robot parameter."""
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
YAML = os.path.join(HERE, "..", "config", "robot.yaml")

REQUIRED = [
    "source", "localmap_frame", "yaw_source", "map_frame", "base_frame",
    "odom_topic", "gnss_topic", "drive_mode",
    "v_max", "v_min", "scan_enabled", "scan_rate", "log_csv",
    "control_rate_hz", "pose_predict", "pose_update_hz",
    "predict_v_scale", "predict_w_scale", "predict_max_correction",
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


def test_v3_source_is_configured():
    params = _params()["/**"]["ros__parameters"]
    assert params["source"] == "localmap_v15"
    assert params["localmap_frame"] == "enu"
    assert params["yaw_source"] == "fused"
    assert params["map_frame"] == "enu"
    assert params["use_gnss_goal"] is False
    assert 0.1 <= params["gnss_update_hz"] <= 5.0
    assert params["gnss_min_sigma"] >= 0.5, "1 m GNSS must not be over-trusted"


def test_pose_decoupling_is_configured():
    params = _params()["/**"]["ros__parameters"]
    assert params["pose_predict"] is True
    assert 4.0 <= params["control_rate_hz"] <= 20.0
    # fr2 must be able to give at least two control frames per source anchor
    assert params["control_rate_hz"] >= 10.0, "fr2 must not be below the source rate"
    assert params["pose_update_hz"] >= 0.0
    assert params["predict_v_scale"] > 0.0
    assert params["predict_w_scale"] > 0.0
    assert 0.0 < params["predict_max_correction"] <= 0.5


def test_scan_is_configured_for_a_full_turn():
    params = _params()["/**"]["ros__parameters"]
    assert params["scan_angle_deg"] >= 350.0
    assert params["scan_rate"] > 0.0
    # 360 deg at scan_rate must fit inside the timeout
    assert params["scan_angle_deg"] / (params["scan_rate"] * 57.2958) < params["scan_timeout"]
