#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build the MPPI variant of the D11 Nav2 params (same costmaps/limits as DWB).

Starting point is the generated DWB params file; only controller_server.FollowPath
is replaced by the MPPI controller with the same velocity limits, so the two 2D
baselines differ in the local controller only (prereg T-24 sec.4).
"""
import yaml

SRC = "/mnt/d/Dev/Projects/A3D-E/_cache/nav2_dwb_params.yaml"
DST = "/mnt/d/Dev/Projects/A3D-E/_cache/nav2_mppi_params.yaml"

MPPI = {
    "plugin": "nav2_mppi_controller::MPPIController",
    "time_steps": 40,
    "model_dt": 0.0625,
    "batch_size": 1000,
    "vx_max": 0.28,
    "vx_min": -0.28,
    "vy_max": 0.0,
    "wz_max": 0.8,
    "iteration_count": 1,
    "prune_distance": 1.5,
    "transform_tolerance": 0.2,
    "temperature": 0.3,
    "gamma": 0.015,
    "motion_model": "DiffDrive",
    "visualize": False,
    "TrajectoryVisualizer": {"time_step": 5, "window_start": 0.2, "window_end": 2.0},
    "AckermannConstraints": {"min_turning_r": 0.2},
    "critics": [
        "ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
        "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic",
    ],
    "ConstraintCritic": {"enabled": True, "cost_power": 1, "cost_weight": 4.0},
    "GoalCritic": {"enabled": True, "cost_power": 1, "cost_weight": 5.0, "threshold_to_consider": 1.4},
    "GoalAngleCritic": {"enabled": True, "cost_power": 1, "cost_weight": 3.0, "threshold_to_consider": 0.5},
    "PreferForwardCritic": {"enabled": True, "cost_power": 1, "cost_weight": 5.0, "threshold_to_consider": 0.5},
    "CostCritic": {
        "enabled": True, "cost_power": 1, "cost_weight": 3.81, "critical_cost": 300.0,
        "consider_footprint": False, "collision_cost": 1000000.0, "near_goal_distance": 1.0,
    },
    "PathAlignCritic": {
        "enabled": True, "cost_power": 1, "cost_weight": 14.0,
        "max_path_occupancy_ratio": 0.05, "trajectory_point_step": 4,
        "threshold_to_consider": 0.5, "offset_from_furthest": 20,
        "use_path_orientations": False,
    },
    "PathFollowCritic": {
        "enabled": True, "cost_power": 1, "cost_weight": 5.0,
        "offset_from_furthest": 5, "threshold_to_consider": 1.4,
    },
    "PathAngleCritic": {
        "enabled": True, "cost_power": 1, "cost_weight": 2.0,
        "offset_from_furthest": 4, "threshold_to_consider": 0.5,
        "max_angle_to_furthest": 1.0, "mode": 0,
    },
}


def main():
    params = yaml.safe_load(open(SRC, encoding="utf-8"))
    controller = params["controller_server"]["ros__parameters"]
    controller["FollowPath"] = MPPI
    yaml.safe_dump(params, open(DST, "w", encoding="utf-8"), sort_keys=False)
    print("written", DST)
    print("controller:", controller.get("controller_frequency"),
          "FollowPath plugin:", controller["FollowPath"]["plugin"])


if __name__ == "__main__":
    main()
