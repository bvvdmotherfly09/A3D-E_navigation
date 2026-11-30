# fast_lio (vendored for A3DE)

FAST-LIO2 tight-coupled LiDAR-inertial odometry, vendored from:

- `hku-mars/FAST_LIO` (algorithm, `ikd-Tree`, `IKFoM_toolkit`)
- `Ericsii/FAST_LIO_ROS2` (ROS 2 port used as the starting point)

The upstream BSD license is kept in `LICENSE`. `ikd-Tree` is from
`hku-mars/ikd-Tree` (branch `fast_lio`).

## A3DE modifications

1. **PointCloud2 only** — the `livox_ros_driver2` / `CustomMsg` path is removed;
   `lidar_type: 5` uses `Preprocess::default_handler` (`x y z intensity`).
2. **Instantaneous Gazebo scans** — `lidar_mean_scantime` is seeded to 0.1 s so
   the IMU batch for each 10 Hz scan is non-empty; per-point `curvature` stays 0.
3. **Robust IMU init** — rejects free-fall/impact samples (`| |a|-9.81 | > 1.5`
   or `|ω| > 0.5`) before averaging gravity/bias.
4. **Gravity-aligned output** — `R_align` (from the EKF gravity estimate) rotates
   odometry, TF and published clouds so map `z` is true up; the internal
   ikd-Tree keeps the LIO world frame.
5. **15 m spherical local map** — every 0.5 m / 2 s the tree is flattened,
   filtered to `‖p-pos‖ ≤ 15.5 m`, rebuilt (`Build()` frees the old nodes), and
   published as `/lio/local_map` (≤15.0 m, map frame). No global map.
6. **Frames/topics parameterised** — `lio.map_frame` (`map`), `lio.body_frame`
   (`lio_body`); outputs `/lio/odometry`, `/lio/local_map`,
   `/lio/cloud_registered{,_body}`.
7. **No Python/matplotlib/rosidl** — debugging file logging and the `Pose6D`
   message were removed to keep the board build small.

## Build

```bash
colcon build --packages-select fast_lio --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Run

```bash
ros2 launch fast_lio lio.launch.py use_sim_time:=true    # sim
# real vehicle (PointCloud2 driver):
ros2 run fast_lio fastlio_mapping --ros-args \
  -r __ns:=/ --params-file $(ros2 pkg prefix fast_lio)/share/fast_lio/config/lio_robot.yaml
```

The A3D/A3D-E launches start this node themselves; see
`docs/A3DE_FASTLIO_MIGRATION.md`.
