# a3d_nav

A3D (Agoraphilic-3D) attractive free-space field navigation, reproduced on the
tracked UGV with a Livox Mid-360.

```bash
ros2 launch a3d_nav a3d_demo.launch.py            # course scenario + RViz
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false
ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_run.csv \
  --heightmap ../../ugv_gazebo/worlds/heightmap_a3d.png --goal 22 0

# process figures from a debug snapshot
ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --out-prefix docs/a3d --which all
```

The node keeps a robot-centric 2.5D local map (`local_map.py`): IMU levelling +
odometry prediction + height ICP, pruned to a radius/window. A3D, DBSCAN and
the SVD cells can all run on the fused cloud (`use_map_for_a3d`).

Design, parameters, experiments and limitations:
`docs/A3D复现备忘录.md` (repository root docs). Core algorithm: `a3d_nav/a3d_core.py`.


## Lower-controller action mode

The default `drive_mode:=angle` streams small `F/L/R` actions to the STM32 lower
controller (UART1, 115200) instead of sending `/cmd_vel` directly.  See
`docs/LOWER_INTEGRATION.md` at the repository root.

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.30
ros2 run a3d_nav lower_bridge --ros-args -p transport:=serial -p port:=/dev/ttyUSB0
```
