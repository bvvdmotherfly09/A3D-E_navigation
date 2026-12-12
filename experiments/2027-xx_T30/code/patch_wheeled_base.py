#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Swap the UGV drive system from tracks (unusable: DART 6.12 lacks the contact
surface feature) to a differential drive with two wheels + casters.

Only the INSTALLED copy used by `ros2 launch` is modified (backup kept).
The sensors (Livox lidar, IMU, GNSS) and the base_link stay unchanged.
"""
import re
import shutil

INST = '/home/Villiers/a3d_ws/install/ugv_description/share/ugv_description/urdf/ugv.urdf.xacro'
BAK = INST + '.bak_track'

if not __import__('os').path.exists(BAK):
    shutil.copy2(INST, BAK)
    print('backup ->', BAK)

txt = open(INST, encoding='utf-8').read()
if 'ignition-gazebo-diff-drive-system' in txt:
    print('already diff-drive')
    raise SystemExit(0)

# 1) drop the track drive plugins and the temporary velocity-control plugin
patterns = [
    r'<plugin filename="ignition-gazebo-tracked-vehicle-system".*?</plugin>',
    r'<plugin filename="ignition-gazebo-track-controller-system".*?</plugin>',
    r'<plugin filename="ignition-gazebo-velocity-control-system".*?</plugin>',
]
for p in patterns:
    txt = re.sub(p, '', txt, flags=re.S)

# 2) new links/joints + diff-drive plugin, inserted before </robot>
wheels = '''
  <!-- ===== differential-drive surrogate (tracks unusable in this DART build) ===== -->
  <link name="left_wheel">
    <inertial>
      <mass value="0.05"/>
      <inertia ixx="1.3e-5" ixy="0" ixz="0" iyy="1.3e-5" iyz="0" izz="6.3e-5"/>
    </inertial>
    <visual name="left_wheel_visual">
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.04"/></geometry>
      <material name="ugv_dark"/>
    </visual>
    <collision name="left_wheel_collision">
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.04"/></geometry>
      <surface><friction><ode><mu>1.6</mu><mu2>1.6</mu2></ode></friction></surface>
    </collision>
  </link>
  <link name="right_wheel">
    <inertial>
      <mass value="0.05"/>
      <inertia ixx="1.3e-5" ixy="0" ixz="0" iyy="1.3e-5" iyz="0" izz="6.3e-5"/>
    </inertial>
    <visual name="right_wheel_visual">
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.04"/></geometry>
      <material name="ugv_dark"/>
    </visual>
    <collision name="right_wheel_collision">
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.04"/></geometry>
      <surface><friction><ode><mu>1.6</mu><mu2>1.6</mu2></ode></friction></surface>
    </collision>
  </link>
  <link name="caster_front">
    <inertial><mass value="0.02"/><inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial>
    <visual name="cf_visual"><geometry><sphere radius="0.02"/></geometry><material name="ugv_dark"/></visual>
    <collision name="cf_collision"><geometry><sphere radius="0.02"/></geometry>
      <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface></collision>
  </link>
  <link name="caster_rear">
    <inertial><mass value="0.02"/><inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial>
    <visual name="cr_visual"><geometry><sphere radius="0.02"/></geometry><material name="ugv_dark"/></visual>
    <collision name="cr_collision"><geometry><sphere radius="0.02"/></geometry>
      <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface></collision>
  </link>

  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel"/>
    <origin xyz="0 0.075 -0.04" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel"/>
    <origin xyz="0 -0.075 -0.04" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <joint name="caster_front_joint" type="fixed">
    <parent link="base_link"/><child link="caster_front"/>
    <origin xyz="0.10 0 -0.07" rpy="0 0 0"/>
  </joint>
  <joint name="caster_rear_joint" type="fixed">
    <parent link="base_link"/><child link="caster_rear"/>
    <origin xyz="-0.10 0 -0.07" rpy="0 0 0"/>
  </joint>

  <gazebo>
    <plugin filename="ignition-gazebo-diff-drive-system"
            name="ignition::gazebo::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.15</wheel_separation>
      <wheel_radius>0.05</wheel_radius>
      <max_linear_acceleration>0.8</max_linear_acceleration>
      <max_angular_acceleration>2.0</max_angular_acceleration>
      <topic>/model/ugv/cmd_vel</topic>
      <odometry_topic>/odom</odometry_topic>
      <odometry_frame>odom</odometry_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <publish_odom>true</publish_odom>
      <publish_odom_tf>false</publish_odom_tf>
      <publish_wheel_tf>false</publish_wheel_tf>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>
  </gazebo>

</robot>'''

txt = txt.rstrip()
assert txt.endswith('</robot>')
txt = txt[:-len('</robot>')] + wheels + '\n'
open(INST, 'w', encoding='utf-8').write(txt)
print('patched diff-drive ->', INST)
