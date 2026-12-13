#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: build a minimal Fortress-terrain world (heightmap visual + collision).

The official Fuel model 'fortress heightmap' ships a visual heightmap only, so a
collision element is added here (same texture and size) to make the terrain
drivable. The generated world is self-contained (absolute texture paths).

Also suggests a spawn point on a low-slope cell near the origin.

Usage:
  t24b_fortress_world.py --heightmap <png> --textures <dir> --out <sdf> \
      [--size "257 257 50"] [--pos "0 0 -28"]
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image


def load_norm(path):
    image = Image.open(path)
    arr = np.array(image).astype(np.float64)
    if arr.ndim == 3:
        arr = arr[:, :, 0]
    scale = 65535.0 if arr.max() > 255 else 255.0
    return arr / scale


def suggest_spawn(norm, size, pos):
    size_x, size_y, size_z = size
    pos_z = pos[2]
    height, width = norm.shape
    z = norm * size_z + pos_z
    dx = size_x / width
    grad_y, grad_x = np.gradient(z, dx, dx)
    slope = np.degrees(np.arctan(np.hypot(grad_x, grad_y)))
    rows, cols = np.mgrid[0:height, 0:width]
    world_x = -size_x / 2 + (cols + 0.5) * dx
    world_y = size_y / 2 - (rows + 0.5) * dx
    dist = np.hypot(world_x, world_y)
    ok = slope <= 6.0
    score = np.where(ok, dist, np.inf)
    best = np.unravel_index(np.argmin(score), score.shape)
    row, col = best
    return {
        "x": float(world_x[row, col]), "y": float(world_y[row, col]),
        "z_surface": float(z[row, col]), "slope_deg": float(slope[row, col]),
        "slope_p50": float(np.percentile(slope, 50)), "slope_p90": float(np.percentile(slope, 90)),
        "traversable_frac": float((slope <= 20).mean()),
    }


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--heightmap", required=True)
    parser.add_argument("--textures", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--size", default="257 257 50")
    parser.add_argument("--pos", default="0 0 -28")
    args = parser.parse_args(argv)

    size = [float(v) for v in args.size.split()]
    pos = [float(v) for v in args.pos.split()]
    norm = load_norm(args.heightmap)
    spawn = suggest_spawn(norm, size, pos)
    print("spawn suggestion:", {k: round(v, 3) for k, v in spawn.items()})

    tex = args.textures
    heightmap_uri = os.path.join(tex, "fortress_heightmap.png")
    diffuse = os.path.join(tex, "dirt_diffusespecular.png")
    normal = os.path.join(tex, "flat_normal.png")

    world = """<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="fortress_terrain">
    <physics name='1ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name='ignition::gazebo::systems::Physics' filename='ignition-gazebo-physics-system' />
    <plugin name='ignition::gazebo::systems::UserCommands' filename='ignition-gazebo-user-commands-system' />
    <plugin name='ignition::gazebo::systems::SceneBroadcaster' filename='ignition-gazebo-scene-broadcaster-system' />
    <plugin name='ignition::gazebo::systems::Contact' filename='ignition-gazebo-contact-system' />
    <plugin name='ignition::gazebo::systems::Sensors' filename='ignition-gazebo-sensors-system' />
    <plugin name='ignition::gazebo::systems::Imu' filename='ignition-gazebo-imu-system' />
    <plugin name='ignition::gazebo::systems::NavSat' filename='ignition-gazebo-navsat-system' />
    <light name='sun' type='directional'>
      <cast_shadows>1</cast_shadows>
      <pose>0 0 40 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
    <model name="fortress_heightmap">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <heightmap>
              <uri>%(heightmap)s</uri>
              <size>%(size)s</size>
              <pos>%(pos)s</pos>
            </heightmap>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <heightmap>
              <use_terrain_paging>false</use_terrain_paging>
              <texture>
                <diffuse>%(diffuse)s</diffuse>
                <normal>%(normal)s</normal>
                <size>10</size>
              </texture>
              <uri>%(heightmap)s</uri>
              <size>%(size)s</size>
              <pos>%(pos)s</pos>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>
  </world>
</sdf>
""" % {"heightmap": heightmap_uri, "textures": tex, "size": args.size, "pos": args.pos,
       "diffuse": diffuse, "normal": normal}
    with open(args.out, "w", encoding="utf-8") as handle:
        handle.write(world)
    print("written", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
