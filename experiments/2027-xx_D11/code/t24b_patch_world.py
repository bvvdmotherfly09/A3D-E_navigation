#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: normalise a DUnE/RoboTerrain world SDF for the qualification gate and runs.

- ensures a physics block with type='ignored' and max_step_size 0.003 (uniform
  across worlds/methods, DART6.13 default engine)
- ensures the physics/sensors/imu/navsat/contact/user-commands/scene-broadcaster
  plugins and one directional light exist
- leaves the world name untouched (topic names depend on it)

Usage: t24b_patch_world.py <src.sdf> <dst.sdf>
"""
import os
import re
import sys
import urllib.parse

FUEL_CACHE = os.path.expanduser(
    "~/.ignition/fuel/fuel.gazebosim.org/openrobotics/models")
FUEL_RE = re.compile(
    r"https://fuel\.(?:gazebosim|ignitionrobotics)\.org/1\.0/([^/\"']+)/models/([^/\"'<>]+)(?:/(\d+))?")


def pin_fuel_versions(text):
    """Pin versionless Fuel model URIs to the highest locally cached version.

    A versionless URI forces Gazebo to ask the server for the tip version even
    when the model is cached; when the network fetch fails the world load dies.
    Pinning makes world loads reproducible and offline-safe.
    """
    def replace(match):
        if match.group(3):
            return match.group(0)
        name = urllib.parse.unquote(match.group(2))
        candidates = [os.path.join(FUEL_CACHE, name),
                      os.path.join(FUEL_CACHE, urllib.parse.quote(name.lower()))]
        versions = []
        for base in candidates:
            if os.path.isdir(base):
                for entry in os.listdir(base):
                    if entry.isdigit() and os.path.isfile(os.path.join(base, entry, "model.sdf")):
                        versions.append(int(entry))
        if not versions:
            return match.group(0)
        return "%s/%d" % (match.group(0).rstrip("/"), max(versions))

    return FUEL_RE.sub(replace, text)

PHYSICS = """
    <physics name='1ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
"""

PLUGINS = """
    <plugin name='ignition::gazebo::systems::Physics' filename='ignition-gazebo-physics-system' />
    <plugin name='ignition::gazebo::systems::UserCommands' filename='ignition-gazebo-user-commands-system' />
    <plugin name='ignition::gazebo::systems::SceneBroadcaster' filename='ignition-gazebo-scene-broadcaster-system' />
    <plugin name='ignition::gazebo::systems::Contact' filename='ignition-gazebo-contact-system' />
    <plugin name='ignition::gazebo::systems::Sensors' filename='ignition-gazebo-sensors-system' />
    <plugin name='ignition::gazebo::systems::Imu' filename='ignition-gazebo-imu-system' />
    <plugin name='ignition::gazebo::systems::NavSat' filename='ignition-gazebo-navsat-system' />
    <light name='sun' type='directional'>
      <cast_shadows>1</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
"""


def main():
    src, dst = sys.argv[1], sys.argv[2]
    text = open(src, encoding="utf-8").read()
    text = pin_fuel_versions(text)

    physics_match = re.search(r"<physics\b[^>]*>.*?</physics>", text, re.S)
    if physics_match:
        text = text[:physics_match.start()] + PHYSICS.strip() + text[physics_match.end():]
    else:
        text = re.sub(r"(<world\b[^>]*>)", r"\1" + PHYSICS, text, count=1)

    needed = {
        "ignition-gazebo-physics-system": "Physics",
        "ignition-gazebo-sensors-system": "Sensors",
        "ignition-gazebo-imu-system": "Imu",
        "ignition-gazebo-navsat-system": "NavSat",
        "ignition-gazebo-contact-system": "Contact",
        "ignition-gazebo-user-commands-system": "UserCommands",
        "ignition-gazebo-scene-broadcaster-system": "SceneBroadcaster",
    }
    missing_plugins = [name for name in needed if name not in text]
    if missing_plugins or "<light" not in text:
        extra = []
        for name in missing_plugins:
            extra.append(
                "    <plugin name='ignition::gazebo::systems::%s' filename='%s' />"
                % (needed[name], name))
        if "<light" not in text:
            extra.append(
                "    <light name='sun' type='directional'>\n"
                "      <cast_shadows>1</cast_shadows>\n"
                "      <pose>0 0 20 0 0 0</pose>\n"
                "      <diffuse>0.9 0.9 0.9 1</diffuse>\n"
                "      <specular>0.2 0.2 0.2 1</specular>\n"
                "      <direction>-0.5 0.5 -1</direction>\n"
                "    </light>")
        text = text.replace("</world>", "\n".join(extra) + "\n  </world>")

    open(dst, "w", encoding="utf-8").write(text)
    print("written", dst, "| physics normalised | added plugins:", missing_plugins or "none")


if __name__ == "__main__":
    main()
