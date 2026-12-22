#!/usr/bin/env python3
"""Move the running Gazebo camera or prepare the optional shadow mode."""

import argparse
import json
from math import cos, sin
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

from substation_sdf import SIM, camera_pose, write_xml

VIEWS = SIM / "config" / "camera_views.yaml"


def move_to(view):
    x, y, z, _, pitch, yaw = camera_pose(view["eye_xyz_m"], view["look_at_xyz_m"])
    cp, sp = cos(pitch/2), sin(pitch/2)
    cy, sy = cos(yaw/2), sin(yaw/2)
    request = (f"pose: {{position: {{x: {x}, y: {y}, z: {z}}}, "
               f"orientation: {{x: {-sp*sy}, y: {sp*cy}, z: {cp*sy}, w: {cp*cy}}}}}")
    result = subprocess.run(["gz", "service", "-s", "/gui/move_to/pose",
                             "--reqtype", "gz.msgs.GUICamera", "--reptype", "gz.msgs.Boolean",
                             "--timeout", "2500", "--req", request],
                            capture_output=True, text=True)
    if result.returncode or "data: true" not in result.stdout:
        raise SystemExit(result.stdout.strip() or result.stderr.strip() or "Camera service did not accept the pose")


def shadow_world(source, destination):
    root = ET.parse(source).getroot()
    root.find("world/scene/shadows").text = "true"
    root.find("world/light/cast_shadows").text = "true"
    for model in root.findall("world/model"):
        if model.get("name") in {"site", "perimeter_fence"}:
            continue
        for cast in model.findall("link/visual/cast_shadows"):
            cast.text = "true"
    write_xml(root, destination)


def main():
    views = json.loads(VIEWS.read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("view", nargs="?", choices=views)
    parser.add_argument("--shadows", nargs=2, type=Path, metavar=("SOURCE", "DESTINATION"))
    args = parser.parse_args()
    if args.shadows:
        shadow_world(*args.shadows)
    elif args.view:
        move_to(views[args.view])
    else:
        parser.error("provide a camera view")


if __name__ == "__main__":
    main()
