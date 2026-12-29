#!/usr/bin/env python3
"""실행 중인 Gazebo의 카메라 시점을 옮기거나, 선택 기능인 그림자 모드를 준비한다."""

import argparse
import json
from math import cos, sin
from pathlib import Path
import subprocess
import time
from xml.etree import ElementTree as ET

from substation_sdf import SIM, camera_pose, write_xml

VIEWS = SIM / "config" / "camera_views.yaml"
ROBOT = SIM / "config" / "patrol_robot.yaml"
FOLLOW_OFFSET = (-4.5, 0, 2.6)  # 로봇 기준 카메라 위치(m). 보기 좋게 고른 값이다.
# 화면 한 장마다 남은 거리의 몇 배를 따라갈지 정한다. 기본값 0.01로는 2.5 m/s에서 로봇이 화면 밖으로 나간다.
FOLLOW_GAIN = 0.2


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


def gui_request(service, message_type, request):
    result = subprocess.run(["gz", "service", "-s", service, "--reqtype", message_type,
                             "--reptype", "gz.msgs.Boolean", "--timeout", "2500", "--req", request],
                            capture_output=True, text=True)
    return result.returncode == 0 and "data: true" in result.stdout


def follow_robot(timeout=30):
    """화면이 로봇을 뒤쪽 위에서 따라가게 한다. 창이 뜰 때까지 기다린다."""
    robot = json.loads(ROBOT.read_text())["id"]
    x, y, z = FOLLOW_OFFSET
    deadline = time.monotonic() + timeout
    while not gui_request("/gui/follow", "gz.msgs.StringMsg", f'data: "{robot}"'):
        if time.monotonic() > deadline:
            raise SystemExit("Camera service did not accept the robot")
        time.sleep(0.5)
    if not gui_request("/gui/follow/offset", "gz.msgs.Vector3d", f"x: {x}, y: {y}, z: {z}"):
        raise SystemExit("Camera service did not accept the offset")
    # 따라가는 세기는 서비스로 바꿀 수 없어 토픽으로 보낸다.
    subprocess.run(["gz", "topic", "-t", "/gui/track", "-m", "gz.msgs.CameraTrack", "-p",
                    f'track_mode: FOLLOW, follow_target: {{name: "{robot}"}}, '
                    f"follow_offset: {{x: {x}, y: {y}, z: {z}}}, follow_pgain: {FOLLOW_GAIN}, track_pgain: {FOLLOW_GAIN}"],
                   check=True, timeout=10)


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
    parser.add_argument("--follow", action="store_true", help="화면이 순찰 로봇을 따라가게 한다")
    args = parser.parse_args()
    if args.follow:
        follow_robot()
    elif args.shadows:
        shadow_world(*args.shadows)
    elif args.view:
        move_to(views[args.view])
    else:
        parser.error("provide a camera view")


if __name__ == "__main__":
    main()
