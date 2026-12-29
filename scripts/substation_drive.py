#!/usr/bin/env python3
"""고정된 순찰 로봇을 ROS 2로 구동하는 로봇으로 바꾼 조종용 월드를 만든다."""

import argparse
import json
from math import cos, sin
from pathlib import Path
from xml.etree import ElementTree as ET

from substation_sdf import SIM, camera_pose, element, write_xml
from substation_view import FOLLOW_OFFSET, ROBOT

CONTROLLERS = SIM / "config" / "rbvogui_controllers.yaml"
NAMESPACE = "/robot"


def drive_world(source, destination):
    placed = json.loads(ROBOT.read_text())
    root = ET.parse(source).getroot()
    robot, = [node for node in root.findall("world/include") if node.findtext("name") == placed["id"]]
    robot.find("static").text = "false"
    plugin = element(robot, "plugin", filename="gz_ros2_control-system",
                     name="gz_ros2_control::GazeboSimROS2ControlPlugin")
    element(plugin, "robot_param", "robot_description")
    element(plugin, "robot_param_node", "robot_state_publisher")
    element(plugin, "parameters", CONTROLLERS)
    element(element(plugin, "ros"), "namespace", NAMESPACE)
    # 화면을 로봇 바로 뒤에서 시작한다. 그 뒤에는 substation_view.py --follow가 따라가게 한다.
    x, y, z = placed["xyz_m"]
    yaw = placed["yaw_rad"]
    dx, dy, dz = FOLLOW_OFFSET
    eye = (x + dx*cos(yaw) - dy*sin(yaw), y + dx*sin(yaw) + dy*cos(yaw), z + dz)
    view = root.find("world/gui/plugin/camera_pose")
    view.text = " ".join(f"{value:.9g}" for value in camera_pose(eye, (x, y, z + 0.3)))
    # 창에서 누른 키를 /keyboard/keypress로 보낸다. 안내 상자는 보이지 않게 줄인다.
    keys = element(root.find("world/gui"), "plugin", filename="KeyPublisher", name="Key publisher")
    box = element(keys, "gz-gui")
    for key, kind, value in (("showTitleBar", "bool", "false"), ("state", "string", "floating"),
                             ("width", "double", 5), ("height", "double", 5)):
        element(box, "property", value, key=key, type=kind)
    write_xml(root, destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    drive_world(args.source, args.destination)


if __name__ == "__main__":
    main()
