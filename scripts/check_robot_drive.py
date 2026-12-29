#!/usr/bin/env python3
"""조종용 변전소에서 로봇에 명령을 보내고 Gazebo의 실제 자세로 움직임을 잰다.

먼저 scripts/drive_substation.sh --server --no-teleop을 켠다. 시간은 모두 시뮬레이션 시간이다.
"""

import argparse
from functools import partial
import json
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin
import os
import time

from geometry_msgs.msg import Twist
from gz.msgs10.pose_v_pb2 import Pose_V
import gz.transport13
import rclpy

from substation_sdf import SIM
from teleop_robot import velocities

print = partial(print, flush=True)
TELEOP = json.loads((SIM / "config" / "teleop.yaml").read_text())
ROBOT = json.loads((SIM / "config" / "patrol_robot.yaml").read_text())["id"]
# 이름, (앞 m/s, 왼쪽 m/s, 왼쪽 회전 rad/s). 조종 프로그램이 보내는 값을 그대로 쓴다.
MOVES = tuple((name, command) for name, command in velocities(TELEOP).items() if name)


class Tracker:
    """Gazebo가 발행하는 실제 자세를 (시각, x, y, z, yaw, 기울기 도)로 모은다."""

    def __init__(self):
        self.samples = []
        self.node = gz.transport13.Node()
        self.node.subscribe(Pose_V, "/world/substation/dynamic_pose/info", self.receive)

    def receive(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec*1e-9
        for pose in message.pose:
            if pose.name == ROBOT:
                q = pose.orientation
                yaw = atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                self.samples.append((stamp, pose.position.x, pose.position.y, pose.position.z, yaw,
                                     degrees(acos(max(-1, min(1, 1 - 2*(q.x*q.x + q.y*q.y)))))))

    def now(self):
        return self.samples[-1]


def settled(tracker, earliest):
    """최근 0.4초 동안 움직이지 않았는지 본다."""
    last = tracker.now()
    recent = [s for s in tracker.samples[-200:] if s[0] >= last[0]-0.4]
    return last[0] > earliest and all(
        hypot(s[1]-last[1], s[2]-last[2]) < 0.0005 and abs(s[4]-last[4]) < 0.0005 for s in recent)


def moved(first, last):
    """출발 자세에서 본 (앞, 왼쪽, 회전각 도)."""
    dx, dy = last[1]-first[1], last[2]-first[2]
    turn = (last[4]-first[4]+pi) % (2*pi) - pi
    return cos(first[4])*dx + sin(first[4])*dy, -sin(first[4])*dx + cos(first[4])*dy, degrees(turn)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, help="명령 하나를 보내는 시간. 기본값은 앞뒤 6, 나머지 5")
    parser.add_argument("--stop", choices=("zero", "silence"), default="silence",
                        help="멈추는 방법: 0 명령을 보냄, 또는 명령을 끊음")
    parser.add_argument("--only", nargs="*", choices=[name for name, _ in MOVES])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("robot_drive_check")
    publisher = node.create_publisher(Twist, TELEOP["command_topic"], 1)
    tracker = Tracker()
    deadline = time.monotonic() + 20
    while not (tracker.samples and publisher.get_subscription_count()):
        if time.monotonic() > deadline:
            raise SystemExit("로봇 자세나 제어기를 찾지 못했다. 조종용 변전소를 먼저 켠다.")
        time.sleep(0.05)

    def send(command, until):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = map(float, command)
        while tracker.now()[0] < until:
            publisher.publish(message)
            time.sleep(0.02)

    wall, begin = time.monotonic(), tracker.now()[0]
    print(f"{'move':11}{'forward_m':>10}{'left_m':>9}{'turn_deg':>10}{'steady_%':>9}{'moving_s':>9}{'stop_s':>8}{'stop_m':>8}{'stop_deg':>9}{'reach_s':>9}{'reach_m':>9}")
    for name, command in MOVES:
        if args.only and name not in args.only:
            continue
        first = tracker.now()
        send(command, first[0]+(args.seconds or (6 if abs(command[0]) > 0.1 else 5)))
        released = tracker.now()
        while not (settled(tracker, released[0]+0.6) or tracker.now()[0] > released[0]+6):
            if args.stop == "zero":
                send((0, 0, 0), tracker.now()[0]+0.02)
            time.sleep(0.02)
        last = tracker.now()
        trail = [sample for sample in tracker.samples if sample[0] >= first[0]]
        # 2 mm 또는 0.2도 넘게 남은 마지막 시각을 정지 시각으로 본다.
        still = [s[0] for s in trail if s[0] >= released[0] and
                 (hypot(s[1]-last[1], s[2]-last[2]) > 0.002 or abs(moved(s, last)[2]) > 0.2)]
        start = next((s[0] for s in trail if hypot(s[1]-first[1], s[2]-first[2]) > 0.002
                      or abs(moved(first, s)[2]) > 0.2), first[0])
        ahead, left, turn = moved(first, last)
        slide = moved(released, last)
        # 명령의 마지막 1초 동안 낸 속도를 명령 값과 비교한다.
        early = next(s for s in trail if s[0] >= released[0]-1)
        x, y, turned = (value/(released[0]-early[0]) for value in moved(early, released))
        steady = 100*(x*command[0] + y*command[1] + radians(turned)*command[2]) / sum(value*value for value in command)
        # 0.1초 평균 속력이 명령의 99%에 처음 닿은 때. 회전은 자리가 변하지 않아 재지 않는다.
        reached, goal = f"{'-':>9}{'-':>9}", hypot(*command[:2])
        behind = 0
        for s in trail if goal else ():
            while trail[behind][0] < s[0]-0.1:
                behind += 1
            old = trail[max(0, behind-1)]
            if s[0] > old[0] and hypot(s[1]-old[1], s[2]-old[2]) >= 0.99*goal*(s[0]-old[0]):
                reached = f"{s[0]-start:9.2f}{hypot(s[1]-first[1], s[2]-first[2]):9.2f}"
                break
        print(f"{name:11}{ahead:10.3f}{left:9.3f}{turn:10.1f}{steady:9.1f}{start-first[0]:9.2f}"
              f"{(still[-1]-released[0]) if still else 0:8.2f}{hypot(*slide[:2]):8.3f}{abs(slide[2]):9.1f}{reached}")
    heights = [sample[3] for sample in tracker.samples]
    print(f"height range {min(heights):.4f} to {max(heights):.4f} m, "
          f"max tilt {max(sample[5] for sample in tracker.samples):.2f} deg, "
          f"real time factor {(tracker.now()[0]-begin)/(time.monotonic()-wall):.2f}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
    # gz.transport가 끝날 때 스레드에서 멈추는 일을 피한다.
    os._exit(0)
