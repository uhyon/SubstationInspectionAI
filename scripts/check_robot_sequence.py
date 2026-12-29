#!/usr/bin/env python3
"""두 동작을 잇는 모든 순서(6 x 6)에서 로봇이 명령대로 움직이는지 본다.

앞 동작이 남긴 바퀴 방향 때문에 다음 동작이 막히는 결함을 찾는다. 먼저 scripts/drive_substation.sh --server
--no-teleop을 켠다.
  rest     앞으로 가서 바퀴를 0도로 맞추고, 앞 동작을 하고 멈춘 뒤 다음 동작을 한다(36개).
  moving   앞뒤 최고 속도에서 멈추지 않고 바로 다음 동작을 한다(12개).
  explore  여섯 동작으로 만들 수 있는 모든 바퀴 방향을 찾아가며, 방향마다 여섯 동작을 다 해 본다.
           앞뒤 최고 속도에서 바로 회전할 때만 생기는 방향도 넣는다.
움직임은 Gazebo의 실제 자세로 재고, 동작마다 로봇을 도로의 같은 자리로 옮긴다. 시간은 시뮬레이션 시간이다.
"""

import argparse
from math import cos, degrees, hypot, pi, radians, sin
import os
import subprocess
import sys
import threading
import time
import traceback

from geometry_msgs.msg import Twist
import rclpy
from sensor_msgs.msg import JointState

from check_robot_drive import MOVES, ROBOT, TELEOP, Tracker, moved, print, settled

ORIGIN = 15, -2, pi  # 앞뒤로 25 m 넘게 빈 도로 위. 서쪽을 본다.
COMMANDS = dict(MOVES)
FAST = "forward", "backward"
# 옆 이동과 회전 사이에서는 바퀴가 145도(2.5초)까지 돈다. 앞뒤는 돌리기 2.2초(125도)와 가속 2.5초가 걸린다.
# 여기에 판정 1초를 더한 것보다 길게 누른다.
HOLD = {name: 6.5 if name in FAST else 5 for name in COMMANDS}
TURNS = "turn_left", "turn_right"
STEADY = 1.0  # 마지막 1초의 평균 속도로 판정한다.


class Robot:
    def __init__(self):
        self.node = rclpy.create_node("robot_sequence_check")
        self.publisher = self.node.create_publisher(Twist, TELEOP["command_topic"], 1)
        self.steering = None
        self.node.create_subscription(JointState, "/robot/joint_states", self.receive, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        self.tracker = Tracker()
        deadline = time.monotonic() + 20
        while not (self.tracker.samples and self.steering and self.publisher.get_subscription_count()):
            if time.monotonic() > deadline:
                raise SystemExit("로봇 자세나 제어기를 찾지 못했다. 조종용 변전소를 먼저 켠다.")
            time.sleep(0.05)

    def receive(self, message):
        # 5도 단위로 묶어 같은 바퀴 방향인지 비교한다. 순서는 앞왼쪽, 앞오른쪽, 뒤왼쪽, 뒤오른쪽이다.
        angles = dict(zip(message.name, message.position))
        self.steering = tuple(5*round(degrees(angles[f"{wheel}_steering_joint"])/5)
                              for wheel in ("front_left", "front_right", "back_left", "back_right"))

    def now(self):
        return self.tracker.now()

    def send(self, name, seconds):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = map(float, COMMANDS[name])
        until = self.now()[0] + seconds
        # 시험 프로그램이 멈춰 명령이 0.5초 넘게 끊기면 제어기가 로봇을 세운다. 로봇의 결함과 구분하려고 잰다.
        self.gap, sent = 0, self.now()[0]
        while self.now()[0] < until:
            self.publisher.publish(message)
            self.gap, sent = max(self.gap, self.now()[0]-sent), self.now()[0]
            time.sleep(0.02)

    def reset(self):
        """명령을 끊어 세우고 처음 자리로 옮긴다. 바퀴 방향은 그대로 남는다."""
        begin = self.now()[0]
        while not settled(self.tracker, begin+0.6):
            if self.now()[0] > begin+6:
                raise SystemExit("로봇이 멈추지 않는다")
            time.sleep(0.02)
        # 같은 프로세스에서 요청하면 자세 수신과 겹쳐 응답을 못 받을 때가 있어 gz 명령을 따로 부른다.
        x, y, yaw = ORIGIN
        request = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}}}, '
                   f"orientation: {{w: {cos(yaw/2)}, z: {sin(yaw/2)}}}")
        result = subprocess.run(["gz", "service", "-s", "/world/substation/set_pose", "--reqtype", "gz.msgs.Pose",
                                 "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                                capture_output=True, text=True)
        if "data: true" not in result.stdout:
            raise SystemExit("로봇을 옮기지 못했다: " + result.stdout + result.stderr)
        deadline = time.monotonic() + 5
        while hypot(self.now()[1]-x, self.now()[2]-y) > 0.01 or abs(sin((self.now()[4]-yaw)/2)) > 0.005:
            if time.monotonic() > deadline:
                raise SystemExit("로봇이 처음 자리로 가지 않았다")
            time.sleep(0.02)

    def run(self, before, name, seconds):
        steering, begin = self.steering, self.now()[0]
        self.send(name, seconds)
        return self.judge(before, name, begin, steering)

    def judge(self, before, name, begin, steering):
        """마지막 1초의 속도를 명령과 비교한다. 명령 방향 95~105%, 그 밖의 성분 5% 이하여야 통과다."""
        last = self.now()
        trail = [sample for sample in self.tracker.samples if sample[0] >= begin]
        first = next(sample for sample in trail if sample[0] >= last[0]-STEADY)
        ahead, side, turn = (value/(last[0]-first[0]) for value in moved(first, last))
        # 회전은 로봇 반지름을 0.5 m로 보고 m/s로 바꿔 함께 비교한다.
        command = [COMMANDS[name][0], COMMANDS[name][1], COMMANDS[name][2]*0.5]
        actual = [ahead, side, radians(turn)*0.5]
        size = hypot(*command)
        along = sum(a*b for a, b in zip(actual, command))/size**2
        off = hypot(*(a - along*b for a, b in zip(actual, command)))/size
        good = 0.95 <= along <= 1.05 and off <= 0.05
        start = next((sample[0]-begin for sample in trail if hypot(sample[1]-trail[0][1], sample[2]-trail[0][2]) > 0.002
                      or abs(moved(trail[0], sample)[2]) > 0.2), float("nan"))
        tilt = max(sample[5] for sample in trail)
        print(f"{before:11}{name:11}{100*along:9.1f}{100*off:8.1f}{tilt:9.2f}{start:9.2f}{self.gap:7.2f}  {'ok' if good else 'FAIL'}  "
              f"{' '.join(map(str, steering))} -> {' '.join(map(str, self.steering))}")
        return good


def explore(robot):
    """해 보지 않은 (바퀴 방향, 동작)이 남지 않을 때까지, 알아낸 길로 가장 가까운 것부터 찾아간다."""
    known, good = {}, []
    robot.reset()
    while True:
        here = robot.steering
        known.setdefault(here, {})
        paths, seen = [(here, [])], {here}
        for state, path in paths:
            choices = [("", name) for name in COMMANDS]
            if not any(state):
                choices += [(before, name) for before in FAST for name in TURNS]
            untried = [choice for choice in choices if choice not in known.get(state, {})]
            if untried:
                path = path + untried[:1]
                break
            for choice, after in known[state].items():
                if after not in seen:
                    seen.add(after)
                    paths.append((after, path + [choice]))
        else:
            print(f"wheel directions found: {len(known)}")
            return good
        before, name = path[0]
        if before:
            robot.send(before, 5)
        good.append(robot.run(before, name, 6.5 if before else HOLD[name]))
        robot.reset()
        known[here][before, name] = robot.steering


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=("rest", "moving", "explore"))
    parser.add_argument("--part", type=int, choices=(1, 2), help="rest와 moving을 절반씩 나눠 잰다")
    args = parser.parse_args()
    pairs = [(before, name) for before in (FAST if args.mode == "moving" else COMMANDS) for name in COMMANDS]
    half = len(pairs)//2
    pairs = {None: pairs, 1: pairs[:half], 2: pairs[half:]}[args.part]
    rclpy.init()
    robot = Robot()
    wall, begin = time.monotonic(), robot.now()[0]
    print(f"{'before':11}{'move':11}{'along_%':>9}{'off_%':>8}{'tilt_deg':>9}{'start_s':>9}{'gap_s':>7}        steering before -> after (deg)")
    if args.mode == "explore":
        good = explore(robot)
    else:
        good = []
        for before, name in pairs:
            robot.reset()
            if args.mode == "rest":
                robot.send("forward", 2)
                robot.reset()
                robot.send(before, 2)
                robot.reset()
            else:
                robot.send(before, 5)
            good.append(robot.run(before, name, HOLD[name] if args.mode == "rest" else 6.5))
    print(f"{args.mode}: {sum(good)}/{len(good)} ok, "
          f"real time factor {(robot.now()[0]-begin)/(time.monotonic()-wall):.2f}")
    # gz.transport가 끝날 때 스레드에서 멈추는 일을 피한다.
    os._exit(not all(good))


if __name__ == "__main__":
    try:
        main()
    except BaseException as error:
        # 그냥 끝내면 gz.transport 스레드 때문에 비정상 종료하면서 이유가 가려진다.
        if not (isinstance(error, SystemExit) and error.code in (None, 0, 2)):
            traceback.print_exc()
            print(f"중단: {type(error).__name__}: {error}")
        sys.stdout.flush()
        os._exit(error.code if isinstance(error, SystemExit) and isinstance(error.code, int) else 1)
