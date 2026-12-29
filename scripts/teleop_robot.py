#!/usr/bin/env python3
"""키보드로 순찰 로봇을 조종한다. 보통은 scripts/drive_substation.sh가 켜 준다.

터미널의 키와 Gazebo 창의 키(KeyPublisher가 보내는 Qt 키 번호)를 같은 규칙으로 처리한다.
"""

import json
import os
import select
import signal
import struct
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
import gz.transport13
from gz.msgs10.int32_pb2 import Int32
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from substation_sdf import SIM

CONFIG = SIM / "config" / "teleop.yaml"
HELP = """
  로봇 조종 (이 터미널이나 Gazebo 창을 누른 뒤 키를 누르고 있으세요)

    위 / 아래          앞으로 / 뒤로
    왼쪽 / 오른쪽      제자리에서 왼쪽 / 오른쪽으로 회전
    a / d              방향은 그대로 두고 왼쪽 / 오른쪽 옆으로 이동
    스페이스           급정지
    q                  끝내기 (이 터미널에서만)

  키를 떼면 속도를 줄여 멈춥니다. 앞뒤 최고 속도는 {speed:g} m/s이고,
  그 속도에서 키를 떼면 3 m 넘게 더 갑니다. 급할 때는 스페이스를 누르세요.
  한 번에 한 방향만 됩니다. 두 창에서 함께 누르면 나중에 들어온 키를 따릅니다.
  방향을 바꾸면 바퀴부터 돌리므로, 옆으로 갈 때는 길게는 2초 뒤에 움직입니다.
"""
LABELS = {"forward": "앞으로", "backward": "뒤로", "turn_left": "왼쪽 회전", "turn_right": "오른쪽 회전",
          "side_left": "왼쪽 옆으로", "side_right": "오른쪽 옆으로"}
# 터미널 설정에 따라 방향키는 ESC [ A 또는 ESC O A로 들어온다.
ARROWS = {"A": "forward", "B": "backward", "D": "turn_left", "C": "turn_right"}
LETTERS = {"a": "side_left", "d": "side_right", " ": "stop", "q": "quit", "\x03": "quit",
           # 한글 입력 상태에서 같은 자리의 키
           "ㅁ": "side_left", "ㅇ": "side_right", "ㅂ": "quit"}
# Qt::Key_Left, Key_Up, Key_Right, Key_Down. 글자 키의 번호는 유니코드와 같다.
WINDOW_ARROWS = {0x01000012: "turn_left", 0x01000013: "forward", 0x01000014: "turn_right", 0x01000015: "backward"}


def window_action(code):
    """Gazebo 창의 키 번호를 동작으로 바꾼다.

    창에서는 끝내기를 받지 않는다. 화면을 만지다 잘못 눌러 전체가 꺼지는 것을 막고, 창은 닫기 단추로 끝낼 수 있다.
    """
    action = WINDOW_ARROWS.get(code) or (LETTERS.get(chr(code).lower()) if 0 < code < 0x10000 else None)
    return None if action == "quit" else action


def split_keys(buffer):
    """받은 글자를 동작 목록으로 바꾸고, 아직 덜 들어온 부분을 돌려준다."""
    actions = []
    while buffer:
        if buffer[0] != "\x1b":
            actions.append(LETTERS.get(buffer[0].lower()))
            buffer = buffer[1:]
            continue
        if len(buffer) == 1 or (len(buffer) == 2 and buffer[1] in "[O"):
            break
        if buffer[1] not in "[O":
            buffer = buffer[1:]
            continue
        # Ctrl이나 Shift를 함께 누른 방향키(ESC [ 1 ; 5 A)도 끝 글자로 구분한다.
        end = 2
        while end < len(buffer) and buffer[end] in "0123456789;":
            end += 1
        if end == len(buffer):
            break
        actions.append(ARROWS.get(buffer[end]))
        buffer = buffer[end+1:]
    return [action for action in actions if action], buffer


class Hold:
    """터미널도 Gazebo 창도 키를 뗀 신호를 주지 않는다. 키 반복이 끊기면 뗀 것으로 본다."""

    def __init__(self, config):
        self.first = {"terminal": config["first_press_hold_s"], "window": config["window_first_press_hold_s"]}
        self.repeat = config["repeat_hold_s"]
        self.action = None
        self.source = None
        self.until = 0
        self.lock = config["brake_lock_s"]
        self.braking = False
        self.locked_until = 0

    def brake(self, now):
        """급정지. 다른 창에서 남은 키 반복이 바로 풀지 못하게 잠깐 잠근다."""
        self.action, self.until = None, 0
        self.braking, self.locked_until = True, now + self.lock

    def press(self, action, now, source="terminal"):
        if now < self.locked_until:
            return
        self.braking = False
        # 첫 입력 뒤에는 키 반복이 시작될 때까지 기다리고, 반복 중에는 짧게 기다린다.
        repeating = (action, source) == (self.action, self.source) and now < self.until
        self.until = now + (self.repeat if repeating else self.first[source])
        self.action, self.source = action, source

    def current(self, now):
        if now >= self.until:
            self.action = None
        return self.action


def velocities(config):
    """동작별 (앞, 왼쪽, 왼쪽 회전) 명령.

    제어기는 앞뒤 성분이 정확히 0인 옆 명령에서 계산 오차의 부호에 따라 바퀴 방향을 매번 뒤집는다.
    바퀴가 이미 반대쪽 옆을 보고 있으면 출발하지 못하므로, 옆 명령에 아주 작은 앞 성분을 더한다.
    """
    forward, sideways, turn = config["forward_mps"], config["sideways_mps"], config["turn_radps"]
    bias = config["sideways_forward_bias_mps"]
    return {None: (0, 0, 0), "forward": (forward, 0, 0), "backward": (-forward, 0, 0),
            "side_left": (bias, sideways, 0), "side_right": (bias, -sideways, 0),
            "turn_left": (0, 0, turn), "turn_right": (0, 0, -turn)}


def main():
    if not sys.stdin.isatty():
        raise SystemExit("키보드 조종은 터미널에서 실행하세요.")
    config = json.loads(CONFIG.read_text())
    commands = velocities(config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("substation_teleop")
    publisher = node.create_publisher(Twist, config["command_topic"], 1)
    emergency = node.create_publisher(Bool, config["emergency_topic"], 1)
    # Gazebo 창의 키는 다른 스레드로 들어온다. 파이프로 넘겨 터미널 키와 한 곳에서 차례로 처리한다.
    window_keys, window_input = os.pipe()
    os.set_blocking(window_input, False)

    def receive(message):
        try:
            os.write(window_input, struct.pack("<i", message.data))
        except BlockingIOError:
            pass

    window = gz.transport13.Node()
    if not window.subscribe(Int32, config["window_key_topic"], receive):
        print("Gazebo 창의 키를 받지 못합니다. 이 터미널에서만 조종됩니다.", file=sys.stderr)

    def send(action, brake=False):
        emergency.publish(Bool(data=brake))
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = map(float, commands[action])
        publisher.publish(message)

    def stop_signal(*_):
        raise KeyboardInterrupt

    for number in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, stop_signal)
    terminal = sys.stdin.fileno()
    saved = termios.tcgetattr(terminal)
    period = 1/config["publish_hz"]
    hold, buffer, shown = Hold(config), "", ""
    try:
        tty.setcbreak(terminal)
        print(HELP.format(speed=config["forward_mps"]), flush=True)
        running, next_send = True, time.monotonic()
        while running:
            wait = max(0, next_send-time.monotonic())
            pressed = []
            ready = select.select([terminal, window_keys], [], [], wait)[0]
            if window_keys in ready:
                data = os.read(window_keys, 1024)
                actions = (window_action(code) for code, in struct.iter_unpack("<i", data))
                pressed += [(action, "window") for action in actions if action]
            if terminal in ready:
                data = os.read(terminal, 1024)
                if not data:
                    break
                actions, buffer = split_keys(buffer + data.decode(errors="ignore"))
                pressed += [(action, "terminal") for action in actions]
            now = time.monotonic()
            for action, source in pressed:
                if action == "quit":
                    running = False
                elif action == "stop":
                    hold.brake(now)
                else:
                    hold.press(action, now, source)
            action = hold.current(now)
            if pressed or now >= next_send:
                send(action, hold.braking)
                next_send = now + period
            label = LABELS.get(action, "급정지" if hold.braking else "정지")
            if publisher.get_subscription_count() == 0:
                label = "로봇과 연결되지 않음"
            if label != shown:
                print(f"\r\x1b[K  상태: {label}", end="", flush=True)
                shown = label
    except (KeyboardInterrupt, OSError):
        pass
    finally:
        for _ in range(3):
            send(None, brake=True)
            time.sleep(0.03)
        try:
            termios.tcsetattr(terminal, termios.TCSADRAIN, saved)
            print("\n  조종을 끝냅니다.", flush=True)
        except (termios.error, OSError):
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    main()
    # gz.transport가 끝날 때 스레드에서 멈추는 일을 피한다.
    os._exit(0)
