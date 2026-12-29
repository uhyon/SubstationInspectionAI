#!/usr/bin/env python3
"""가상 터미널에서 drive_substation.sh를 켜고 실제 키 값을 넣어 조종을 시험한다.

사람이 키를 누르고 있는 것을 흉내 내, 첫 입력 뒤 0.5초부터 1초에 30번 같은 키를 보낸다.
움직임은 Gazebo의 실제 자세로 잰다. 키 시간은 실제 시간, 정지 시간은 시뮬레이션 시간이다.

--input topic은 창의 키 신호를 흉내 낸 메시지를 토픽에 넣고, --input window는 X11로 실제 창에 키를 넣는다.
window는 시험하는 동안 키보드 초점을 Gazebo 창으로 옮긴다.
"""

import argparse
import os
import pty
import signal
import subprocess
import threading
import time
from math import hypot

# 시험용 구역을 따로 써서 사용자가 켜 둔 변전소와 섞이지 않게 한다. gz를 부르기 전에 정한다.
os.environ["GZ_PARTITION"] = "substation_teleop_check"
os.environ["ROS_DOMAIN_ID"] = "78"

from gz.msgs10.int32_pb2 import Int32  # noqa: E402
import gz.transport13  # noqa: E402

from check_robot_drive import Tracker, moved, settled  # noqa: E402
from substation_sdf import SIM  # noqa: E402
from window_keys import GazeboWindow  # noqa: E402

# 회전하면 방향이 조금 어긋난 채 남으므로, 멀리 가는 앞뒤 시험을 먼저 한다.
# d 바로 뒤의 a는 바퀴가 모두 오른쪽을 볼 때 출발하지 못하던 결함을 본다. 회전 뒤에는 나타나지 않아 회전보다 먼저 한다.
KEYS = (("up", "\x1b[A"), ("down", "\x1b[B"), ("up (ESC O)", "\x1bOA"), ("d", "d"), ("a", "a"),
        ("left", "\x1b[D"), ("right", "\x1b[C"))
WINDOW_CODES = {"up": 0x01000013, "down": 0x01000015, "left": 0x01000012, "right": 0x01000014,
                "a": ord("A"), "d": ord("D"), "space": ord(" "), "q": ord("Q")}


class Terminal:
    def __init__(self, options):
        self.pid, self.fd = pty.fork()
        if self.pid == 0:
            script = str(SIM.parent / "scripts" / "drive_substation.sh")
            os.execv(script, [script, *options])
        self.text = ""
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        while True:
            try:
                data = os.read(self.fd, 4096)
            except OSError:
                return
            if not data:
                return
            self.text += data.decode(errors="ignore")

    def write(self, keys):
        os.write(self.fd, keys.encode())

    def hold(self, keys, seconds):
        begin = time.monotonic()
        self.write(keys)
        time.sleep(min(0.5, seconds))
        while time.monotonic() < begin+seconds:
            self.write(keys)
            time.sleep(1/30)

    def wait(self, seconds):
        """끝날 때까지 기다리고 종료 코드와 걸린 시간을 돌려준다."""
        begin = time.monotonic()
        while time.monotonic() < begin+seconds:
            pid, status = os.waitpid(self.pid, os.WNOHANG)
            if pid:
                return os.waitstatus_to_exitcode(status), time.monotonic()-begin
            time.sleep(0.05)
        os.kill(self.pid, signal.SIGTERM)
        raise SystemExit("조종 프로그램이 끝나지 않았다")


class TopicKeys:
    """이 PC의 Gazebo 창에서 잰 간격(첫 신호 뒤 0.66초, 그다음 0.04초)으로 키 신호를 보낸다."""

    def __init__(self):
        self.node = gz.transport13.Node()
        self.publisher = self.node.advertise("/keyboard/keypress", Int32)
        time.sleep(1)

    def tap(self, name):
        message = Int32()
        message.data = WINDOW_CODES[name]
        self.publisher.publish(message)

    def hold(self, name, seconds):
        end = time.monotonic()+seconds
        self.tap(name)
        time.sleep(min(0.66, seconds))
        while time.monotonic() < end:
            self.tap(name)
            time.sleep(0.04)


def rest(tracker):
    """멈출 때까지 기다리고, 기다리기 시작한 때부터의 (시간, 거리, 회전)을 돌려준다."""
    first = tracker.now()
    while not settled(tracker, first[0]+0.6) and tracker.now()[0] < first[0]+8:
        time.sleep(0.02)
    last = tracker.now()
    still = [s[0] for s in tracker.samples if s[0] >= first[0] and
             (hypot(s[1]-last[1], s[2]-last[2]) > 0.002 or abs(moved(s, last)[2]) > 0.2)]
    ahead, left, turn = moved(first, last)
    return (still[-1]-first[0] if still else 0), hypot(ahead, left), abs(turn)


def mixed(tracker, terminal, hold, window):
    """터미널과 창에 함께 넣어도 키를 모두 떼면 멈추는지 본다."""
    def report(name):
        seconds, distance, _ = rest(tracker)
        time.sleep(1)
        still = tracker.now()
        time.sleep(1)
        drift = hypot(*moved(still, tracker.now())[:2])
        print(f"{name}: stop {seconds:.2f} s, {distance:.3f} m, moved {drift*1000:.1f} mm in the next second", flush=True)

    def both(first, second, seconds):
        other = threading.Thread(target=terminal.hold, args=(first, seconds))
        other.start()
        hold(second, seconds)
        other.join()

    both("\x1b[A", "down", 3)
    report("terminal up + window down, both released")
    other = threading.Thread(target=terminal.hold, args=("\x1b[A", 3))
    other.start()
    time.sleep(2.5)
    hold("space", 0.05)
    other.join()
    report("terminal up, window space 0.5 s before release")
    if window:
        window.key("down", True)
        time.sleep(3)
        window.focus(False)
        report("window down still held, focus lost")
        window.key("down", False)
        window.focus()


def leftovers():
    """시험용 구역에서 아직 살아 있는 프로세스를 찾는다."""
    found = []
    for name in filter(str.isdigit, os.listdir("/proc")):
        if int(name) == os.getpid():
            continue
        try:
            with open(f"/proc/{name}/environ", "rb") as stream:
                marked = b"GZ_PARTITION=substation_teleop_check" in stream.read().split(b"\0")
            with open(f"/proc/{name}/cmdline", "rb") as stream:
                command = stream.read().replace(b"\0", b" ").decode()[:90]
        except OSError:
            continue
        if marked and command:
            found.append(f"{name} {command}")
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="Gazebo 창도 띄운다")
    parser.add_argument("--end", choices=("quit", "ctrl-c", "kill-teleop", "close-terminal", "close-window"), default="quit")
    parser.add_argument("--keys", nargs="*", choices=[name for name, _ in KEYS])
    parser.add_argument("--seconds", type=float, default=3.5, help="키를 누르고 있는 실제 시간")
    parser.add_argument("--input", choices=("terminal", "topic", "window"), default="terminal", help="키를 넣는 곳")
    parser.add_argument("--mixed", action="store_true", help="두 창에 함께 넣거나 초점을 잃는 경우를 본다")
    parser.add_argument("--brief", action="store_true", help="키 시험을 건너뛰고 켜기와 끄기만 본다")
    parser.add_argument("--screenshot", help="GUI 화면을 저장할 폴더")
    args = parser.parse_args()
    if args.input == "window" and not args.gui:
        parser.error("--input window에는 --gui가 필요하다")
    begin = time.monotonic()
    terminal = Terminal([] if args.gui else ["--server"])
    while "상태:" not in terminal.text:
        if time.monotonic() > begin+100:
            os.kill(terminal.pid, signal.SIGTERM)
            raise SystemExit("준비되지 않았다:\n" + terminal.text)
        time.sleep(0.05)
    print(f"ready in {time.monotonic()-begin:.1f} s", flush=True)
    tracker = Tracker()
    while not tracker.samples:
        time.sleep(0.05)
    sequences = {**dict(KEYS), "space": " "}
    if args.input == "window":
        window = GazeboWindow()
        window.focus()
        hold = window.hold
    elif args.input == "topic":
        hold = TopicKeys().hold
    else:
        def hold(name, seconds):
            terminal.hold(sequences[name], seconds)
    wall, sim = time.monotonic(), tracker.now()[0]
    print(f"{'key':11}{'forward_m':>10}{'left_m':>8}{'turn_deg':>9}{'stop_s':>8}{'stop_m':>8}{'stop_deg':>9}  screen", flush=True)
    for name, keys in KEYS:
        if args.brief or (args.input != "terminal" and name not in WINDOW_CODES) or (args.keys is not None and name not in args.keys):
            continue
        first = tracker.now()
        shown = len(terminal.text)
        hold(name, args.seconds)
        label = terminal.text[shown:].rpartition("상태: ")[2].strip()
        stop = rest(tracker)
        ahead, left, turn = moved(first, tracker.now())
        print(f"{name:11}{ahead:10.3f}{left:8.3f}{turn:9.1f}{stop[0]:8.2f}{stop[1]:8.3f}{stop[2]:9.1f}  {label}", flush=True)
    if not args.brief:
        # 바퀴 방향을 맞추는 시간까지 넘겨 최고 속도에 가깝게 달린 뒤 멈춘다. 넓은 쪽으로 달린다.
        hold("up" if tracker.now()[1] > 27 else "down", 5)
        hold("space", 0.05)
        print("space while moving: stop {:.2f} s, {:.3f} m, {:.1f} deg".format(*rest(tracker)), flush=True)
    if args.mixed:
        mixed(tracker, terminal, hold, window if args.input == "window" else None)
    if args.screenshot:
        subprocess.run(["gz", "service", "-s", "/gui/screenshot", "--reqtype", "gz.msgs.StringMsg", "--reptype",
                        "gz.msgs.Boolean", "--timeout", "3000", "--req", f'data: "{args.screenshot}"'], check=True)
        time.sleep(1)
    if not args.brief:
        print(f"real time factor {(tracker.now()[0]-sim)/(time.monotonic()-wall):.2f}", flush=True)

    shown = len(terminal.text)
    if args.input != "terminal":
        hold("q", 0.05)
        time.sleep(1)
        print("q in the window:", "ended" if "끝냅니다" in terminal.text[shown:] else "ignored", flush=True)
    hold("up", 2)
    before = tracker.now()
    if args.end == "quit":
        terminal.write("q")
    elif args.end == "ctrl-c":
        terminal.write("\x03")
    elif args.end == "close-terminal":
        os.close(terminal.fd)
    elif args.end == "close-window":
        for line in leftovers():
            if line.split(" ", 1)[1].startswith("gz sim -g"):
                os.kill(int(line.split()[0]), signal.SIGTERM)
    else:
        children = subprocess.run(["pgrep", "-P", str(terminal.pid), "-f", "teleop_robot.py"],
                                  capture_output=True, text=True).stdout.split()
        os.kill(int(children[0]), signal.SIGKILL)
    code, seconds = terminal.wait(20)
    print(f"end by {args.end}: exit {code}, {seconds:.1f} s, moved {hypot(*moved(before, tracker.now())[:2]):.3f} m before closing")
    remaining = leftovers()
    print("leftover processes:", remaining or "none", flush=True)
    os._exit(bool(remaining))


if __name__ == "__main__":
    main()
