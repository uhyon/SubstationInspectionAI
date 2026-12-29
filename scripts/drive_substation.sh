#!/usr/bin/env bash
# 변전소를 열고 순찰 로봇을 키보드로 조종한다.
set -euo pipefail

usage() {
    cat <<'TEXT'
사용법: ./scripts/drive_substation.sh [--server] [--no-teleop]
  --server      Gazebo 창 없이 실행한다
  --no-teleop   키보드 조종 없이 켜 둔다 (Ctrl+C로 종료)
TEXT
}

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
gui=true
teleop=true
while [[ $# -gt 0 ]]; do
    case "$1" in
        --server) gui=false ;;
        --no-teleop) teleop=false ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done
if "$teleop" && [[ ! -t 0 ]]; then
    printf '%s\n' '키보드 조종은 터미널에서 실행하세요. 조종 없이 켜려면 --no-teleop을 붙입니다.' >&2
    exit 2
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    printf '%s\n' 'ROS 2 Jazzy가 없습니다. docs/install.md를 참고하세요.' >&2
    exit 127
fi
set +u
source /opt/ros/jazzy/setup.bash
set -u
for package in gz_ros2_control robotnik_controllers joint_state_broadcaster ros_gz_bridge robot_state_publisher; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        printf 'ROS 2 패키지가 없습니다: %s\n' "$package" >&2
        exit 127
    fi
done

# 다른 변전소 창이나 다른 PC의 ROS 2와 섞이지 않게 한다.
export GZ_PARTITION="${GZ_PARTITION:-substation_drive}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export GZ_SIM_RESOURCE_PATH="$repo_root/simulation/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/ros/jazzy/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"

exec 9>"${XDG_RUNTIME_DIR:-/tmp}/substation_drive_$GZ_PARTITION.lock"
if ! flock -n 9; then
    printf '%s\n' '조종용 변전소가 이미 켜져 있습니다. 먼저 켠 것을 끄고 다시 실행하세요.' >&2
    exit 1
fi

work="$(mktemp -d)"
log="$work/drive.log"
groups=()
watcher=""
terminal="$(stty -g 2>/dev/null || true)"
start() {
    # 프로그램마다 새 프로세스 그룹을 만들어 끝낼 때 자식까지 함께 끈다.
    setsid "$@" >>"$log" 2>&1 </dev/null 9>&- &
    groups+=("$!")
}
stop_all() {
    trap '' INT TERM HUP
    [[ -z "$terminal" ]] || stty "$terminal" 2>/dev/null || true
    local signal group alive
    # 백그라운드로 띄운 프로그램은 INT를 무시하므로 TERM부터 보낸다.
    for signal in TERM KILL; do
        alive=false
        for group in "${groups[@]}"; do
            kill "-$signal" -- "-$group" 2>/dev/null && alive=true
        done
        "$alive" || break
        for _ in {1..30}; do
            alive=false
            for group in "${groups[@]}"; do
                kill -0 -- "-$group" 2>/dev/null && alive=true
            done
            "$alive" || break 2
            sleep 0.1
        done
    done
    [[ -z "$watcher" ]] || kill "$watcher" 2>/dev/null || true
    rm -rf -- "$work"
}
fail() {
    printf '%s\n마지막 기록:\n' "$1" >&2
    tail -n 25 "$log" >&2
    exit 1
}
trap stop_all EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

/usr/bin/python3 "$repo_root/scripts/substation_drive.py" "$repo_root/simulation/worlds/substation.sdf" "$work/drive.sdf"
/usr/bin/python3 - "$repo_root/simulation/models/robotnik_rbvogui/rbvogui.urdf" "$work/state.yaml" <<'PY'
import json, pathlib, sys
source, target = map(pathlib.Path, sys.argv[1:])
parameters = {"use_sim_time": True, "robot_description": source.read_text()}
target.write_text(json.dumps({"/**": {"ros__parameters": parameters}}))
PY

printf '%s\n' '변전소를 여는 중입니다...'
start ros2 run robot_state_publisher robot_state_publisher --ros-args -r __ns:=/robot --params-file "$work/state.yaml"
start ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
# gz sim 하나로 켜면 서버와 창이 다른 프로세스 그룹으로 빠져나가 남을 수 있어 따로 켠다.
start gz sim -s -r "$work/drive.sdf"
if "$gui"; then
    # 그래픽 장치 없이 CPU로 그리면 창이 코어를 모두 써서 물리 계산이 느려진다. 그리는 스레드를 4개로 줄인다.
    # 12스레드 PC에서 잰 실험용 값이다. 사용자가 정한 값이 있거나 스레드가 8개보다 적은 PC면 그대로 둔다.
    if [[ -z "${LP_NUM_THREADS+x}" && "$(nproc)" -ge 8 ]]; then
        start env LP_NUM_THREADS=4 gz sim -g
    else
        start gz sim -g
    fi
fi
if ! ros2 run controller_manager spawner joint_state_broadcaster robotnik_base_control \
        -c /robot/controller_manager --controller-manager-timeout 60 >>"$log" 2>&1 9>&-; then
    fail '로봇 제어기를 켜지 못했습니다.'
fi
if "$gui"; then
    # 화면이 로봇 뒤쪽 위에서 따라가게 한다. 실패해도 조종에는 지장이 없다.
    /usr/bin/python3 "$repo_root/scripts/substation_view.py" --follow >>"$log" 2>&1 \
        || printf '%s\n' '화면이 로봇을 따라가게 하지 못했습니다. 조종은 됩니다.' >&2
fi

watch() {
    # 창을 닫거나 Gazebo가 죽으면 조종도 함께 끝낸다.
    local group
    while sleep 0.5; do
        for group in "${groups[@]}"; do
            if ! kill -0 -- "-$group" 2>/dev/null; then
                pkill -TERM -P "$$" -f teleop_robot.py
                return
            fi
        done
    done
}

if "$teleop"; then
    watch 9>&- &
    watcher=$!
    /usr/bin/python3 "$repo_root/scripts/teleop_robot.py"
else
    printf '%s\n' '로봇이 준비됐습니다. Ctrl+C로 끝냅니다.'
    wait -n "${groups[@]}" || true
    fail 'Gazebo나 ROS 2 프로그램이 먼저 끝났습니다.'
fi
