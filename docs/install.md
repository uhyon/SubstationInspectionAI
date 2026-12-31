# 새 PC에 설치하기

Windows의 WSL2 Ubuntu 24.04 기준입니다. Ubuntu PC라면 1번을 건너뜁니다. 필요한 것만 위에서부터 차례로 설치하면 됩니다.

| 순서 | 설치할 것 | 필요한 때 | 확인 상태 |
|---|---|---|---|
| 1 | WSL2 Ubuntu 24.04 | 모든 작업 | 실행 PC에서 사용 중 |
| 2 | Gazebo Harmonic | 가상 변전소 실행 | 실행 PC에서 확인 (Gazebo Sim 8.16.0) |
| 3 | Python 패키지 (실행용) | 학습한 모델 실행 | 빈 Python 3.12에 설치해 확인 |
| 4 | Python 패키지 (학습용) | 모델 학습 | CPU용 PyTorch 설치만 확인 전 |
| 5 | ROS 2 Jazzy와 RB-VOGUI | 로봇 주행 | 실행 PC에 설치하고 자율주행으로 점검 자리 10곳 순찰까지 확인. 자율주행 코드는 저장소에 없음 |

**아무것도 없는 PC에서 1번부터 5번까지 이어서 해 보지는 않았습니다.** 위 표는 단계마다 따로 확인한 것입니다.

## 1. WSL2 Ubuntu 24.04

Windows PowerShell을 관리자 권한으로 열고 실행합니다. 끝나면 PC를 다시 켭니다.

```powershell
wsl --install -d Ubuntu-24.04
```

여기부터는 모두 **Ubuntu 터미널**에서 합니다.

## 2. Gazebo Harmonic과 가상 변전소

```bash
sudo apt-get update
sudo apt-get install -y curl lsb-release gnupg git
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y gz-harmonic
```

저장소를 받아 실행합니다.

```bash
git clone https://github.com/uhyon/SubstationInspectionAI.git
cd SubstationInspectionAI
./scripts/launch_substation.sh
```

변전소 화면이 열리면 끝입니다. 공식 안내: [Gazebo Harmonic 설치](https://gazebosim.org/docs/harmonic/install_ubuntu/)

## 3. Python 패키지 (실행용)

저장소 폴더에서 합니다. 약 320MB를 씁니다. 모델과 판단 코드는 아직 저장소에 없으므로, 지금은 환경만 미리 갖추는 단계입니다.

```bash
sudo apt-get install -y python3-venv
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -c "import cv2, numpy, onnxruntime; print('설치됨')"
```

다음부터는 터미널을 열 때마다 `source .venv/bin/activate`만 실행합니다.

## 4. Python 패키지 (학습용)

모델을 학습할 PC에만 설치합니다. 3번과 같은 `.venv`에 설치해도 됩니다.

```bash
pip install -r requirements-train.txt
python -c "import torch, ultralytics; print(torch.__version__)"
```

`2.14.1+cpu`가 나오면 맞습니다.

- **확인한 것**: 같은 버전의 PyTorch(그래픽카드용)로 짧은 학습부터 ONNX 변환까지 CPU에서 돌렸습니다.
- **확인 전**: CPU용 설치 파일은 공식 저장소에 있는 것만 확인했고, 설치해 보지는 않았습니다.
- **주의**: `ultralytics`나 `opencv-python`을 따로 설치하지 않습니다. OpenCV가 두 벌 깔려 오류가 날 수 있습니다.
- 학습 프로그램 Ultralytics의 라이선스는 AGPL-3.0입니다.

## 5. ROS 2 Jazzy와 RB-VOGUI

로봇 주행 작업을 할 때만 설치합니다. 먼저 ROS 2를 설치합니다.

```bash
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

이어서 로봇 모형을 받아 빌드합니다. 저장소 밖의 폴더(`~/ros2_ws`)에 만듭니다.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
vcs import --input https://raw.githubusercontent.com/RobotnikAutomation/robotnik_simulation/refs/heads/jazzy-devel/dependencies/repos/robotnik_simulation.jazzy.repos src/
cd ~/ros2_ws/src/robotnik/robotnik_simulation
sudo apt-get install -y ./debs/ros-jazzy-*.deb
cd ~/ros2_ws
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

- `sudo rosdep init`은 처음 한 번만 필요합니다. 이미 있다는 오류가 나오면 그냥 넘어갑니다.
- ROS 2와 함께 설치되는 Gazebo는 8.15.0이고 2번에서 설치한 것은 8.16.0입니다. 로봇 조종은 이 PC의 Gazebo 8.16.0에서 확인했고, 8.15.0에서는 확인하지 않았습니다.
- ROS 2를 켠 터미널과 `.venv`를 켠 터미널은 따로 씁니다. 둘을 한 터미널에서 쓰는 것은 확인하지 않았습니다.
- 공식 안내: [ROS 2 Jazzy 설치](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), [RB-VOGUI 시뮬레이션 설치](https://github.com/RobotnikAutomation/robotnik_simulation/blob/jazzy-devel/robotnik_gazebo_ignition/README.md)
