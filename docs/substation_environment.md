# Gazebo 변전소 환경

승인된 STEP 6.2 기준 설계 v0.2를 바탕으로 구성한 가상의 154/22.9 kV 옥외 AIS 변전소다. 부지 중심은 월드 원점이며 동쪽은 +X, 북쪽은 +Y, 위쪽은 +Z다. 길이는 m, 각도는 rad를 사용한다. 부지는 100 × 80 m이고 주 순찰로는 Y=-4~+4 m다. 베이 중심은 서쪽부터 LB01(-36 m), TB01(-12 m), TB02(+12 m), LB02(+36 m)다.

## 실행

Gazebo Harmonic(Sim 8)이 설치된 환경에서 저장소 루트 기준으로 실행한다. 실행 스크립트가 로컬 모델 경로를 설정한다. 월드와 모델은 로컬 파일을 참조하므로 Fuel 접속이 필요 없다. 기본 GUI는 부지 전체를 바라보며 그림자를 끈 상태로 시작한다. [Gazebo Harmonic 설치 문서](https://gazebosim.org/docs/harmonic/install_ubuntu/)

```bash
./scripts/launch_substation.sh
```

```bash
./scripts/launch_substation.sh --baseline                   # 개선 전 월드
./scripts/launch_substation.sh --shadows                    # 그림자 품질 모드
./scripts/launch_substation.sh --asset-test                  # 피뢰기 1상 GUI
./scripts/launch_substation.sh --asset-test --server --iterations 1000
./scripts/launch_substation.sh --server --iterations 1000
```

WSLg에서 X 디스플레이에 접속할 수 있다면 `LIBGL_ALWAYS_SOFTWARE=1 ./scripts/launch_substation.sh`로 Mesa 소프트웨어 렌더링을 선택할 수 있다. 실제 성능은 렌더러와 화면 크기에 따라 달라진다. [Gazebo Harmonic 그래픽 문제 해결](https://gazebosim.org/docs/harmonic/troubleshooting/)

## 로봇 조종

순찰 로봇 RB-VOGUI를 키보드로 움직인다. ROS 2 Jazzy와 `gz_ros2_control`, `robotnik_controllers`, `joint_state_broadcaster`, `ros_gz_bridge`가 필요하다. 자율주행과 센서 신호는 들어 있지 않다. 위의 `launch_substation.sh`는 ROS 2 없이 고정된 로봇을 보여 주며 그대로 쓸 수 있다.

```bash
./scripts/drive_substation.sh            # Gazebo 창과 키보드 조종
./scripts/drive_substation.sh --server   # 창 없이 키보드 조종
```

명령을 실행한 터미널이나 Gazebo 창을 누른 뒤 키를 누르고 있는다. 두 창에서 같은 키를 쓴다.

| 키 | 동작 | 명령 속도 |
|---|---|---|
| 위 / 아래 | 앞으로 / 뒤로 | 2.5 m/s (실제 RB-VOGUI 자료표의 최고 속도) |
| 왼쪽 / 오른쪽 | 제자리 회전 | 0.5 rad/s (설계 가정) |
| `a` / `d` | 방향은 그대로 두고 왼쪽 / 오른쪽 옆으로 | 0.3 m/s (설계 가정) |
| 스페이스 | 급정지 | 0 |
| `q`, Ctrl+C | 로봇을 세우고 모두 끝내기. 터미널에서만 된다 | |

- 키를 떼면 속도를 줄여 멈춘다. **최고 속도에서는 약 2.6초, 3.6 m를 더 간다.** 급할 때는 스페이스를 누른다. 최고 속도에서 약 0.3초, 0.4 m 만에 선다.
- 터미널과 창은 키를 뗀 신호를 주지 않아서 키 반복이 0.2초 끊기면 뗀 것으로 본다. 처음 한 번 누르면 키 반복을 기다리느라 터미널은 0.6초, 창은 0.8초 동안 명령이 이어진다.
- 옆 이동 명령에는 앞 성분 0.0001 m/s를 섞는다. 제조사 제어기가 앞뒤 성분이 정확히 0인 옆 명령에서 멈춰 있을 수 있기 때문이다. **다른 프로그램이 `cmd_vel`로 옆 이동을 보낼 때도 같은 처리가 필요하다.** 근거는 `PLANS.md`에 있다.
- 두 창에서 함께 누르면 나중에 들어온 키를 따른다. 창이 초점을 잃으면 키를 뗀 것과 같다. 창의 `q`는 잘못 눌러 전체가 꺼지지 않게 받지 않는다.
- 창을 CPU로 그릴 때 물리 계산이 느려지지 않게 그리는 스레드를 4개로 줄인다. 다른 값을 쓰려면 `LP_NUM_THREADS`를 정하고 실행한다.
- 이동 방향을 바꾸면 바퀴부터 돌린다. 바퀴는 1초에 1 rad를 돌아 옆으로 갈 때는 약 1.6초(시뮬레이션 시간) 뒤에 출발한다.
- Gazebo 창을 닫거나 조종 프로그램이 죽어도 전체가 끝난다. 명령이 끊기면 제어기도 0.5초 뒤 바퀴를 세운다.
- 다른 변전소 창과 섞이지 않게 `GZ_PARTITION=substation_drive`를 쓴다. 다른 터미널에서 시점을 바꿀 때 같은 값을 붙인다. 두 번 켜면 두 번째는 실행되지 않는다.

조종용 월드는 실행할 때 `substation.sdf`의 고정된 로봇을 구동 로봇으로 바꿔 임시로 만든다. 로봇은 한 대다. [월드 변환](../scripts/substation_drive.py) · [제어기 설정](../simulation/config/rbvogui_controllers.yaml) · [조종 설정](../simulation/config/teleop.yaml)

| 이름 | 형식 | 뜻 |
|---|---|---|
| `/robot/robotnik_base_control/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | 조종 명령. `linear.x` 앞(m/s), `linear.y` 왼쪽(m/s), `angular.z` 왼쪽 회전(rad/s) |
| `/robot/robotnik_base_control/emergency` | `std_msgs/msg/Bool` | `true`면 급정지. 이동 키를 누르면 `false`로 풀린다 |
| `/keyboard/keypress` (Gazebo 토픽) | `gz.msgs.Int32` | Gazebo 창에서 누른 키의 Qt 번호. 누를 때와 반복될 때만 온다 |
| `/robot/robotnik_base_control/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 시각이 붙은 명령. 조종 프로그램은 쓰지 않는다 |
| `/robot/robotnik_base_control/odom` | `nav_msgs/msg/Odometry` | 제어기가 명령으로 계산한 위치. 실제 위치가 아니다 |
| `/robot/joint_states` | `sensor_msgs/msg/JointState` | 바퀴와 조향 각도(rad, rad/s) |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `odom` → `base_footprint` → 로봇 각 부분 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 시뮬레이션 시각 |

`base_footprint`는 로봇 중심의 바닥이고 +X가 앞, +Y가 왼쪽, +Z가 위다. `odom`은 켠 자리에서 시작하므로 월드 좌표와 다르다. 조종 프로그램은 이동 명령과 급정지 상태를 1초에 20번, QoS는 reliable, 깊이 1로 보낸다.

조종 시험은 아래 명령으로 다시 한다. 두 번째와 세 번째 명령은 첫 번째가 켜진 동안 다른 터미널에서 ROS 2 환경을 읽고 실행하며, `GZ_PARTITION=substation_drive`와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 붙인다.

```bash
./scripts/drive_substation.sh --server --no-teleop   # 조종 없이 켜기
python3 scripts/check_robot_drive.py                  # 여섯 방향 이동과 정지 거리
python3 scripts/check_robot_sequence.py rest          # 두 동작을 잇는 36개 순서. moving, explore도 있다
python3 scripts/check_robot_teleop.py [--gui]         # 가상 터미널로 키를 넣는 시험(혼자 켜고 끈다)
python3 scripts/check_robot_teleop.py --gui --input window --mixed   # 실제 Gazebo 창에 키를 넣는 시험. 키보드 초점을 가져간다
```

## 카메라 시점

전체 월드 GUI를 연 뒤 다른 터미널에서 `python3 scripts/substation_view.py <시점>`을 실행한다. `GZ_PARTITION`을 사용했다면 두 터미널에서 값을 맞춘다. 시점은 눈 위치와 주시점으로 저장하며 단위는 m다. [카메라 설정](../simulation/config/camera_views.yaml)

| 시점 | 명령 인수 | 카메라 XYZ | 주시점 XYZ | Gazebo 캡처 |
|---|---|---|---|---|
| 조감도 | `overview` | (71, -90, 84) | (1, 1, 1.5) | [이미지](substation_screenshots/overview.jpg) |
| 주변압기 | `transformer` | (-22.5, -23, 11) | (-12, -13, 3.4) | [이미지](substation_screenshots/transformer.jpg) |
| 인입선 베이 | `line-bay` | (-48, 17, 11) | (-36, 29, 5) | [이미지](substation_screenshots/line-bay.jpg) |
| 순찰로 | `patrol` | (-28, 1.2, 1.5) | (-38, 26, 2) | [이미지](substation_screenshots/patrol.jpg) |

## 모델 및 배치

주요 설비는 기능 단위 26개, 물리적 모델 인스턴스 54개다. TR·CB·DS의 월드 이름은 레지스트리 ID와 같고 CT·CVT·LA·ES는 ID에 `_A`, `_B`, `_C`를 붙인다. 변압기 정격, 각 베이의 직렬 설비와 분기, 22.9 kV 반 구성은 [설비 레지스트리](../simulation/config/equipment_registry.yaml)에 있다. YAML 파일은 JSON 호환 문법으로 작성해 Python 표준 라이브러리로 읽을 수 있다.

| 설비 | 기능 단위 | 월드 인스턴스 | 원본 메시당 삼각형 |
|---|---:|---:|---:|
| 주변압기 TR | 2 | 2 | 9,400 |
| 차단기 CB | 4 | 4 | 4,508 |
| 단로기 DS | 6 | 6 | 6,612 |
| 변류기 CT | 4 | 12 | 100 |
| 계기용 변압기 CVT | 2 | 6 | 252 |
| 피뢰기 LA | 4 | 12 | 348 |
| 접지개폐기 ES | 4 | 12 | 584 |

kernelCAD CC0 1.0 원본 GLB 9종을 확보했다. 주요 설비 7종에 인입 철구조물과 모선 지지 애자 2종을 추가했다. 대체 설비 모델은 0종이다. [자산 매니페스트](../simulation/assets/asset_manifest.yaml)에 모델명, 원본 페이지와 다운로드 URL, 라이선스, 형식, 원본 바이트 수, 원본·실행 메시 SHA-256, Z-up 기준 경계와 크기, 삼각형 수, 수정 내역을 기록했다. [kernelCAD 카탈로그](https://kernelcad.com/catalog/grid-substation/), [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/)

- SDF는 glTF의 Y-up을 +90° 회전해 Z-up으로 맞춘다. GLB는 원본 카탈로그의 루트 변환에서 mm를 m로 환산한다. Gazebo Harmonic의 gz-common 5는 GLB 로딩에 Assimp를 사용한다. [gz-common 5 메시 로더](https://github.com/gazebosim/gz-common/blob/gz-common5/graphics/src/MeshManager.cc)
- 접지개폐기 GLB의 블레이드는 단상 모듈의 힌지 기준으로 72° 들어 올렸다. 인입 철구조물의 남북 치수는 도체 끝이 부지 안에 들어오도록 원본의 32%로 조정했다. CT·CVT는 지지대와 간략한 접속부를 SDF 도형으로 추가했다.
- 인입 베이는 북쪽에서 인입 철구조물 → 선로측 DS → CT → CB → 모선측 DS → 154 kV 공통 모선 순서다. CVT와 LA는 인입측 분기다. 변압기 베이는 공통 모선 → DS → CB → CT → TR 순서이며, TR 연결 도체가 주 순찰로 위를 지난다. LA와 평상시 열린 ES는 분기로 표현했다.
- TR01과 TR02의 22.9 kV 측 케이블은 트렌치로 내려간다. 옥내 배전반 A/B와 4회선 피더, 평상시 열린 모선연락 차단기는 레지스트리에 기록했다. 월드에는 건물 외형과 트렌치 덮개를 표현했다.
- 설비와 구조물은 정적 모델이다. 설비 충돌은 단순 상자 위주이며 인입 철구조물은 기둥 두 곳에 충돌 상자를 둔다. 도체는 시각 형상으로 표현한다. 울타리, 방화벽, 방유시설, 제어실, 충전소 등은 SDF 기본 도형으로 구성했다.

## v0.2 시각 및 점검 개선

- 원본 GLB 9종은 모두 공통 재질 하나를 참조하고 부품 색상을 `COLOR_0`에 기록한다. gz-common 5의 GLB 로더는 Assimp 재질의 확산색을 읽지만 정점 색을 메시로 복사하지 않는다. 기존 GUI에서 회백색으로 보이는 현상을 확인했고, 부품 색을 명시적 GLB PBR 재질로 옮긴 `substation_*_finished` 패키지에서 구분되는 것을 확인했다. 메시 위치와 삼각형은 그대로 사용한다. 혼합 색상을 가진 원본 프리미티브는 0개였다. [gz-common 5 Assimp 로더](https://github.com/gazebosim/gz-common/blob/gz-common5/graphics/src/AssimpLoader.cc)
- 주변압기 탱크와 방열기는 회녹색 도장, 애자와 부싱은 갈색 또는 회갈색, 구조물은 아연도금 강재 계열로 표현했다. 단자와 연결부의 금속에는 밝기와 거칠기를 별도로 부여했다. 색조와 거칠기는 카탈로그 외형과 공개 AIS 설비 자료를 참고한 시각화 가정이다. CT·CVT처럼 외형이 단순한 메시에서 부품 구분은 원본 기하 수준에 한정한다. [Hitachi Energy AIS](https://www.hitachienergy.com/us/en/products-and-solutions/high-voltage-switchgear-and-breakers/air-insulated-switchgear), [옥외 CT 절연 재질 예시](https://www.hitachienergy.com/products-and-solutions/instrument-transformers/current-transformers-and-sensors/imb-36-800-kv)
- 자갈, 아스팔트, 콘크리트는 표준 라이브러리로 생성한 128 × 128 반복 PNG 3장이다. 외부 이미지나 자갈 3D 모델은 사용하지 않았다. 자갈 부지와 주·보조 통로, 주변압기 방유 구역 및 받침에 UV를 적용했다. 합계 약 42 KiB다. [텍스처 생성 코드](../scripts/substation_materials.py)
- 154 kV 공통 모선 3상은 기존의 직선 강체 모선이다. 도로를 건너는 TB01·TB02 점퍼에는 북쪽 지지를 추가하고 두 지지점 사이를 6구간으로 나눠 최대 0.32 m의 처짐을 주었다. 보조 도체의 단자 대응, 생성 도체와 구조물 충돌 경계, 서로 다른 상의 생성 도체 접촉 여부를 검사했다. 기존 짧은 점퍼와 분기에는 원통 근사를 사용한다.
- 보조 통로는 LB01·LB02 각 1.9 m, TR01 3.5 m, TR02 2.3 m 폭으로 중앙 순찰로에 연결했다. 각 통로에 점검 위치를 표시했으며, 바닥 충돌은 기존 단일 평면을 공유한다. [통로 좌표](../simulation/config/patrol_routes.yaml)

시각 도체 경계의 순찰로 위 최저 높이는 **8.37 m**이고, 서로 다른 상의 생성 도체 원통 경계 간 최소 거리는 **0.326 m**다. 수치는 월드의 기하 검사 결과다. 지지대와 설비 근사는 충돌 상자, 단자는 원본 부품 경계 상자로 검사했다. 실제 시공 이격, 절연 협조 및 로봇 주행은 검증 범위 밖이다.

## 재생성 및 검증

```bash
python3 scripts/prepare_assets.py
python3 scripts/generate_substation.py
python3 scripts/validate_substation.py
python3 scripts/validate_substation.py --gazebo
```

`--gazebo`는 단일 설비, 기본 변전소, 복구 월드의 SDFormat 구문을 검사한다. `--baseline`은 보존한 이전 배치와 모델 패키지를 연다. 생성 스크립트는 복구 스냅샷이 있는 경우 같은 링크 안에서 시각 형상과 이름이 겹치는 충돌 형상에 `_collision`을 붙인다. 스냅샷을 재현성 검사의 입력으로 사용하며, 교정된 스냅샷을 다시 처리하면 같은 파일이 유지된다.

## 실행 검증과 성능

Gazebo Harmonic 8.16.0, WSL2 Ubuntu 24.04.5, Intel i5-12400, WSL 메모리 7.6 GiB에서 시험했다. GUI는 WSLg X11, Ogre2, Mesa llvmpipe, `LP_NUM_THREADS=4`로 두 월드를 같은 조감도와 기본 그림자 비활성화 상태에서 비교했다. 기본 시각 모델 77개에서 북쪽 지지 애자 6개가 추가되어 83개가 됐다. 설비 기능 단위는 26개이고 원본 카탈로그 메시의 인스턴스 기준 삼각형 수는 137,184개에서 146,496개가 됐다.

개선 월드와 단일 피뢰기 월드는 `gz sdf -k`와 정적 검증을 통과했다. 피뢰기 서버는 1,000회 반복 후 정상 종료했다. 점퍼의 중간 구간을 누락시킨 복제본에서 검증기가 단절을 검출했다. 개선 월드의 GUI를 열고 카메라 이동 서비스로 네 시점을 캡처했다. 별도 GUI 시험에서 `--shadows`로 변전소 구조물의 그림자가 바닥에 표시되는 것을 확인했다.

| 지표 | 개선 전 | 개선 후 |
|---|---:|---:|
| 서버 RTF 중앙값 | 1.00001 | 0.99994 |
| 서버 10,000회 실행 경과 시간 중앙값 | 12.77초 | 12.55초 |
| 서버 최대 RSS의 중앙값 | 755.7 MiB | 793.3 MiB |
| GUI 표시 빈도 | 16.4 fps | 19.3 fps |

서버 RTF는 두 월드 모두 약 1.00이었으며, 개선 월드의 최대 RSS 중앙값은 약 37.5 MiB 늘었다. 9초 창에서 기록한 GUI 표시 빈도는 한 세션의 관측값이다.

서버 비교 시 각 월드를 1 ms 단계로 10,000회씩 3회 실행했다. RTF는 `/world/substation/stats`의 35개 표본 중 초기 20개를 버리고 계산했다. 경과 시간에는 시작과 종료를 포함했고, 최대 RSS는 `/usr/bin/time`으로 측정했다. GUI 표시 빈도는 실제 메인 창의 GLX 버퍼 교환을 계측해 첫 교환 후 5~14초를 사용했다. 프레임 표본은 월드별 1회이며, 카메라 이동이나 그림자 활성화 상태의 프레임률은 미측정이다.

```bash
/usr/bin/time -f 'wall=%e s max_rss=%M KiB' \
  ./scripts/launch_substation.sh --baseline --server --iterations 10000
/usr/bin/time -f 'wall=%e s max_rss=%M KiB' \
  ./scripts/launch_substation.sh --server --iterations 10000
# 각 서버가 실행 중일 때 다른 터미널에서 RTF 표본 기록
gz topic -e -t /world/substation/stats -n 35
```

## 최종 검증

**판정 PASS** · 활성 변전소 월드와 단일 피뢰기 월드가 최종 검증 범위를 충족했다.

**사용자 시각 검수** · 사용자가 조감도, 주변압기, 인입선 베이, 높이 1.5 m 순찰 시점을 직접 확인해 시각 품질을 승인했다. GUI 조작에는 간헐적으로 부드럽지 않은 구간이 있으나 크게 버벅이지 않는다는 관찰이었다. 아래 결과는 별도로 수행한 명령과 계측에 근거한다.

### 자동화 검사 및 실행

| 항목 | 실행 결과 |
|---|---|
| 환경 | Ubuntu 24.04.5 WSL2, Gazebo Sim 8.16.0, `gz-harmonic` 메타패키지 `1.0.0-1~noble` 확인 |
| 정적 검증 및 SDFormat | `python3 scripts/validate_substation.py`, `python3 scripts/validate_substation.py --gazebo`로 검사. 활성 월드와 단일 피뢰기 SDF 모두 `Valid.` |
| 설비 정합성 | TR 2, CB 4, DS 6, CT 4, CVT 2, LA 4, ES 4로 26개 기능 단위. 54개 물리 설비 인스턴스의 ID·포즈 일치. 보조 설비 포함 83개 메시 인스턴스 |
| 도체 | 원본 부품 단자 경계 102개 확인. HV 111개와 LV 6개 도체 경로의 양 끝점·상별 대응 확인. 연속 구간, 상간 접촉, 구조물 경계 관통 검사 통과. 도로 위 최저 8.37 m, 생성 도체의 상간 원통 경계 최소 간격 0.326 m |
| 로컬 자산 | 활성·단일·복구 월드와 모델의 로컬 URI를 해석해 모델 파일과 표면 메시·텍스처를 확인. 원본·개선 GLB 해시, PNG 3장의 128 × 128 크기·CRC·픽셀 압축 해제 확인 |
| 재현성 및 오류 검출 | 원본·설정·스크립트만 있는 임시 디렉터리에서 생성물 37개를 재생성해 저장소 파일과 바이트 단위로 대조. 임시 복제본에서 중복 ID, 원본 GLB 변조, 텍스처 누락, 점퍼 구간 누락을 각각 검출 |
| 오프라인 서버 | 루프백만 활성화한 별도 네트워크 네임스페이스에서 전체 및 단일 월드가 각각 1,000회 반복 후 종료 코드 0. 외부 IP 경로가 없고, 새로 지정한 Fuel 캐시에 실행 후에도 파일 0개 |
| 오프라인 GUI | 각 월드의 실제 장면을 WSLg에서 캡처해 확인. 캡처 PNG 디코딩 성공, Fuel 캐시 파일 0개. 전체 월드는 캡처 후 정상 종료 신호로 정리되는 것도 재확인 |
| 출처·라이선스 | kernelCAD 공식의 원본 모델 9개 페이지에서 각각 CC0 1.0 확인. 텍스처 3장은 프로젝트 스크립트로 생성했고 외부 이미지나 모델 조각을 사용하지 않음. 프로젝트 생성물에는 별도 공개 라이선스 선언을 추가하지 않음 |

오프라인 시험에서 호스트 네트워크는 그대로 사용자가 관리하며, Gazebo 프로세스만 `unshare -Urn`으로 만든 별도 네임스페이스에서 실행했다. `GZ_FUEL_CACHE_PATH`로 시험별 빈 디렉터리를 지정했다. [Gazebo Fuel 캐시 설정](https://github.com/gazebosim/gz-fuel-tools/blob/gz-fuel-tools9/src/ClientConfig.cc) · [kernelCAD 카탈로그](https://kernelcad.com/catalog/grid-substation/) · [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/)

### 최종 성능 실측

Intel i5-12400의 논리 CPU 12개, WSL 메모리 7.6 GiB에서 시험했다. 이전 비교표와 별도로 전체 월드 서버를 1 ms 단계, 10,000회 반복으로 재실행했다. RTF는 각 실행에서 초기 20개를 제외한 Gazebo 통계 15개의 중앙값이다. CPU와 최대 RSS는 GNU `time`의 프로세스 계측값이며, CPU 100%는 논리 CPU 한 개를 계속 사용한 것과 같다.

| 전체 월드 서버 | 실제 경과 | RTF | 평균 CPU | 최대 RSS |
|---|---:|---:|---:|---:|
| 1회 | 10.19초 | 0.999936 | 62% | 811,964 KiB |
| 2회 | 12.51초 | 0.999620 | 48% | 812,276 KiB |
| 3회 | 12.53초 | 1.000021 | 47% | 812,280 KiB |
| 중앙값 | 12.51초 | 0.999936 | 48% | 812,276 KiB |

전체 월드 GUI는 1199 × 952, WSLg X11·Ogre2·Mesa llvmpipe, 그림자 끔, 조감도 고정에서 **19.4 fps**였다. 첫 GLX 버퍼 교환 후 6~15초 구간의 175회 교환을 9초로 나눴다. 조작 중 FPS, 그림자 모드 FPS와 GUI 자체의 최대 RSS는 미측정이다. WSLg가 8× FSAA를 지원하지 않아 렌더러가 1로 낮췄다. OBJ에는 내장 재질이 없어 경고가 표시되며, SDF에 지정한 표면 재질은 실제 렌더링에서 확인했다.

기하 검사는 충돌 상자, 원통, 단자 부품의 경계에 근거한다. 실제 변전소 설계 기준, 전기적 안전성, 자율주행 및 AI 성능은 이번 검증 범위 밖이다.

### 복구 월드 SDFormat 정정

- 이전 생성기가 같은 링크의 시각 형상과 충돌 형상에 같은 이름을 부여했다. 정정 전 `gz sdf -k`는 `Non-unique names`와 함께 종료 코드 255를 반환했다.
- 충돌 이름 163개에만 `_collision`을 붙였다. XML 구조를 대조해 이름 외 차이가 없음을 확인했고, 기본 월드와 모델·텍스처 등 나머지 시뮬레이션 파일은 모두 기존 SHA-256과 일치했다.
- Harmonic 8.16.0에서 기본 월드, 복구 월드, 단일 피뢰기 월드 모두 `gz sdf -k`를 통과했다. 기본·복구 월드는 각각 외부 연결이 없는 루프백 환경에서 서버 1,000회 반복 후 종료 코드 0을 반환했다. 로그에 오류가 없었고 Fuel 캐시는 비어 있었다.
- 기존 정적 검증을 다시 통과했다. 정정 전 복구 스냅샷, 원본 GLB, 설정 및 스크립트를 분리한 디렉터리에서 월드·자산 생성물 38개를 재생성해 저장소와 바이트 단위로 비교했고, 두 번째 실행에서도 해시가 같았다.

### Git 등록 대상

등록 후보는 **92개, 총 13885632 바이트(약 13.24 MiB)**다. 문서·목록 4개, 캡처 4개, 스크립트 7개, 원본 자산·매니페스트 10개, 설정 3개, 모델·텍스처 61개, 월드 3개를 포함한다. 가장 큰 파일의 크기는 1,244,072 바이트이며, 원본과 복구 모델에 동일 크기의 주변압기 GLB가 있다.

등록 대상의 전체 경로는 [Git 파일 목록](substation_git_files.txt)에 있다. 목록을 다시 생성해 작업 트리와 비교했다. 등록 후보에서 캐시·임시 파일과 일반적인 인증 파일명·인증 정보 패턴은 발견되지 않았다. 기술적으로 일반 Git 및 GitHub 등록이 가능한 크기이며 Git LFS가 필요한 파일이 없다. [GitHub 파일 크기 제한](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)

권장 커밋 메시지 `feat(simulation): add and validate Gazebo substation environment`.
