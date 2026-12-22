# MuJoCo 변전소 환경

Gazebo `v0.1.0` (`7b86915431f7af36ddba6869309dbfc2fc96de1c`)의 154/22.9 kV 정적 변전소를 이식했다. 100 × 80 m 부지, 기능 단위 26개와 등록 물리 인스턴스 54개, 3상 모선과 연결 도체, 건물·울타리·방화벽·방유시설·충전소, 중앙 순찰로와 보조 통로 4개를 포함한다. 설비 ID와 계통 연결은 기존 설비 레지스트리를 사용하고 점검 위치와 시점은 기존 설정을 참조한다. MuJoCo 모델의 범위는 고정된 부지와 설비다. [기준 환경](substation_environment.md) · [설비 레지스트리](../simulation/config/equipment_registry.yaml) · [순찰 설정](../simulation/config/patrol_routes.yaml)

## 실행

WSL2 Ubuntu 24.04.5 및 Python 3.12.3에서 검증했다. MuJoCo 3.3.7은 CPython 3.12용 Linux x86-64 및 Windows x86-64 휠이 있고 MJCF와 클래식 OpenGL 뷰어를 제공한다. PyPI 휠을 별도 가상환경에 설치했다. WSLg와 Mesa의 기존 라이브러리를 이용했으며, 시스템 패키지는 추가하지 않았다. [MuJoCo 3.3.7 휠](https://pypi.org/project/mujoco/3.3.7/) · [Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html)

저장소 루트에서 실행한다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r simulation/mujoco/requirements.txt
.venv/bin/python scripts/convert_substation_to_mujoco.py --scene all

MUJOCO_GL=glfw LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 \
  .venv/bin/python scripts/launch_mujoco_substation.py --camera overview

MUJOCO_GL=egl EGL_PLATFORM=surfaceless LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 \
  .venv/bin/python scripts/launch_mujoco_substation.py --capture /tmp/substation-mujoco-views
```

`--scene all`은 피뢰기 시험 월드, 주변압기 시험 월드, 전체 월드 순으로 생성한다. 전체 월드만 필요하면 `--scene`을 생략한다. `--output`으로 다른 경로에 생성했다면 실행·검증에 같은 경로를 `--bundle`로 전달한다. 기본 생성 경로는 `simulation/mujoco/worlds/`와 `simulation/mujoco/assets/`다. 생성물은 Git에서 제외하고 전체 번들은 두 디렉터리의 상대 위치를 유지해 이동할 수 있다. 공통 설정을 직접 참조하므로 MuJoCo 전용 설정 복사본은 두지 않았다.

Windows 네이티브에서는 `py -3.12 -m venv .venv`로 생성하고 `.venv\Scripts\python.exe`를 사용한다. GUI와 캡처에는 기본 GLFW와 호환되는 OpenGL 환경이 필요하다. 위 EGL 명령의 시험 범위는 WSL2/Linux이며 Windows 네이티브 GUI·캡처는 미검증이다.

## 변환과 렌더링

- 최종 SDF의 로컬 `model://` 경로를 해석하고 `*_finished` GLB를 읽는다. GLB의 계층 행렬을 열 우선으로 읽고 루트의 mm→m 및 CAD Z-up→glTF Y-up 변환, 접지개폐기 날의 피벗 변환을 적용한다. 이어서 GLB 좌표의 SDF 메시 스케일과 시각 포즈의 Y-up→Z-up 회전을 적용한다. 인입 철구조물의 남북 길이 32% 조정도 이 순서를 따른다. SDF의 모델·링크·형상 포즈를 각각 적용하며, 기본 도형의 전체 폭과 원통 길이는 MJCF의 반폭·반길이로 바꾼다. [glTF 2.0 규격](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html) · [MJCF XML 명세](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html)
- 시각 GLB 9종에 내장 텍스처는 없으며 부품 색은 PBR 재질로 이미 기록돼 있다. 동일 재질의 삼각형을 MSH로 묶고 부품별 기본 RGBA를 연결한다. 금속도와 거칠기는 클래식 렌더러의 반사 강도와 광택에 근사한다. 지면은 기존 UV가 있는 OBJ 4개와 아스팔트·자갈·콘크리트 PNG 3개를 번들에 그대로 복사한다. 울타리에는 SDF의 투명도를 반영한다. 조명 모델과 투명층 합성 방식 차이로 색 밝기, 반사 및 울타리 배경 합성에 차이가 보인다. [자산 매니페스트 및 CC0 출처](../simulation/assets/asset_manifest.yaml) · [MJCF 재질 명세](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#asset-material)
- 고정 body에 시각 형상과 충돌 형상을 별도로 배치했다. 시각 메시와 도체에는 접촉 마스크를 끄고, Gazebo에서 사용하던 충돌 형상 263개는 접촉 가능한 그룹 3에 둔다. 충돌 그룹은 기본 뷰에서 숨긴다. 1 ms 물리 스텝을 유지한다. 동적 물체의 마찰·접촉력과 주행 성능은 별도 검증이 필요하다.

## 비교 캡처

기존 시점 설정의 카메라 위치와 주시점을 재사용했다. Gazebo의 기본 수평 시야각 90°를 1199 × 952 화면의 MuJoCo 수직 시야각으로 변환했다. 네 시점 모두 그림자를 끄고 촬영했다. [공통 시점 좌표](../simulation/config/camera_views.yaml) · [Gazebo Harmonic 카메라 설정](https://gazebosim.org/api/gui/8/classplugins_1_1MinimalScene.html)

| 시점 | Gazebo v0.1.0 | MuJoCo |
|---|---|---|
| 전체 조감도 | [JPG](substation_screenshots/overview.jpg) | [PNG](mujoco_screenshots/overview.png) |
| 주변압기 | [JPG](substation_screenshots/transformer.jpg) | [PNG](mujoco_screenshots/transformer.png) |
| 인입선 베이 | [JPG](substation_screenshots/line-bay.jpg) | [PNG](mujoco_screenshots/line-bay.png) |
| 순찰로 1.5 m | [JPG](substation_screenshots/patrol.jpg) | [PNG](mujoco_screenshots/patrol.png) |

## 검증

```bash
.venv/bin/python scripts/validate_mujoco_substation.py --scene asset_test --regenerate
.venv/bin/python scripts/validate_mujoco_substation.py --scene transformer_test --regenerate
.venv/bin/python scripts/validate_mujoco_substation.py --contacts --steps 100000 --regenerate
python3 scripts/validate_substation.py --gazebo
```

- 피뢰기와 주변압기 시험 월드를 각각 컴파일하고 1,000 스텝 실행했다. 주변압기 재질 13개와 별도 렌더 캡처를 확인했다.
- 전체 월드에서 고정 모델 133개의 포즈, 54개 등록 물리 인스턴스의 ID·위치·방향, 시각 형상 1,399개와 충돌 형상 263개의 기하 및 접촉 마스크를 대조했다. 컴파일 후 메시 월드 좌표에는 20 μm 수치 허용 오차를 적용했다. 자산 매니페스트의 크기와 독립 대조를 수행했고, 접지개폐기 높이에는 기존 보수적 외곽에 대한 10 mm 허용 구간을 적용했다.
- 중앙 순찰로 및 네 보조 통로의 지정 구간과 점검 좌표가 기존 충돌 형상에 의해 막히지 않음을 확인했다. 임시 월드에서 구체를 떨어뜨려 순찰로 바닥과 주변압기 충돌 상자에 접촉·정지하는 것을 확인했다. 전체 정적 월드는 100,000 스텝 동안 형상의 위치·자세 변화, 접촉 및 엔진 경고가 없었다.
- WSLg GLFW 뷰어에서 전체 월드를 8초간 열었다. EGL/Mesa llvmpipe에서 네 시점의 1199 × 952 PNG를 생성했다.
- 두 개의 빈 디렉터리에서 다시 생성해 피뢰기 5개, 주변압기 14개, 전체 월드 66개 파일을 기존 생성물과 바이트 단위로 대조했다.
- Gazebo Harmonic 8.16.0의 기존 정적 검사와 SDFormat 검사 3건을 통과했다. 기본·피뢰기·복구 월드는 루프백 전용 네임스페이스에서 각각 1,000회 실행 후 종료 코드 0을 반환했고 Fuel 캐시에는 파일이 생기지 않았다. 일반 샌드박스에서 먼저 시도했을 때는 Gazebo Transport 소켓 생성이 차단됐다. 기존 Gazebo 월드·모델·설정·자산·스크립트와 캡처는 Git 태그의 파일과 일치했다.

## 성능 실측

Intel Core i5-12400, 논리 CPU 12개, WSL 메모리 약 7.6 GiB에서 측정했다. 렌더링은 EGL/Mesa llvmpipe(LLVM 20.1.2), `LP_NUM_THREADS=4`, 그림자 끔, 조감도 1199 × 952로 고정했다. 렌더 5회 워밍업 후 120프레임의 장면 갱신·렌더·픽셀 읽기 시간을 측정했으며 PNG 저장은 계측 구간 밖이다. 물리 측정은 GUI·렌더 없이 고정 월드의 100,000스텝을 연속 수행했다. 각 항목은 세 프로세스의 중앙값이다. CPU 100%는 논리 CPU 한 개 상당, 최대 RSS는 프로세스 시작 이후부터 해당 계측 출력 시점까지의 피크다.

| 계측 | 평균 CPU | 최대 RSS 중앙값 | 시간·프레임 |
|---|---:|---:|---:|
| MuJoCo 물리 스텝 | 100.0% | 205.52 MiB | 33.07 μs/스텝, 3.307초/100,000스텝 |
| MuJoCo 오프스크린 조감도 | 339.6% | 460.83 MiB | 13.36 FPS (13.02–13.46 FPS) |

물리 계측의 RSS에는 모델 컴파일과 정적 비교 검사의 메모리가 포함된다. 시험 구체의 접촉 계산은 계측 뒤에 실행했다. 기존 Gazebo 기록의 GUI 19.4 FPS는 WSLg 화면 버퍼 교환 빈도이며, 서버 RTF는 실시간 실행 조건에서 계측했다. MuJoCo의 오프스크린 픽셀 읽기와 비실시간 물리 루프에는 다른 작업이 포함되므로 성능 우열을 판정하지 않았다. MuJoCo GUI 자체의 FPS는 계측하지 않았다. [Gazebo 계측 조건](substation_environment.md#최종-성능-실측)

```bash
.venv/bin/python scripts/validate_mujoco_substation.py --contacts --steps 100000
MUJOCO_GL=egl EGL_PLATFORM=surfaceless LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 \
  .venv/bin/python scripts/launch_mujoco_substation.py --camera overview --frames 120
```

**최종 판정 · PASS.** WSL2에서 승인된 정적 변전소의 이식과 재현 검증을 완료했다.
