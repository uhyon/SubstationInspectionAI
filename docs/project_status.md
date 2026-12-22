# SubstationInspectionAI 프로젝트 인수인계

- 작성일 · 2026-12-22 (저장소 작업 환경, KST)
- 마지막 갱신일 · 2026-12-22 (KST)
- Gazebo 기준 · Git 태그 `v0.1.0` (`7b86915431f7af36ddba6869309dbfc2fc96de1c`), 변전소 기준 설계 STEP 6.2 v0.2
- MuJoCo 이식 · 구현과 검증 완료, `v0.2.0` 릴리스 등록 준비 중

**현재 개발 상태** · Gazebo Harmonic과 MuJoCo 3.3.7에서 동일한 정적 변전소 구성을 실행하고 검증했다. MuJoCo는 Gazebo의 최종 SDF와 로컬 자산을 읽어 MJCF를 재생성한다. 로봇, 센서, 자율주행, 데이터셋, 이상 탐지, 능동적 재점검, 정전 영향 계산 및 통합 UI는 저장소에서 미착수 상태다.

## 1. 프로젝트 개요와 문서 기준

가상의 변전소에서 자율 순찰로 설비를 관측하고, RGB·열화상으로 이상을 판별하며, 의심 또는 관측 불충분 시 재점검하는 것이 목표다. 장기적으로 가상 전력계통의 정전 영향을 계산해 관측 근거와 함께 보고한다. 적용 범위는 연구·교육·기술 검증용 시뮬레이션 프로토타입이다. 실제 변전소 운전과 개폐 조작, 현장 적용 및 안전 인증은 범위 밖이다.

공학적·물리적 정확성, 안전성과 데이터 무결성, 재현성을 우선한다. 좌표계·단위·설비 ID를 일관되게 유지하고, 시각 형상·충돌 형상·전기적 토폴로지의 의미를 구분한다. 구현 여부, 실행 결과, 공학적 타당성에는 각각 근거가 필요하다. [개발 지침](../AGENTS.md)

| 문서 | 기준 버전에서의 역할 |
|---|---|
| [AGENTS.md](../AGENTS.md) | 개발·검증·권한 규칙 |
| `docs/project_spec.md` | `0.1-draft`는 로봇 설계 및 구현 승인 대기 중이며 릴리스 범위에서 제외 |
| [PLANS.md](../PLANS.md) | 승인된 환경 구축 범위와 검증 상태 |
| [README.md](../README.md) · [Gazebo 환경](substation_environment.md) · [MuJoCo 환경](mujoco_environment.md) | 실행 방법, 모델 출처, 검증 및 성능 기록 |
| [원본 HTML 계획서](변전소_순찰로봇_계획서.html) | 초기 기획과 후보 설계. 설비 수량은 승인된 STEP 6.2 v0.2와 차이가 있다 |

이 인수인계는 진행 상태를 기록한다. 구현 범위는 승인된 요구사항과 `AGENTS.md`를 따른다. 전체 명세서 승인 전에는 승인 범위에서 조사·환경 점검·초안 작성만 진행하고, 신규 기능 구현은 해당 범위의 명시적 승인을 받은 뒤 시작한다.

## 2. 개발 환경

| 구분 | 확인 내용 |
|---|---|
| 운영 환경 | Windows 호스트의 WSL2, Ubuntu 24.04.5 LTS, 커널 `6.18.58.1-microsoft-standard-WSL2`, WSLg 1.0.79. Windows 자체 버전은 미확인 |
| 하드웨어 | Intel Core i5-12400, 6코어·12스레드, WSL이 인식한 총 메모리 7.6 GiB. 원본 기획서에 호스트 RAM 16 GB 및 Intel UHD 730이 기재돼 있다 |
| 그래픽 | GUI 시험은 WSLg X11·Ogre2·Mesa llvmpipe 소프트웨어 렌더링으로 수행했다. 이 WSL 세션에서 `/dev/dxg`와 `/dev/dri`는 확인되지 않았다. 전용 GPU나 CUDA에 의존하는 구성은 검증되지 않았다 |
| 설치 확인 | Gazebo Harmonic의 Gazebo Sim 8.16.0, `gz-harmonic` 패키지 `1.0.0-1~noble`, Python 3.12.3, Git 2.43.0, Mesa DRI `25.2.8-0ubuntu0.24.04.4`. Codex CLI 경로 확인 |
| MuJoCo | Python 3.12.3 별도 가상환경에 MuJoCo 3.3.7, NumPy 2.3.5, Pillow 12.0.0 설치. WSLg GLFW GUI와 EGL/Mesa llvmpipe 렌더링 검증 |
| 도입 예정 | ROS 2 Jazzy, Nav2, OpenCV, PyTorch, NetworkX, Streamlit. 현재 셸에서 `ros2`와 `/opt/ros` 설치 경로를 찾지 못했고, 기본 Python에서 나머지 모듈의 설치를 확인하지 못했다. Blender도 현재 셸에서 찾지 못했다 |

Gazebo 정적 월드는 Python 표준 라이브러리와 Gazebo로 생성·검사할 수 있다. MuJoCo 의존성은 별도 가상환경에 설치한다. 그림자 없이 GUI를 시작하고, 처리량 비교에는 서버 모드를 사용해 렌더링 비용을 분리한다. 로봇·센서를 붙인 뒤 RTF·CPU·RAM을 다시 측정해 센서 해상도와 주기, 지도 및 위치 추정 방식에 대한 결정을 검토한다. 현재 성능 수치는 아래 6절의 정적 환경 기준이다.

## 3. 확정 설계·가정·후속 결정

- **승인된 변전소 구성** · 가상의 154/22.9 kV 옥외 AIS. 100 × 80 m 부지, 폭 8 m의 중앙 순찰로, 보조 통로 4개를 사용한다. 부지 중심이 `world` 원점이며 동쪽 +X, 북쪽 +Y, 위쪽 +Z다. 서쪽부터 `LB01`, `TB01`, `TB02`, `LB02` 순이고 중심 X는 각각 −36, −12, +12, +36 m다.
- **승인된 가상 계통** · 인입 2회선과 154 kV 단일 3상 공통 모선 `BUS154`, 45 MVA 주변압기 2대로 구성한다. `TR01`은 `BUS22_A`와 `F01`·`F02`, `TR02`는 `BUS22_B`와 `F03`·`F04`에 대응한다. 모선연락 `BT22`는 평상시 열림이다. CB·DS는 평상시 닫힘, ES는 평상시 열림이다. 22.9 kV 측은 건물 외형과 트렌치로 표현하며, 실내 계통 구성은 레지스트리에 기록한다. 정격과 상태 표기는 가상 설계 데이터다.
- **설비 ID 계약** · TR 2, CB 4, DS 6, CT 4, CVT 2, LA 4, ES 4로 총 26개 기능 단위다. TR·CB·DS의 월드 이름은 ID와 같고, CT·CVT·LA·ES는 `_A`, `_B`, `_C`를 붙여 총 54개 물리 설비 인스턴스로 표현한다. 베이·순서·연결·배치의 기준은 [설비 레지스트리](../simulation/config/equipment_registry.yaml)다. [순찰 좌표](../simulation/config/patrol_routes.yaml)의 `inspection_xy_m`는 지점 입력 후보이며, [GUI 시점](../simulation/config/camera_views.yaml)은 사람이 보는 화면용이다.
- **식별·검사 설계 원칙** · 고정 설비는 지도와 레지스트리, 로봇 위치·자세를 이용해 우선 식별하고 영상은 이상 탐지와 식별 불일치 확인에 활용한다. 도착과 관측 성공을 구분해 시야각·거리·방향·가려짐을 확인한다. RGB는 애자 손상·누유 등 외관 이상, 열화상은 국부 과열·열 분포를 검토하는 방향이다. 열화상 색상과 방사측정 온도 데이터를 구분하고, 융합 시 보정·정합·해상도 차이를 검토한다. 해석에는 부하, 방사율, 반사와 주변 조건의 영향을 기록한다. 설비 종류 분류 AI의 채택 여부는 별도 결정 항목이다. [개발 지침 7–10절](../AGENTS.md)
- **시뮬레이션 가정** · 설비 경계, 이격, 충돌 상자, 점퍼 처짐, 보조 통로 폭과 재질 색은 가상 구현을 위한 값이다. 일반적인 외형과 시각화가 목적이며, 도체에는 전기적 동작을 모델링하지 않았다. 사용자는 개선된 배치와 화면을 검수·승인했고 추가 모델링 및 그래픽 개선 중단을 요청했다. [환경 설계와 검증 기록](substation_environment.md)
- **잠정 제안과 미결정 사항** · 원본의 TurtleBot3, 지도·위치 추정 조합, Nav2 loopback 대비책, 공개 열화상 후보, 3상 비교·재촬영 규칙과 정전 시나리오는 검토 자료다. 로봇·센서 사양, 프레임·데이터 계약, 데이터셋 사용 조건과 라벨, 검사 항목·임계값, 피더 부하·공급 여유·복구 규칙과 최종 평가 기준은 승인된 명세가 필요하다. 원본의 예시 온도·부하와 판정값은 현장 기준이나 검증 성과로 사용하지 않는다. [원본 설계·시나리오](변전소_순찰로봇_계획서.html#s4)

## 4. 구현 상태와 주요 파일

배치·지면·건물·지지대·도체와 충돌 형상을 갖춘 정적 월드, 로컬 자산 생성, 수량·위치·해시·경계 검증, 사람이 선택하는 네 가지 GUI 시점과 복구 월드가 완료됐다. MuJoCo 이식은 기존 54개 등록 인스턴스와 충돌 형상 263개, 3상 모선·도체 및 순찰로를 재현한다. 충전소 외형과 점검 위치가 포함되어 있으며, 로봇 제어 또는 주행 관측 결과는 포함되어 있지 않다.

| 경로 | 역할 |
|---|---|
| [simulation/worlds/](../simulation/worlds/) | `substation.sdf` 기본 월드, `substation_baseline.sdf` 개선 전 복구 스냅샷, `asset_test.sdf` 단일 피뢰기 시험 |
| [simulation/config/](../simulation/config/) | 설비 ID 및 가상 토폴로지, 통로·점검 좌표, GUI 카메라 시점. 설정은 JSON 호환 YAML |
| [simulation/assets/](../simulation/assets/) · [simulation/models/](../simulation/models/) | kernelCAD CC0 1.0 원본 GLB 9종과 해시·출처 매니페스트. 초기 패키지, PBR 재질을 적용한 `substation_*_finished` 패키지, 프로젝트 생성 128 × 128 PNG 텍스처 3종 및 표면 메시 |
| [prepare_assets.py](../scripts/prepare_assets.py) · [substation_materials.py](../scripts/substation_materials.py) | 원본 해시 검증, 재질 적용과 단일 시험 월드·텍스처 생성. 원본 GLB 보존 |
| [generate_substation.py](../scripts/generate_substation.py) · [substation_sdf.py](../scripts/substation_sdf.py) | 레지스트리와 구성에서 SDF 1.10 월드를 생성하는 코드와 공용 SDF 구성 도구. 복구 스냅샷이 있으면 형상 이름을 정규화 |
| [validate_substation.py](../scripts/validate_substation.py) · [launch_substation.sh](../scripts/launch_substation.sh) · [substation_view.py](../scripts/substation_view.py) | 정적·SDFormat 검사, 로컬 자산으로 GUI·서버 시작, 카메라 시점과 그림자 모드 |
| [MuJoCo 변환·실행·검증](mujoco_environment.md#검증) | 피뢰기·주변압기·전체 월드 생성, 시각·충돌 형상 대조, GUI·캡처 |
| [MuJoCo 의존성](../simulation/mujoco/requirements.txt) · [MuJoCo 캡처](mujoco_environment.md#비교-캡처) | 가상환경 설치 목록과 네 시점의 Gazebo 비교 |
| [docs/substation_screenshots/](substation_screenshots/) · [Git 파일 목록](substation_git_files.txt) | Gazebo 렌더 검수 이미지와 `v0.1.0` 커밋에 등록된 파일 기록 |

실행 자산의 수정 사항과 SHA-256은 [자산 매니페스트](../simulation/assets/asset_manifest.yaml)에 있다. CC0 1.0은 해당 kernelCAD 자산의 조건이고 프로젝트 생성물 전체에 대한 별도 공개 라이선스 선언은 없다. [출처와 재질 구성](substation_environment.md#v02-시각-및-점검-개선)

## 5. 실행 및 재현

Gazebo Harmonic이 설치된 WSL Ubuntu에서 실행한다. GUI는 WSLg 디스플레이가 필요하다. 아래 명령은 저장소 루트 기준이며, 자산은 로컬 `model://` 경로를 사용한다. 환경 설치가 필요하면 개발 지침의 권한 규칙을 따른다. [자세한 실행 안내](substation_environment.md#실행)

```bash
git clone https://github.com/uhyon/SubstationInspectionAI.git
cd SubstationInspectionAI
# 안정 버전으로 재현할 경우
git switch --detach v0.1.0

./scripts/launch_substation.sh
./scripts/launch_substation.sh --baseline
# 기본 GUI 실행 후 다른 터미널에서 시점 전환
python3 scripts/substation_view.py transformer
```

```bash
python3 scripts/prepare_assets.py
python3 scripts/generate_substation.py
python3 scripts/validate_substation.py
python3 scripts/validate_substation.py --gazebo

./scripts/launch_substation.sh --server --iterations 1000
./scripts/launch_substation.sh --baseline --server --iterations 1000
./scripts/launch_substation.sh --asset-test --server --iterations 1000
```

복구 월드는 태그에 저장된 스냅샷과 기존 모델 패키지를 입력으로 보존한다. 생성기는 기본 월드를 구성에서 재생성하고, 복구 스냅샷의 충돌 이름 중복만 정규화한다. `--gazebo`는 나열한 세 월드에 `gz sdf -k`를 실행한다. [복구 정정과 재현성 기록](substation_environment.md#복구-월드-sdformat-정정)

### MuJoCo 실행

저장소 루트에서 실행한다. 변환 스크립트는 기존 Gazebo 자산으로 피뢰기, 주변압기 및 전체 월드 번들을 생성한다. [가상환경 설치와 렌더링 명령](mujoco_environment.md#실행)

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r simulation/mujoco/requirements.txt
.venv/bin/python scripts/convert_substation_to_mujoco.py --scene all
.venv/bin/python scripts/validate_mujoco_substation.py --contacts --steps 100000 --regenerate
.venv/bin/python scripts/launch_mujoco_substation.py
```

## 6. 검증 결과와 한계

**Gazebo 검증** · `python3 -B scripts/validate_substation.py --gazebo`와 `bash -n scripts/launch_substation.sh`를 통과했다. SDFormat 결과는 기본·복구·단일 설비 월드 모두 `Valid.`다. 서버·GUI·성능 수치는 기준 릴리스의 검증 기록을 인용했다.

| 구분 | 기준 버전에서 확인된 결과 |
|---|---|
| 서버 및 오프라인 실행 | 기본·복구·단일 설비 서버 각각 1,000회 반복 후 종료 코드 0. 루프백 전용 네임스페이스에서 빈 Fuel 캐시로 실행. 기본·단일 설비 GUI도 오프라인 렌더 캡처 확인 |
| 설비 및 도체 | 26개 기능 단위, 54개 물리 설비 인스턴스 ID·위치 일치. 단자 경계 102개, HV 111개와 LV 6개 경로의 기하와 상별 연결 검증. 순찰로 위 도체 최저 8.37 m, 상간 최소 도체 경계 간격 0.326 m |
| 재현성 및 오류 검출 | 복구 정정 포함 38개 생성물 바이트 일치·재실행 동일. 별도 임시 복제본에서 중복 ID, 원본 GLB 변경, 텍스처 누락, 점퍼 구간 누락 검출 |
| 자동 계측 | 기본 월드 서버 10,000회씩 3회 실행 중앙값은 RTF 0.999936, CPU 48% (논리 CPU 한 개 기준), 최대 RSS 812,276 KiB, 경과 시간 12.51초. GUI는 고정 조감도·1199 × 952·그림자 끔에서 19.4 FPS |
| 사용자 시각 검수 | 조감도·주변압기·인입선 베이·높이 1.5 m 순찰 시점을 사용자가 승인했다. GUI 조작이 완전히 부드럽지는 않으나 크게 버벅이지 않는 수준이라는 관찰이다. [검수 이미지](substation_screenshots/) |

도체와 지지대 검사는 기하 근사에 근거한다. 실제 전기적 안전거리·절연 협조·전력 보호, 로봇 주행 및 관측 품질, 열화상·AI 성능은 미검증이다. GUI 조작 중 FPS, 그림자 모드 FPS, GUI 자체의 최대 RSS도 미측정이다. WSLg 시험에서는 8× FSAA 미지원 및 OBJ 내장 재질 경고가 있었고 SDF 재질 렌더를 확인했다. [검증 근거와 계측 조건](substation_environment.md#최종-검증)

**MuJoCo 검증 · PASS.** 단일 피뢰기·주변압기와 전체 월드를 컴파일했다. 26개 기능 단위와 54개 등록 인스턴스의 위치·방향·크기, 충돌 형상 263개 및 순찰 구간을 대조했다. 정적 월드에서 100,000 물리 스텝을 실행하고 임시 구체의 바닥·주변압기 접촉을 시험했다. WSLg GUI 및 EGL 캡처 네 시점을 확인했고 두 번의 독립 생성 결과가 바이트 단위로 일치했다. Gazebo 기본·피뢰기·복구 월드의 SDFormat 및 서버 1,000회 반복 회귀 검사도 통과했다. [검증 기록](mujoco_environment.md#검증) · [비교 캡처](mujoco_environment.md#비교-캡처)

세 번 계측한 중앙값은 정적 물리 33.07 μs/스텝, 오프스크린 조감도 13.36 FPS다. 렌더러에 따른 밝기와 반사 차이가 있으며 Windows 네이티브 실행과 로봇 주행은 미검증이다. [계측 조건과 결과](mujoco_environment.md#성능-실측)

## 7. Git 체크포인트

| 항목 | 확인값 |
|---|---|
| 저장소 | [uhyon/SubstationInspectionAI.git](https://github.com/uhyon/SubstationInspectionAI.git) |
| 릴리스 준비 기준 | 로컬 `main`과 로컬 원격 추적 참조 `origin/main`의 인수인계 커밋 `c3edfca` |
| 안정 태그 | annotated `v0.1.0`, 태그 객체 `7d4b7a0cb4beaca6364980d630b30569bc654bc5`. Gazebo 기준 커밋 `7b86915431f7af36ddba6869309dbfc2fc96de1c`를 가리킴 |
| 태그 설명 | `Validated Gazebo substation simulation environment` |
| 예정 MuJoCo 태그 | annotated `v0.2.0`, 설명 `Validated MuJoCo substation simulation environment`. 등록 전 검토 단계 |

문제가 발생하면 먼저 `v0.1.0`의 기본 월드에서 재현하고 필요 시 `--baseline`으로 개선 전 환경과 대조한다. 두 실행 대상의 차이는 4절과 환경 문서를 참고한다.

## 8. 향후 로드맵

아래 선행 조건과 완료 기준은 다음 명세서에서 검토할 제안이다. 신규 구현은 사용자가 승인한 범위와 기준을 적용한다.

| 작업 영역 | 상태 | 선행 조건 | 주요 산출물과 완료 기준 |
|---|---|---|---|
| 1. 변전소 시뮬레이션 | Gazebo 및 MuJoCo 구현·검증 완료 | `v0.1.0`과 현재 자산 보존 | MuJoCo 릴리스 등록 검토. 자산·생성기를 바꿀 경우 해당 엔진의 재생성 및 회귀를 재실행 |
| 2. 순찰로봇 및 센서 | 미착수 | 로봇·센서 후보, 프레임·단위, CPU 예산 승인 | 로봇·센서 모델과 설명 문서. Gazebo에서 생성·이동이 가능하고 센서 위치·방향 및 출력이 정의와 일치 |
| 3. ROS 2 자율주행 | 미착수 | ROS 2 Jazzy·Gazebo 연동 환경, 지도·위치 추정 선택, 로봇·TF·센서 확인 | Nav2 구성, 순찰 지점과 실패 기록. 승인한 시나리오에서 지점 이동·정지·장애물 대응·실패 처리와 자원 사용량 재현 |
| 4. 데이터셋·라벨링 | 미착수 | 자료 출처·라이선스, RGB·열화상·온도 데이터 가용성, 결함 라벨 확인과 다운로드 승인 | 매니페스트, 라벨 지침, 분할·품질 보고. 같은 설비·장면·촬영 묶음의 누수 방지 및 데이터 출처 추적 |
| 5. RGB·열화상 이상 탐지 | 미착수 | 관측 대상·데이터 유형·라벨 및 평가 방법 승인 | 재현 가능한 규칙 또는 경량 모델, 판정 근거와 평가 기록. 실제·합성 평가와 방사측정 온도 유무를 구분 |
| 6. 능동적 재점검 | 미착수 | 탐지 결과·관측 신뢰도 계약, 장면 가시성, 주행 인터페이스 | 재관측 대상과 트리거, 대체 시점, 결정 로그. 반복 관측의 신뢰도 개선과 실패 시 행동을 승인 사례에서 비교 |
| 7. 전력계통·정전 영향 분석 | 토폴로지 기초만 구축, 계산 미착수 | 설비·계통 노드 대응, 피더 부하·용량·스위치 상태 및 정전 시나리오 승인 | 가상 그래프와 예상 결과 표. 전원·부하 연결, 공급 중단과 대체 경로·용량을 독립 예제로 검산. AC 조류·단락·보호 검증은 별도 범위 |
| 8. 통합·최종 평가 | 미착수 | 모듈별 인터페이스, 기준 데이터, 시나리오와 자원 목표 승인 | 시나리오별 순찰·관측·재점검·영향 보고, 실행 로그와 리포트. 승인 지표로 성공과 실패 사례를 재현 |

## 9. 다음 세션의 시작 지점

1. [AGENTS.md](../AGENTS.md), [PLANS.md](../PLANS.md), [환경 문서](substation_environment.md), [설비 레지스트리](../simulation/config/equipment_registry.yaml)와 [순찰 좌표](../simulation/config/patrol_routes.yaml)를 읽는다. `git status --short --branch`로 체크포인트와 사용자 변경을 확인한다.
2. MuJoCo 작업을 이어갈 때는 [이식 문서](mujoco_environment.md)의 실행 및 재현 검사를 따른다. 로봇·센서 후속 작업에는 현재 승인 대기 중인 명세를 검토한다.
3. 사용자에게 후속 단계의 범위, 로봇 플랫폼, 첫 센서 종류와 입력 출처, 고정 지도 또는 지도 생성, 처음 검증할 순찰 구간과 통과 기준을 확인한다. 패키지·관리자 권한·대용량 다운로드가 필요하면 개발 지침에 따라 사전 승인을 받는다.
4. 초기 시험에는 기준 월드와 설치가 확인된 도구를 활용한다. `world` 좌표계·단위와 기존 설비 ID, 원본 GLB·복구 스냅샷·원본 HTML을 보존한다. 새 센서 프레임과 메시지 계약은 기존 ID에 명시적으로 매핑하고 5절의 검사로 기존 환경의 회귀 여부를 확인한다.
