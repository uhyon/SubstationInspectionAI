# 가상 변전소 순찰 로봇

SubstationInspectionAI는 열화상 AI로 변전 설비를 찾고, 과열이 의심되면 자리를 옮겨 한 번 더 확인하는 순찰 로봇을 가상 변전소에서 만드는 프로젝트입니다.

![Gazebo로 만든 가상 변전소의 주변압기 구역](docs/substation_screenshots/transformer.jpg)

> 지금 이 저장소에서 실행할 수 있는 것은 **Gazebo 가상 변전소**입니다. AI, 과열 판단, 로봇 주행 코드는 아직 들어 있지 않습니다.

## 목적

설비는 고장 나기 전에 뜨거워지는 경우가 많습니다. 하지만 햇볕이나 반사 때문에 뜨거워 보일 때도 있어서, 알리기 전에 한 번 더 확인해야 합니다.

- **AI**는 열화상 사진에서 설비의 위치를 찾습니다.
- **과열**은 같은 설비의 세 상(A·B·C상) 온도를 비교하는 규칙으로 판단합니다.
- **로봇**은 과열이 의심되면 옆으로 자리를 옮겨 다시 찍고, 그래도 뜨거우면 운영자에게 알립니다.

## 순찰 흐름

```mermaid
flowchart LR
    A["다음 지점으로<br/>이동"] --> B["열화상 · RGB<br/>촬영"]
    B --> C["AI 설비 확인<br/>세 상 온도 비교"]
    C -->|정상| N["결과 기록"]
    C -->|의심 · 잘 안 보임| D["옆으로 옮겨<br/>한 번 재점검"]
    D -->|정상| N
    D -->|불확실| H["사람 확인 필요"]
    D -->|같은 상이 또 뜨거움| W["과열 경보"]
```

지점마다 이 과정을 되풀이하고, 모두 돌면 충전소로 돌아가 보고서를 저장합니다.

## 설비

가상 변전소에는 154/22.9kV 옥외 설비 7종 26개가 있습니다. 평소 전류가 흐르지 않는 접지개폐기를 뺀 22개를 점검합니다. AI는 변류기와 계기용 변압기를 "변성기" 하나로 묶어 모두 5종을 배웁니다.

| 설비 | 기호 | 개수 | AI가 배우는 이름 |
|---|---|---:|---|
| 주변압기 | TR | 2 | 주변압기 |
| 차단기 | CB | 4 | 차단기 |
| 단로기 | DS | 6 | 단로기 |
| 피뢰기 | LA | 4 | 피뢰기 |
| 변류기 | CT | 4 | 변성기 |
| 계기용 변압기 | CVT | 2 | 변성기 |
| 접지개폐기 | ES | 4 | 점검하지 않음 |

## 진행 상황

2026-12-28 기준입니다.

| 분야 | 상태 | 내용 | 저장소 |
|---|---|---|---|
| 가상 변전소 | 완료 | 설비 7종 26개, 순찰로, 점검 위치 4곳 | 있음 |
| 설비 찾기 AI | 진행 중 | 모델 비교를 마치고 사진 223장의 상자를 검수하는 중. 그 뒤 본 학습 | 아직 없음 |
| 과열 판단 | 시험함 | 세 상 비교와 재점검 규칙을 실제 정상 사진과 가상 상황 480건으로 시험 | 아직 없음 |
| 로봇 주행 | 추가 시험 필요 | RB-VOGUI로 점검 위치 4곳을 도는 시험을 클라우드에서 마침. 실행 PC에서는 아직 안 됨 | 아직 없음 |
| 사진부터 경보까지 연결 | 예정 | 본 학습 뒤 시작 | 아직 없음 |

지금까지 잰 설비 찾기 점수는 약 0.9(AP50, 1이 만점)입니다. **사람이 검수하기 전 상자로 잰 임시 점수**이며, 과열을 맞힌 정확도가 아닙니다. 자세한 수치와 한계는 [계획서](docs/plan.md)에 있습니다.

## Gazebo 실행

Ubuntu 24.04(WSL2 포함)와 Gazebo Harmonic이 필요합니다. 처음이라면 [설치 안내](docs/install.md)의 1번과 2번을 먼저 합니다. Gazebo Sim 8.16.0에서 검증했습니다. 모델과 텍스처는 저장소에 들어 있어 따로 받을 것이 없습니다.

```bash
git clone https://github.com/uhyon/SubstationInspectionAI.git
cd SubstationInspectionAI
./scripts/launch_substation.sh
```

화면이 열리면 다른 터미널에서 시점을 바꿀 수 있습니다. 시점은 `overview`, `transformer`, `line-bay`, `patrol` 네 가지입니다.

```bash
python3 scripts/substation_view.py transformer
```

화면 없이 실행하거나 파일을 검사할 때는 다음 명령을 씁니다.

```bash
./scripts/launch_substation.sh --server --iterations 1000   # 화면 없이 1,000번 실행
python3 scripts/validate_substation.py                      # 설비 수, 위치, 파일 검사
```

그림자 모드, 월드 다시 만들기, 성능 기록은 [변전소 환경 문서](docs/substation_environment.md)에 있습니다.

## 폴더

| 경로 | 내용 |
|---|---|
| `simulation/worlds/` | Gazebo 월드 |
| `simulation/config/` | 설비 목록, 순찰로와 점검 위치, 카메라 시점 |
| `simulation/models/`, `simulation/assets/` | 설비 3D 모형과 원본, 출처 기록 |
| `scripts/` | 실행, 월드 만들기, 검사 |
| `docs/` | 계획서, 설치 안내, 환경 문서 |
| `requirements.txt`, `requirements-train.txt` | Python 패키지 목록. 모델 실행용과 학습용 |

## 문서

- [계획서](docs/plan.md): 순찰 방법, 데이터, 모델 선정 이유, 과열 기준, 남은 일
- [설치 안내](docs/install.md): 새 PC에 Gazebo, Python 패키지, ROS 2를 설치하는 순서
- [변전소 환경](docs/substation_environment.md): 실행 방법, 배치, 검증과 성능 기록
- [변전소 구현 기록](PLANS.md) · [프로젝트 상태](docs/project_status.md)

## 출처와 범위

- 설비 3D 모형은 [kernelCAD](https://kernelcad.com/catalog/grid-substation/) 자료이며 CC0 1.0입니다. 파일별 출처는 [자산 목록](simulation/assets/asset_manifest.yaml)에 있습니다.
- 학습에 쓰는 열화상 사진과 학습한 모델 파일은 저장소에 올리지 않습니다. 자료별 출처와 라이선스는 [계획서](docs/plan.md#부록)에 있습니다.
- 연구와 교육용 가상 환경입니다. 실제 변전소 운영이나 안전 판단에 쓸 수 없습니다.
