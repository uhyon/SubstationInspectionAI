# SubstationInspectionAI
ROS 2-based autonomous substation inspection robot with RGB and thermal vision, active re-inspection, and power system outage impact analysis.

## Gazebo 변전소 환경

Gazebo Harmonic 8.16.0으로 검증한 154/22.9 kV 가상 변전소입니다. 저장소 루트에서 실행합니다.

```bash
./scripts/launch_substation.sh
./scripts/launch_substation.sh --server --iterations 1000
./scripts/launch_substation.sh --asset-test --server --iterations 1000
```

월드가 사용하는 모델과 텍스처는 저장소에 포함되어 있습니다. 카메라 시점, 재생성, 오프라인 실행과 최종 검증 결과는 [변전소 환경 문서](docs/substation_environment.md)를 참고하세요.

## MuJoCo 변전소 환경

Gazebo v0.1.0의 정적 변전소를 MuJoCo에서 실행할 수 있습니다. 별도 가상환경 설치, MJCF 생성, 검증 명령과 네 가지 비교 시점은 [MuJoCo 환경 문서](docs/mujoco_environment.md)를 참고하세요.
