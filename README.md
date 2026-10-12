<div align="center">

# VR 기반 Doosan H2017 원격 조작

Meta Quest 3로 Isaac Sim의 Doosan H2017을 직접 움직이고, 창고 장면에서 6컵 흡착 그리퍼로 상자를 다루는 원격 조작 프로젝트

</div>

## 소개

![VR 원격 조작 시연](docs/media/VR_Teleop.gif)

**Quest 3 오른손 컨트롤러의 움직임을 H2017의 목표 자세로 바꿔 Isaac Sim에서 실행**합니다. 사용자는 VR 화면으로 장면을 보면서 로봇을 움직이고, 흡착 그리퍼로 상자를 붙잡아 옮길 수 있습니다.

창고 장면에서는 이 저장소에 포함된 USD의 H1 로봇과 상자를 사용합니다. 창고 없이 H2017만 불러오는 단독 장면도 지원합니다.

## 실행 환경

- Ubuntu 24.04 (x86_64), NVIDIA GPU
- Python 3.12, Isaac Sim, Isaac Lab
- Meta Quest 3 (XR 조작 시)
- Doosan SDK (`virtual`·`existing` IK 사용 시), Docker (`virtual` IK 사용 시)

## 주요 기능

| 기능 | 내용 |
| --- | --- |
| VR 팔 조작 | 오른손 트리거를 누른 시점의 손과 로봇 자세를 기준으로 삼아, 이후 손의 상대 위치·회전을 로봇 `tool0` 목표에 반영합니다. 트리거를 놓으면 새 목표 생성을 멈춥니다. |
| 수직 인양 보조 | 창고에서 그립을 누르는 동안 흡착면을 수평으로 유지하고 X·Y·yaw를 고정해 손의 Z축 이동만 반영합니다. |
| 흡착 조작 | A 버튼 한 번으로 6컵 SurfaceGripper의 흡착과 해제를 전환합니다. 창고 장면에서 흡착 상태와 USD에 기록된 컵별 부착 수를 확인할 수 있습니다. |
| Doosan FK/IK 연동 | Doosan TCP와 시뮬레이터 `tool0` 사이 오프셋을 교정하고, FK/IK 결과를 관절 목표로 변환합니다. 기본 계산 제공자는 세션 전용 Docker 에뮬레이터이며 기존 컨트롤러의 계산 API와 ROS 2 서비스도 선택할 수 있습니다. |
| XR·PC 화면 | Quest에는 CloudXR.js 영상을 제공하며, 선택적으로 PC용 WebRTC 영상을 동시에 볼 수 있습니다. |
| 조작 진단 | 요청한 `tool0` 위치를 붉은 목표 구로 표시하고, 선택적으로 XR·IK·시뮬레이션 지연과 관절 추종 상태를 출력합니다. |

## 동작 흐름

```mermaid
flowchart LR
    Quest["Quest 3<br/>오른손 pose·버튼"] --> Target["상대 pose 계산<br/>수직 이동 제약"]
    Target --> IK["Doosan FK/IK<br/>관절 해 선택"]
    IK --> Joint["관절 범위·속도 제한"]
    Joint --> Sim["Isaac Sim<br/>H2017 물리 동작"]
    Quest --> Suction["A 버튼<br/>흡착·해제"]
    Suction --> Sim
    Sim --> View["Quest XR 화면<br/>선택적 PC WebRTC"]
    Sim --> Target
```

손의 목표 자세는 비동기 IK 워커로 전달됩니다. 계산된 관절 해가 범위와 연속성 조건을 통과하면 속도를 제한해 시뮬레이터에 적용합니다. 그립 모드를 바꾸거나 트리거를 놓은 뒤 도착한 오래된 IK 응답은 새 조작 기준에 적용하지 않습니다. 자세한 좌표 변환과 제어 루프는 [구조와 제어 파이프라인](docs/architecture.md)에 정리되어 있습니다.

## 장면

- **창고 H1:** `src/doosan_teleop/assets/data/warehouse/`의 USD, 텍스처, H2017, 상자, 6컵 SurfaceGripper를 불러와 상자 조작을 시뮬레이션합니다.
- **단독 H2017:** `src/doosan_teleop/assets/data/robot/h2017.usd`를 불러와 팔 조작을 확인합니다.

두 장면의 USD와 창고 텍스처·중력 보정 파일은 저장소에 포함됩니다. Doosan 소스는 SDK 빌드와 ROS 메시지용으로 별도 체크아웃합니다. 자산 배치와 준비 절차는 [설치 및 준비](docs/setup.md)에 있습니다.

## 현재 범위

이 프로젝트는 사용자가 직접 목표를 만드는 **시뮬레이션 원격 조작**을 다룹니다. 자동 파지·이송 계획, 장애물 회피, 실제 로봇 관절 명령, 조작 궤적의 자동 저장은 구현되어 있지 않습니다. 그립의 수직 이동 제약도 충돌을 검사하거나 회피 경로를 만들지는 않습니다. 붉은 목표 구는 요청 위치를 나타내며, IK 성공이나 실제 접촉을 뜻하지 않습니다.

## 관련 문서

- [설치 및 준비](docs/setup.md): 외부 소스, Python 환경, Docker, 저장소 내부 장면 확인
- [운영·문제 해결](docs/operations.md): Quest·PC 연결, 조작 확인, 지연 진단
- [구조와 제어 파이프라인](docs/architecture.md): 좌표계, FK/IK, 관절·흡착 상태
- [개발·검증](docs/development.md): 파일 구성과 테스트
