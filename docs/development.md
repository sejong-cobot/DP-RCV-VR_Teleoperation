# 개발·검증

이 저장소는 Isaac Lab 작업 템플릿을 바탕으로 한 Python 패키지이지만, 현재 Doosan 원격 조작의 실행 진입점은 `scripts/run_doosan_teleop.py`입니다. `pyproject.toml`의 `isaaclab.tasks` 엔트리 포인트와 `src/doosan_teleop/tasks/`는 향후 작업 등록을 위한 자리이며 지금은 Doosan Gym 환경을 등록하지 않습니다.

## 저장소 배치

```text
doosan_teleop/
├── README.md, docs/                 # 사용자·운영·설계 문서
├── pyproject.toml, uv.lock            # Python 환경과 의존성 고정
├── scripts/
│   ├── run_doosan_teleop.py          # 실제 H2017/창고 XR 실행기
│   ├── build_doosan_sdk.sh           # 로컬 DRFL 브리지 빌드
│   ├── doosan_sdk_ik_worker.py       # SDK FK/IK 자식 프로세스
│   ├── doosan_ik_worker.py           # ROS 2 FK/IK 자식 프로세스
│   ├── run_quest3_teleop.sh          # 별도 Isaac Lab G1 XR 연결 예제
│   └── list_envs.py                  # 등록된 Isaac Lab 환경 표시
├── src/doosan_teleop/teleop/         # 상대 pose, 그립, IK, CloudXR 모듈
├── src/doosan_teleop/assets/data/    # 추적하는 USD 장면·텍스처·창고 보정 파일
├── src/doosan_teleop/tasks/          # 현재 Doosan 작업 등록 없음
├── tests/                             # 순수 로직과 등록 상태 검사
├── doosan-robot2/                     # 별도 Git 체크아웃, 추적하지 않음
└── .ros2/, .venv/                    # 로컬 빌드·실행 산출물
```

실행기는 `src/doosan_teleop/assets/data/`의 두 USD 장면을 읽습니다. 창고 장면은 같은 폴더의 텍스처·중력 보정 코드·URDF를 사용합니다. `doosan-robot2/`는 SDK 빌드와 ROS 메시지용 별도 체크아웃입니다.

## 환경 준비

Python 요구 범위는 `>=3.12,<3.13`입니다. `pyproject.toml`의 `[tool.uv.sources]`는 상위 디렉터리 `../IsaacLab`의 여러 로컬 패키지를 editable 소스로 참조합니다. 이 배치를 바꾸면 해당 상대 경로와 잠금 파일을 함께 검토해야 합니다. 서버에서 실제 시뮬레이션을 실행하려면 Isaac Sim·Isaac Lab, NVIDIA GPU와 실제 USD 바이너리가 필요합니다. Docker는 기본 `virtual` IK로 XR 조작할 때 필요합니다. 순수 수학·상태 로직 테스트에는 Quest나 시뮬레이터 화면이 필요하지 않습니다.

```bash
uv sync --extra isaacsim --extra teleop
# virtual 또는 existing IK로 XR 조작할 때:
bash scripts/build_doosan_sdk.sh
```

`build_doosan_sdk.sh`는 x86_64 Linux의 Doosan `libDRFL.a`와 Poco 라이브러리로 `.ros2/sdk/libdoosan_ik.so`를 만듭니다. 시스템 패키지를 자동 설치하는 대신 필요한 `.deb`를 프로젝트 내부에 내려받아 풉니다. ROS 서비스 경로를 사용한다면 별도로 `/opt/ros/jazzy`와 `dsr_msgs2` 빌드 결과가 필요합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base .ros2/log build --packages-select dsr_msgs2 \
  --base-paths doosan-robot2/dsr_msgs2 \
  --build-base .ros2/build --install-base .ros2/install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

ROS 서비스 `motion/ikin`, `motion/fkin`, `aux_control/get_solution_space`는 별도 컨트롤러에서 제공해야 합니다.

## 테스트와 코드 검사

```bash
uv run --no-sync pytest -q
uv run --no-sync ruff check scripts src tests
```

`tests/test_relative_teleop.py`는 클러치·좌표·IK 결과 선택을, `test_horizontal_cup.py`는 수평 유지와 그립 전환을, `test_button_toggle.py`와 `test_suction_cups.py`는 버튼·흡착 상태를 검사합니다. `test_registration.py`는 Doosan 작업이 등록되지 않은 현재 상태를 확인합니다. 이 테스트들은 Quest 영상, CloudXR 연결, 창고 충돌·흡착의 실제 Isaac Sim 실행을 자동으로 검증하지 않습니다. 환경 통합 확인은 [운영 문서](operations.md)의 창고 240스텝 실행과 사용자의 XR 조작 시험으로 수행합니다.

## 창고 장면 구조

`src/doosan_teleop/assets/data/warehouse/warehouse_initial.usdc`는 현재 실행기의 H1 경로와 아래 prim·링크 이름을 제공해야 합니다. 장면을 교체할 때 이 구조와 [자산의 상대 경로](setup.md#창고-자산-확인)를 확인하세요.

| 경로·이름 | 용도 |
| --- | --- |
| `/World/Stations/H1/Robot` | XR로 조작할 H2017 articulation |
| `root_joint`, `joint_1`–`joint_6` | articulation 루트와 순서가 있는 여섯 관절 |
| `base_link`, `tool0`, `link_6` | Doosan 기준 프레임, 목표 프레임, 흡착면 수평 유지 기준 |
| `/World/Stations/H1/Robot/SurfaceGripper` | H1 흡착기와 attachment point 물리 joint 여섯 개 |

H2·H3가 장면에 있어도 XR 입력과 IK는 H1에만 연결됩니다. 컵별 부착 수는 여섯 attachment joint의 `body1` 대상과 현재 붙든 물체를 대조해 읽습니다.

## 변경 지점과 확인할 항목

| 변경 목적 | 주로 보는 파일 | 함께 확인할 항목 |
| --- | --- | --- |
| H1 외 로봇 조작 | `run_doosan_teleop.py` | USD prim 경로, 관절·링크 이름, 그리퍼 접촉점 수, 시작 카메라 |
| 창고 장면 교체 | `assets/data/warehouse/`, `run_doosan_teleop.py`, [장면 구조](#창고-장면-구조) | 상대 USD 참조, 중력 코드의 URDF 경로, `base_link`·`tool0` 프레임 |
| 손 이동 감도·클러치 | `relative_pose.py` | 기준 pose를 배열 **복사본**으로 유지, 위치·회전 데드밴드, `--scale` |
| 흡착면 방향 | `horizontal_cup.py` | `link_6`↔`tool0` 회전과 컵 법선 부호, 그립 중 X·Y·yaw 고정 |
| Doosan IK 제공자 | `doosan_ik_client.py`, 두 worker, `doosan_sdk.cpp` | FK·IK 단위, 현재 관절각의 solution space, 비동기 응답과 세션 전환 |
| CloudXR·PC 동시 보기 | `run_doosan_teleop.py`, `cloudxr_proxy.py` | 신호·영상·WSS 포트, `PUBLIC_IP`, `NV_CXR_ENDPOINT_IP` |
| 컵별 상태 | `suction_cups.py`, `run_doosan_teleop.py` | SurfaceGripper attachment 여섯 개와 USD `body1` 기록 |

`RelativePoseClutch`는 트리거를 누를 때 손과 TCP를 기준으로 고정합니다. 창고 CPU 시뮬레이션의 pose 버퍼는 계속 갱신되므로 배열 view를 기준점으로 저장하면 목표 구가 로봇 움직임을 따라 드리프트합니다. `_robot_poses()`와 클러치의 스냅샷 복사를 유지하고, 버퍼 변이를 재현하는 테스트를 함께 수정해야 합니다.

`run_doosan_teleop.py`의 주 루프는 로봇 pose를 읽고 XR 목표를 계산한 뒤, IK 요청이 없을 때 최신 대기 목표를 워커에 전달합니다. 워커 결과는 세션 epoch와 관절 제한을 확인한 후 채택합니다. 루프를 바꿀 때는 트리거 해제·그립 전환 시 오래된 IK 응답이 새 기준점에 적용되지 않도록 확인하세요.

## 현재 범위

- 창고 장면은 저장소 내부의 스냅샷을 사용합니다. 실행기는 원본 delivery를 읽지 않습니다. 안정적인 라이브러리 API와 자동 궤적 내보내기는 아직 없습니다.
- 로봇의 FK/IK와 시뮬레이션 관절 추종은 구현되어 있습니다. 충돌 회피, 경로 계획, 안전한 물체 접근 경로 생성은 구현되어 있지 않습니다.
- XR·CloudXR·WebRTC·SurfaceGripper 결과는 실행 환경과 헤드셋 입력에 의존합니다. 순수 Python 테스트가 통과해도 실제 연결과 흡착 성공을 보장하지 않습니다.
