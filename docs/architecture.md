# 구조와 제어 파이프라인

이 문서는 현재 `scripts/run_doosan_teleop.py`의 창고 H1 원격 조작 경로를 설명합니다. 로봇 동작은 Isaac Sim 안에서만 일어납니다. Doosan 컨트롤러는 FK/IK 계산에 사용하고, 팔 관절 명령과 상자 접촉은 시뮬레이터가 처리합니다.

```mermaid
flowchart LR
    Q[Quest 3 오른손 입력] --> X[XR pose·버튼 읽기]
    X --> C[상대 pose와 그립 수평 제약]
    C --> F[USD tool0 목표 → Doosan TCP 목표]
    F --> W[비동기 FK/IK 워커]
    W --> J[관절 한계·연속성 검사]
    J --> V[관절 속도 제한]
    V --> P[Isaac Sim H1 물리]
    P --> C
    X --> G[A 버튼 흡착 명령]
    G --> S[SurfaceGripper·컵별 상태]
    P --> S
```

## 구성 요소

| 파일 | 책임 |
| --- | --- |
| `scripts/run_doosan_teleop.py` | CLI, 장면과 XR 초기화, 매 스텝 제어 루프와 진단 |
| `teleop/relative_pose.py` | 손·TCP 기준점 저장, 상대 목표, 좌표 변환, 관절 해 선택 |
| `teleop/horizontal_cup.py` | 그립 버튼 중 월드 X·Y와 yaw 고정, 손의 Z 이동만 반영, 흡착면 수평 유지 |
| `teleop/doosan_ik_client.py` | FK/IK 자식 프로세스와 JSON 줄 단위 통신 |
| `scripts/doosan_sdk_ik_worker.py`, `teleop/doosan_sdk.cpp` | Doosan DRFL SDK의 `fkin`, `get_solution_space`, `ikin` 호출 |
| `scripts/doosan_ik_worker.py` | 같은 계산의 ROS 2 서비스 경로 |
| `teleop/virtual_controller.py` | 기본 Docker 에뮬레이터의 시작·정리 |
| `teleop/button_toggle.py`, `teleop/suction_cups.py` | A 버튼 토글, 재시도, 여섯 컵 부착 수 |
| `teleop/cloudxr_proxy.py` | PC WebRTC와 CloudXR 동시 실행용 Quest WSS 프록시 |

## 시작 시 교정과 좌표계

Isaac Sim의 `body_pose_w`는 월드 좌표의 위치 **m**와 쿼터니언 **xyzw**를 제공합니다. 창고 CPU 물리에서는 이 배열이 스텝마다 갱신되므로 기준 pose는 복사해 고정합니다. Doosan `posx`는 `base_link` 기준 위치 **mm**와 자세 **intrinsic ZYZ 각도**를 사용합니다. 관절값은 내부적으로 rad, Doosan API에서는 deg입니다.

시작 시 현재 USD 관절각 `q₀`에 대해 Doosan FK를 한 번 호출합니다. 같은 자세에서 USD `tool0`의 `base_link` 기준 pose를 읽어 두 프레임 사이 고정 오프셋을 구합니다.

```text
T_base_tool0(q₀)   = inverse(T_world_base) · T_world_tool0(q₀)
T_vendor_tool0    = inverse(T_base_vendor_TCP_FK(q₀)) · T_base_tool0(q₀)
T_base_vendor_goal = inverse(T_world_base) · T_world_tool0_goal · inverse(T_vendor_tool0)
```

`tool0`는 USD 로봇의 목표로 쓰는 물리 링크 프레임입니다. Doosan FK가 반환하는 TCP와 같다고 가정하지 않으며, 위 오프셋을 측정해서 변환합니다. 흡착컵 면의 방향은 별도의 `link_6` 프레임과 `tool0` 사이 회전 관계로 계산합니다. USD나 툴을 교체하면 이 프레임 이름·오프셋·흡착면 방향을 다시 확인해야 합니다.

## 한 물리 스텝에서 하는 일

1. Quest 오른손 컨트롤러의 유효한 월드 pose, 트리거, 그립, A 버튼을 읽습니다. 위치·방향 추적이 무효이면 손 pose를 사용하지 않습니다.
2. 트리거가 `0.65` 이상이 된 순간 손과 실제 `tool0` pose를 기준으로 저장합니다. `0.45` 이하로 내려가면 새 목표 생성을 멈추고 마지막 관절 목표를 유지합니다. 추적을 잃으면 클러치가 해제됩니다.
3. 목표 위치는 `p_goal = p_tcp_기준 + scale × (p_hand_현재 − p_hand_기준)`입니다. 목표 회전은 손의 회전 변화량을 `scale` 배로 적용합니다. 기본 `scale=1.0`입니다. 마지막으로 보낸 손 입력과 비교해 이동 1mm 미만 **이면서** 회전 0.5° 미만이면 새 목표를 보내지 않습니다.
4. 그립을 누르는 순간 실제 `tool0`의 월드 X·Y를 고정하고, 흡착면을 수평으로 맞춘 방향을 저장합니다. 누르는 동안에는 손의 상대 Z 이동만 위치에 적용하며 손의 yaw·기울기 변화는 무시합니다. 그립을 놓으면 실제 로봇 pose로 기준을 다시 잡아 X·Y 이동과 자유 회전을 재개합니다.
5. 목표를 Doosan TCP `posx`로 바꿔 IK 워커에 보냅니다. 워커가 처리 중이면 가장 최근 목표 하나만 대기시키고 메인 물리 루프는 계속 돕니다. 트리거·그립 전환 이전의 오래된 IK 응답은 채택하지 않습니다.
6. FK/IK 결과의 관절별 `±360°` 동치각 중 현재 각에 가까운 값을 선택합니다. USD 관절 범위 밖이거나 어느 한 축이라도 현재 각에서 45°를 초과해 점프하는 해는 거절합니다. 유효한 목표가 다시 들어오면 트리거를 유지한 상태에서도 이어서 움직입니다.
7. 채택한 관절 목표 `desired`까지 각 축의 최대 변화량을 `joint_max_velocity × joint_speed_scale × physics_dt`로 제한해 `target`을 갱신합니다. 창고 모드는 저장소 내부 `assets/data/warehouse/robot_control.py`의 `CalibratedGravity`로 위치 드라이브 목표를 보정한 뒤 CPU PhysX에서 240Hz 물리 스텝을 실행합니다. 기본 렌더 간격은 8물리 스텝입니다.

Doosan SDK 워커는 현재 관절각으로 `get_solution_space`를 호출해 로봇 팔의 해 분기를 고르고, 그 번호를 `ikin`에 전달합니다. ROS 경로도 동일한 순서를 서비스 호출로 수행합니다. 이 경로는 목표 pose를 풀고 관절 명령을 제한하는 **실시간 추종**이며, 장애물 회피나 경로 계획은 수행하지 않습니다. 그립 중 수직 이동 제약은 인양할 상자의 횡이동·회전을 억제하지만, 로봇 팔 전체와 주변 물체 사이의 충돌 가능성을 검사하지는 않습니다.

## 흡착기와 입력 상태

| 입력·상태 | 동작 |
| --- | --- |
| 트리거 누름 | 현재 손·실제 `tool0`를 새 기준으로 잡고 팔 조작 시작 |
| 트리거 해제 | 새 목표 계산 중지, 마지막 관절 목표 유지 |
| 그립 누름·유지 | 흡착컵 수평 유지, X·Y·yaw 고정, 손의 Z 이동만 반영 |
| 그립 해제 | 실제 로봇 pose에서 X·Y 이동과 자유 회전 재개 |
| A 한 번 누름 | 흡착 `Closing` 요청. 버튼을 계속 누를 필요 없음 |
| `Closed` | 물체 부착 상태를 다음 A 누름까지 유지 |
| 실패 후 `Open` | 자동 Open과 A 토글 초기화. A를 놓고 다시 누르면 재시도 |

A 버튼은 관찰된 **해제 후 새 누름**마다 한 번 토글됩니다. 일시적인 컨트롤러 추적 손실 뒤에도 해제를 다시 관찰해야 오작동하지 않습니다. `Closing`은 접촉 시도 중이며 `Closed`는 gripper가 부착을 보고한 상태입니다. 접촉점 6개의 부착 수는 약 0.1초마다 USD joint 대상과 현재 붙든 물체를 대조합니다. 전체 상태가 `Closed`여도 컵별 joint 대상이 기록되지 않으면 개수를 추정하지 않고 `확인 불가/6`으로 남깁니다.

## 화면과 시간

`/World/TeleopTarget`의 붉은 반지름 1cm 구는 손이 요청한 USD `tool0` **위치**입니다. 회전은 표시하지 않으며 충돌체가 없습니다. IK가 거절되어 팔이 멈춰도 구는 요청 위치로 이동할 수 있습니다. PC Kit/WebRTC는 `/World/H2017FrontCamera`를 사용하고, 창고 XR 시작 시점은 H1 앞 `/World/XRAnchor`로 잡습니다.

`--render_interval 8`은 영상 렌더 횟수를 줄일 뿐 `--scale`이나 물리 시간 간격을 바꾸지 않습니다. 240Hz는 **시뮬레이션 시간의 목표 물리 빈도**입니다. 로그의 `실시간 배율`이 `0.67x`면 시뮬레이션 시간이 실제 시간보다 느리게 흐르므로 영상과 로봇 추종 지연이 남을 수 있습니다. 목표 구만 손보다 훨씬 많이 이동하면 [운영 진단](operations.md#지연과-목표-드리프트)을 확인하세요.
