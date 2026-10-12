# 운영·문제 해결

이 문서는 Linux 서버에서 창고 H1을 Quest 3로 조작하고, 필요하면 Mac WebRTC Client에서 영상을 함께 보는 절차입니다. 설치 파일과 자산 배치는 [설치 및 준비](setup.md)에 있습니다. 실행 명령은 프로젝트 루트에서 사용하세요.

## 실행 전 확인

1. 저장소 내부의 창고·단독 H2017 USD가 있는지 확인합니다.
2. `../IsaacLab`과 `uv sync --extra isaacsim --extra teleop`으로 만든 환경을 준비합니다. XR 조작에서 `virtual`·`existing` IK를 쓰려면 `doosan-robot2/`와 `.ros2/sdk/libdoosan_ik.so`가 필요합니다. 기본 `virtual` IK에는 Docker 데몬과 `doosanrobot/dsr_emulator:3.0.1` 이미지도 필요합니다. `ros` IK는 [ROS 메시지 빌드](development.md#환경-준비)와 별도 서비스를 사용합니다.
3. 이전 Isaac Sim/CloudXR 세션이 종료되었는지 확인합니다. 같은 서버의 두 세션은 스트리밍 포트를 공유할 수 없습니다.
4. Quest와 Mac에서 서버 IP로 접근할 경로를 준비합니다. SSH 접속 가능 여부만으로 영상용 TCP·UDP 포트 접근을 보장할 수는 없습니다.

장면만 먼저 확인하려면 다음 명령을 실행합니다. 240물리 스텝 뒤 종료되며 Quest, Doosan IK, Docker를 시작하지 않습니다.

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run --no-sync python scripts/run_doosan_teleop.py \
  --warehouse --steps 240 --viz none
```

## Quest와 Mac 동시 실행

```bash
SERVER_IP=YOUR_SERVER_IP  # Mac과 Quest에서 접근 가능한 실제 서버 주소로 교체
OMNI_KIT_ACCEPT_EULA=YES PUBLIC_IP="$SERVER_IP" NV_CXR_ENDPOINT_IP="$SERVER_IP" \
  uv run --no-sync python scripts/run_doosan_teleop.py \
  --warehouse --xr --viz kit --livestream 1 \
  --teleop --diagnose_latency --render_interval 8
```

`SERVER_IP`는 Mac·Quest에서 접근 가능한 서버 주소로 바꾸세요. `--scale` 생략값은 `1.0`, `--joint_speed_scale` 생략값은 `0.8`입니다. `--render_interval 8`은 창고 기본값을 명시한 것입니다. 실행을 끝낼 때는 해당 터미널에서 `Ctrl+C`를 누릅니다.

### 추가 CLI 옵션

| 옵션 | 기본값·용도 |
| --- | --- |
| `--steps N` | 기본 `0`: 종료할 때까지 실행. 양수를 주면 그만큼의 물리 스텝 뒤 종료 |
| `--scale S` | 기본 `1.0`: 트리거 이후 손의 상대 위치·회전 배율. 유한한 양수만 허용 |
| `--joint_speed_scale S` | 기본 `0.8`: H2017 모델 최고 관절 속도에 적용할 배율. `0 < S ≤ 1` |
| `--render_interval N` | 창고 기본 `8`, 단독 로봇 기본 `1`: 렌더링 사이의 물리 스텝 수 |
| `--doosan_controller virtual\|existing\|ros` | 기본 `virtual`: 전용 Docker 에뮬레이터, 기존 컨트롤러의 FK/IK API, ROS 2 서비스 중 선택 |
| `--doosan_host`, `--doosan_port` | `existing`의 주소와 포트. 기본 `127.0.0.1:12345` |
| `--doosan_namespace` | `ros`의 서비스 네임스페이스. 기본 `dsr01` |

`--xr`을 지정하면 Quest용 CloudXR.js 런타임도 시작합니다. `--teleop`은 `--xr`가 필요하고, `--diagnose_latency`는 `--teleop`과 함께 사용합니다.

기본 `virtual` IK는 세션 전용 Docker 에뮬레이터를 사용합니다. `existing`은 지정한 Doosan 컨트롤러의 FK/IK 계산 API만 호출하며 로봇 이동 명령은 보내지 않습니다. `ros`를 사용하려면 [개발 문서의 ROS 메시지 빌드](development.md#환경-준비)와 별도 FK/IK 서비스를 준비해야 합니다.

Mac 영상을 쓰지 않을 때는 Quest 전용으로 실행하면 렌더·인코딩 부하를 줄일 수 있습니다.

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run --no-sync python scripts/run_doosan_teleop.py \
  --warehouse --xr --viz none --livestream 0 --teleop \
  --diagnose_latency
```

## 단독 H2017 조작

창고 없이 로봇만 조작할 때는 저장소 내부 `src/doosan_teleop/assets/data/robot/h2017.usd`를 사용합니다. 창고의 상자와 6컵 SurfaceGripper는 이 장면에 없습니다.

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run --no-sync python scripts/run_doosan_teleop.py \
  --xr --viz none --teleop
```

## 클라이언트 연결 순서

1. 서버 로그에서 `Quest 3 CloudXR 런타임 시작 완료`, `Doosan IK 연결 완료`, `H2017 로드 완료`를 확인합니다.
2. Quest 브라우저에서 [CloudXR.js 클라이언트](https://nvidia.github.io/IsaacTeleop/client/release-1.4.x/)를 열고 **Server IP**에 Quest에서 접근 가능한 서버 IP를 넣습니다. 안내되는 `https://<서버 IP>:48322/` 페이지에서 인증서를 승인한 뒤 CONNECT를 누릅니다.
3. Mac의 Isaac Sim WebRTC Streaming Client에서는 `PUBLIC_IP`로 지정한 서버 주소에 접속합니다. 이 앱은 **PC용 Kit 영상**을 보여주며 Quest의 CloudXR.js와 서로 다른 스트림을 사용합니다.
4. Quest에서 트리거를 누르면 서버에 `트리거 누름: 기준 pose 저장`이 출력됩니다. A를 누르면 `A 버튼 흡착 명령`이 출력됩니다. 입력이 도착하는지 먼저 확인한 다음 손·목표 구·팔의 움직임을 비교하세요.

동시 실행 모드의 포트는 다음과 같습니다. TCP와 UDP를 구분해 네트워크 정책에 반영해야 합니다.

| 용도 | 서버 포트 | 접속 주체 |
| --- | --- | --- |
| PC Kit WebRTC 신호 | `49100/tcp` | Mac WebRTC Client |
| PC Kit WebRTC 영상 | `48020/udp` | Mac WebRTC Client |
| CloudXR 신호 백엔드 | `49101/tcp` | 서버의 Quest WSS 프록시 |
| CloudXR 영상 | `47998/udp` | Quest |
| Quest 인증서·WSS | `48322/tcp` | Quest 브라우저 |

Quest 전용 모드에서는 CloudXR이 기본 신호 포트 `49100/tcp`, 영상 포트 `47998/udp`, WSS `48322/tcp`를 사용합니다. 동시 실행에서 CloudXR과 PC WebRTC의 영상 포트가 겹치지 않도록 이 프로젝트는 PC 영상만 `48020/udp`로 옮깁니다. `--livestream 1`은 `PUBLIC_IP`를 PC에 알리는 모드이고, `--livestream 2`는 사설 네트워크 주소를 알리는 모드입니다. 서버에 여러 인터페이스가 있으면 `1`과 명시한 주소를 권장합니다.

## 조작 확인

- **팔:** 트리거를 누르는 순간 현재 손과 실제 `tool0`를 기준으로 잡습니다. 움직이는 동안 붉은 구가 요청 위치를 표시하고, IK가 가능하면 팔이 따라갑니다. 손을 멈추거나 트리거를 놓아도 로봇은 이미 받은 목표에 도달할 때까지 더 움직일 수 있습니다.
- **흡착면 수평·Z 이동:** 트리거와 오른손 그립을 함께 누릅니다. 그립을 누른 순간의 실제 `tool0` X·Y와 흡착컵 yaw가 고정되고 손의 월드 Z 이동만 반영됩니다. 모드 전환 시 실제 로봇 위치를 새 기준으로 잡으므로 붉은 구 위치가 다시 맞춰집니다. 이 제약만으로 팔·상자의 모든 충돌을 피할 수는 없습니다.
- **흡착:** 컵을 상자 상면에 접근시킨 뒤 A를 한 번 눌렀다 놓습니다. `Closing`이면 접촉 시도 중, `Closed`면 부착 상태입니다. 실패해 `Open`으로 돌아오면 A를 다시 눌러 재시도할 수 있습니다. 성공했다면 다음 A 누름으로 해제합니다.

붉은 구는 위치만 표시하며 충돌체가 아닙니다. 구가 상자 안으로 들어가거나 팔과 떨어져 보여도 물리 접촉·IK 성공을 뜻하지 않습니다. 컵별 상태 로그는 `흡착 컵: 4/6 부착 (컵 번호 [1, 2, 4, 5], Closed)`처럼 표시됩니다.

## 지연과 목표 드리프트

`--diagnose_latency`의 `[DIAG]`와 `[POSE]`는 5초 간격입니다. 그립 모드를 바꾸지 않고 트리거를 유지한 채 측정하면 원인 분리가 쉽습니다.

| 로그 | 해석 |
| --- | --- |
| `실시간 배율` | `1.0x` 미만이면 시뮬레이션 시간이 실제 시간보다 느립니다. 이때 영상·관절 반응도 늦게 보일 수 있습니다. |
| `XR 읽기`, `유효` | XR 입력 읽는 시간과 유효한 손 pose가 나온 스텝 수입니다. |
| `sim.step`, `물리 전용`, `렌더 스텝` | 물리·렌더 부하입니다. PC와 Quest 스트림을 동시에 쓰면 렌더 시간이 늘 수 있습니다. |
| `Doosan 호출`, `IK 왕복` | 각각 FK/IK 제공자 처리와 요청부터 메인 루프 응답 확인까지의 시간입니다. |
| `채택/거절` | IK 결과가 현재 USD 관절 범위와 45° 연속성 조건을 통과한 수입니다. |
| `IK목표-속도제한 오차` | 채택된 IK 목표와 속도 제한을 적용한 관절 명령의 차이입니다. |
| `명령-실제 오차` | 관절 명령과 물리상 실제 관절의 차이입니다. |
| `XR 손 경로`, `목표 경로`, `실제 TCP 경로` | 각각 컨트롤러, 붉은 목표 구, 실제 로봇의 5초간 누적 이동량입니다. |

손과 목표가 함께 많이 움직이면 XR 추적과 손 움직임을 확인합니다. 손 경로가 작은데 목표 경로가 훨씬 크면 클러치 기준점·좌표 변환 문제를 조사합니다. 손과 목표가 멈췄는데 실제 TCP만 움직이면 기존 관절 목표를 따라가는 중입니다. 그립 전환은 목표를 다시 기준 잡으므로 수평 유지가 꺼진 연속 구간에서 먼저 비교하세요. `IK해 최대변화`가 손 움직임에 비해 크면 해 분기 변화나 특이 자세를 확인합니다.

`--joint_speed_scale 1.0`은 모델 최고 속도까지 허용합니다. `실시간 배율`이 낮은 경우에는 속도 배율보다 영상·렌더 부하를 먼저 줄이세요. `--render_interval`을 늘리면 렌더 횟수가 줄지만 화면 갱신도 느려집니다.

## 오류별 확인 위치

| 증상 | 확인 |
| --- | --- |
| 창고 USD 또는 중력 코드가 없음 | [저장소 내부 자산 배치](setup.md#창고-자산-확인)와 파일 경로 확인 |
| `CloudXR WSS 포트 48322/tcp가 이미 사용 중` | `ss -ltnp '( sport = :48322 )'`와 `pgrep -af 'scripts/run_doosan_teleop.py'`로 남은 세션 확인 |
| Quest CONNECT 직후 `Disconnected` | Quest→서버 `48322/tcp`·`47998/udp`, 인증서 승인, 서버의 CloudXR 로그(`~/.cloudxr/logs/dual_stream_wss.log`) 확인 |
| Mac Client 회색 화면 | Mac→서버 `49100/tcp`·`48020/udp`, `PUBLIC_IP`와 `--livestream 1` 확인 |
| Doosan IK 준비 실패 | Docker 데몬·이미지·`.ros2/sdk/libdoosan_ik.so` 확인. `existing`/`ros` 모드라면 해당 컨트롤러·서비스 주소 확인 |
| 붉은 구는 움직이고 로봇은 멈춤 | IK 경고, `[DIAG] 채택/거절`, 관절 한계 확인. 손을 가능한 범위로 되돌리거나 트리거를 놓고 다시 눌러 기준 재설정 |
| `Closed`인데 `확인 불가/6` | SurfaceGripper 전체 상태는 닫혔지만 컵별 joint `body1` 대상이 보이지 않는 상태. 컵 수를 성공으로 해석하지 말고 USD attachment 구성을 확인 |

서버에서 리스너를 확인할 때는 `ss -ltnup`을 사용합니다. 포트는 프로세스가 떠 있어도 방화벽이나 Tailscale 정책에서 막힐 수 있으므로 클라이언트 쪽 접근도 확인해야 합니다. 여러 스트리밍 연결을 시험할 때는 기존 세션을 종료한 다음 새 명령을 실행하세요.
