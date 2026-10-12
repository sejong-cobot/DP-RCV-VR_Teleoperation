# 설치 및 준비

**Ubuntu 24.04 x86_64, NVIDIA GPU, Python 3.12** 환경에서 사용했습니다. Python 환경에는 [uv](https://docs.astral.sh/uv/getting-started/installation/)가 필요합니다. XR 조작의 기본 가상 컨트롤러에는 Docker가, Doosan SDK 브리지 빌드에는 C++ 컴파일러·`apt download`·`dpkg-deb`가 필요합니다. 장면만 240스텝 확인할 때는 Docker와 SDK 빌드가 필요하지 않습니다.

## 외부 소스와 Python 환경

이 저장소의 상위 디렉터리에 `IsaacLab/`을 둡니다. `doosan-robot2/`는 XR 조작용 SDK 브리지 또는 ROS 메시지를 준비할 때만 필요합니다. USD 장면은 이 저장소의 `src/doosan_teleop/assets/data/`에 있습니다. 아래 명령은 `doosan_teleop` 루트에서 실행합니다. 기존 체크아웃이 있다면 중복 복제하지 말고 버전을 확인하세요.

```text
workspace/
├── IsaacLab/
└── doosan_teleop/
    ├── src/doosan_teleop/assets/data/   # 저장소에 포함된 장면
    └── doosan-robot2/                   # XR 조작용 SDK·ROS 메시지 빌드 시
```

```bash
git clone https://github.com/isaac-sim/IsaacLab.git ../IsaacLab
git -C ../IsaacLab checkout 99b56e043aa7a5e330ca13de3dca1b51fb2289a3
uv sync --extra isaacsim --extra teleop
```

`virtual` 또는 `existing` IK로 XR 조작할 때는 Doosan SDK를 빌드합니다. 기본 `virtual` 제공자를 쓴다면 Docker 이미지도 받습니다.

```bash
git clone https://github.com/DoosanRobotics/doosan-robot2.git doosan-robot2
git -C doosan-robot2 checkout 6c5f3ba622bfa9d6f9cffebf21fa44f57db55b48
bash scripts/build_doosan_sdk.sh
# 기본 virtual IK를 사용할 때만:
docker pull doosanrobot/dsr_emulator:3.0.1
```

위 커밋은 현재 사용한 외부 소스 버전입니다. `pyproject.toml`은 `../IsaacLab`을 로컬 소스로 참조합니다. `--doosan_controller ros`를 사용한다면 Docker 이미지와 SDK 브리지는 필요하지 않으며, 대신 [ROS 메시지 빌드](development.md#환경-준비)와 별도 FK/IK 서비스를 준비합니다.

## 창고 자산 확인

창고 USD, 상대 참조 텍스처, 중력 보정 코드, H2017 URDF는 `src/doosan_teleop/assets/data/warehouse/`에 있습니다. 별도 delivery 경로나 환경변수는 필요하지 않습니다.

```text
src/doosan_teleop/assets/data/
├── robot/h2017.usd
└── warehouse/
    ├── warehouse_initial.usdc
    ├── textures/          # USD가 상대 경로로 참조하는 텍스처 12개
    ├── robot_control.py   # 중력 보정
    └── h2017.urdf         # 중력 보정에 필요한 로봇 정보
```

`robot_control.py`는 같은 폴더의 URDF를 읽습니다. 창고 USD의 텍스처 상대 경로를 유지해야 합니다. 두 USD의 출처와 라이선스 고지는 [자산 README](../src/doosan_teleop/assets/data/README.md)에 있습니다.

```bash
test -f src/doosan_teleop/assets/data/warehouse/warehouse_initial.usdc
test -f src/doosan_teleop/assets/data/robot/h2017.usd
file src/doosan_teleop/assets/data/warehouse/warehouse_initial.usdc
file src/doosan_teleop/assets/data/robot/h2017.usd
```

`file` 명령으로 두 USD가 `USD crate`인지 확인하세요. 장면 파일은 이 저장소에 포함되어 있습니다.

## 설치 확인

```bash
OMNI_KIT_ACCEPT_EULA=YES uv run --no-sync python scripts/run_doosan_teleop.py --help
```

`OMNI_KIT_ACCEPT_EULA=YES`는 Omniverse 이용약관을 이미 검토하고 수락한 경우에만 사용하세요. CloudXR 이용약관이 처음 표시되면 내용을 확인하고 응답해야 합니다. 실행과 Quest 연결은 [운영 문서](operations.md)에 있습니다.
