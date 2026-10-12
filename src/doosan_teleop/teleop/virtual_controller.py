"""Own exactly one project-scoped Doosan emulator container."""

import os
import subprocess
import time
import uuid


class VirtualDoosanController:
    IMAGE = "doosanrobot/dsr_emulator:3.0.1"

    def __init__(self):
        self.container_id: str | None = None
        self.port: int | None = None

    def __enter__(self):
        name = f"doosan_teleop_{os.getuid()}_{uuid.uuid4().hex[:12]}"
        command = [
            "docker",
            "run",
            "--detach",
            "--interactive",
            "--tty",
            "--rm",
            "--name",
            name,
            "--env",
            "ROBOT_MODEL=H2017",
            "--publish",
            "127.0.0.1::12345",
            self.IMAGE,
        ]
        try:
            result = subprocess.run(command, capture_output=True, text=True, check=True)
            self.container_id = result.stdout.strip()
            port = subprocess.run(
                ["docker", "port", self.container_id, "12345/tcp"],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.strip()
            self.port = int(port.rsplit(":", 1)[1])
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline:
                logs = subprocess.run(
                    ["docker", "logs", "--tail", "100", self.container_id],
                    capture_output=True,
                    text=True,
                    check=True,
                ).stdout
                if "Ready to use DRFL APIs." in logs and "Robot Model Number: H2017" in logs:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError("가상 컨트롤러가 30초 안에 준비되지 않았습니다")
        except (OSError, subprocess.CalledProcessError, ValueError, IndexError) as exc:
            self.__exit__(None, None, None)
            detail = exc.stderr.strip() if isinstance(exc, subprocess.CalledProcessError) else str(exc)
            raise RuntimeError(f"Doosan H2017 가상 컨트롤러 시작 실패: {detail}") from exc
        return self

    def __exit__(self, *_):
        if self.container_id:
            subprocess.run(["docker", "rm", "--force", self.container_id], capture_output=True, check=False)
            self.container_id = None
