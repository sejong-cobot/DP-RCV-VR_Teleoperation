"""Nonblocking IPC client for the Doosan ROS 2 IK worker."""

import json
import subprocess
import threading
from pathlib import Path
from queue import Empty, Queue


class DoosanIkClient:
    def __init__(
        self,
        project_root: Path,
        namespace: str = "dsr01",
        *,
        sdk_host: str | None = None,
        sdk_port: int = 0,
        sdk_virtual: bool = False,
    ):
        if sdk_host is None:
            command = [
                "bash",
                "-c",
                'source /opt/ros/jazzy/setup.bash && source "$1" && exec /usr/bin/python3 "$2" "$3"',
                "bash",
                str(project_root / ".ros2/install/setup.bash"),
                str(project_root / "scripts/doosan_ik_worker.py"),
                namespace,
            ]
        else:
            command = [
                "/usr/bin/python3",
                str(project_root / "scripts/doosan_sdk_ik_worker.py"),
                str(project_root / ".ros2/sdk/libdoosan_ik.so"),
                sdk_host,
                str(sdk_port),
                "virtual" if sdk_virtual else "existing",
            ]
        self.process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.messages: Queue[dict] = Queue()
        self.pending = False
        self.next_id = 1
        self._dead_reported = False
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        assert self.process.stdout is not None
        for line in self.process.stdout:
            try:
                self.messages.put(json.loads(line))
            except json.JSONDecodeError:
                self.messages.put({"type": "error", "error": line.strip()})

    def await_ready(self, timeout=40.0):
        try:
            message = self.messages.get(timeout=timeout)
        except Empty as exc:
            raise RuntimeError("Doosan ROS2 IK 브리지가 시작되지 않았습니다") from exc
        if message.get("type") != "ready":
            raise RuntimeError(message.get("error", str(message)))

    def submit(self, pos: list[float], joint_deg: list[float]) -> int | None:
        if self.pending or self.process.poll() is not None:
            return None
        request_id = self.next_id
        self.next_id += 1
        self.pending = True
        assert self.process.stdin is not None
        self.process.stdin.write(
            json.dumps({"type": "ik", "id": request_id, "pos": pos, "joint_deg": joint_deg}) + "\n"
        )
        self.process.stdin.flush()
        return request_id

    def get_fk(self, joint_deg: list[float], timeout=4.0) -> list[float]:
        if self.pending or self.process.poll() is not None:
            raise RuntimeError("Doosan FK 서비스에 연결할 수 없습니다")
        request_id = self.next_id
        self.next_id += 1
        assert self.process.stdin is not None
        self.process.stdin.write(json.dumps({"type": "fk", "id": request_id, "joint_deg": joint_deg}) + "\n")
        self.process.stdin.flush()
        try:
            message = self.messages.get(timeout=timeout)
        except Empty as exc:
            raise RuntimeError("Doosan FK 응답 시간 초과") from exc
        if message.get("type") != "fk" or message.get("id") != request_id:
            raise RuntimeError(message.get("error", str(message)))
        return message["posx"]

    def poll(self) -> list[dict]:
        results = []
        while True:
            try:
                message = self.messages.get_nowait()
            except Empty:
                break
            self.pending = False
            results.append(message)
        if self.process.poll() is not None and not self._dead_reported:
            self.pending = False
            self._dead_reported = True
            results.append({"type": "fatal", "error": "Doosan ROS2 IK 프로세스가 종료됐습니다"})
        return results

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
