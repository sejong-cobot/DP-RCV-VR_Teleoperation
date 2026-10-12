"""CloudXR.js WSS proxy with a configurable local CloudXR signaling port."""

import asyncio
import socket
import threading
import time
from pathlib import Path


class CloudXrWssProxy:
    def __init__(self, backend_port: int, proxy_port: int = 48322, backend_host: str = "localhost"):
        from isaacteleop.cloudxr.wss import run

        with socket.socket() as probe:
            # A closed WSS connection may leave TIME_WAIT sockets behind. The
            # asyncio server reuses the address too, so probe with the same rule.
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(("0.0.0.0", proxy_port))
            except OSError as exc:
                raise RuntimeError(f"CloudXR WSS 포트 {proxy_port}/tcp가 이미 사용 중입니다") from exc
        self._loop = asyncio.new_event_loop()
        self._stop = self._loop.create_future()
        self._error: Exception | None = None
        log_path = Path.home() / ".cloudxr/logs/dual_stream_wss.log"
        log_path.parent.mkdir(parents=True, exist_ok=True)

        def worker():
            asyncio.set_event_loop(self._loop)
            try:
                self._loop.run_until_complete(
                    run(
                        log_file_path=log_path,
                        stop_future=self._stop,
                        backend_host=backend_host,
                        backend_port=backend_port,
                        proxy_port=proxy_port,
                    )
                )
            except Exception as exc:
                self._error = exc
            finally:
                self._loop.close()

        self._thread = threading.Thread(target=worker, name="cloudxr-dual-wss", daemon=True)
        self._thread.start()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self._error is not None:
                raise RuntimeError("CloudXR WSS 프록시 시작 실패") from self._error
            if not self._thread.is_alive():
                raise RuntimeError("CloudXR WSS 프록시가 예기치 않게 종료됐습니다")
            try:
                with socket.create_connection(("127.0.0.1", proxy_port), timeout=0.2):
                    return
            except OSError:
                time.sleep(0.1)
        self.close()
        raise TimeoutError(f"CloudXR WSS 프록시가 {proxy_port}/tcp를 열지 못했습니다")

    def close(self):
        if self._thread.is_alive() and not self._loop.is_closed() and not self._stop.done():
            self._loop.call_soon_threadsafe(self._stop.set_result, None)
            self._thread.join(timeout=5.0)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
