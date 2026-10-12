"""Call Doosan's DRFL FK/IK through the project-local native bridge."""

import ctypes
import json
import math
import os
import sys
import time

_protocol_stream = sys.stdout


def emit(message):
    _protocol_stream.write(json.dumps(message) + "\n")
    _protocol_stream.flush()


def six_values(values):
    numbers = [float(value) for value in values]
    if len(numbers) != 6 or not all(math.isfinite(number) for number in numbers):
        raise ValueError("Doosan 입력은 유한한 숫자 6개여야 합니다")
    return (ctypes.c_double * 6)(*numbers)


def main():
    global _protocol_stream
    # Native DRFL diagnostics may write to stdout. Keep JSON IPC on its own fd.
    _protocol_stream = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    library_path, host, port_text, controller_type = sys.argv[1:5]
    library = ctypes.CDLL(library_path)
    pointer = ctypes.POINTER(ctypes.c_double)
    library.doosan_open.argtypes = [ctypes.c_char_p, ctypes.c_uint]
    library.doosan_open.restype = ctypes.c_void_p
    library.doosan_close.argtypes = [ctypes.c_void_p]
    library.doosan_prepare_virtual.argtypes = [ctypes.c_void_p]
    library.doosan_prepare_virtual.restype = ctypes.c_int
    library.doosan_fk.argtypes = [ctypes.c_void_p, pointer, pointer]
    library.doosan_fk.restype = ctypes.c_int
    library.doosan_ik.argtypes = [ctypes.c_void_p, pointer, pointer, pointer]
    library.doosan_ik.restype = ctypes.c_int

    handle = None
    port = int(port_text)
    deadline = time.monotonic() + 30.0
    while handle is None and time.monotonic() < deadline:
        handle = library.doosan_open(host.encode(), port)
        if handle is None:
            time.sleep(0.5)
    if handle is None:
        emit({"type": "fatal", "error": f"Doosan 컨트롤러 연결 실패: {host}:{port}"})
        return 2
    try:
        if controller_type == "virtual" and not library.doosan_prepare_virtual(handle):
            emit({"type": "fatal", "error": "Doosan 가상 컨트롤러 제어 권한 요청 실패"})
            return 2
        emit({"type": "ready"})
        for line in sys.stdin:
            request = None
            try:
                request = json.loads(line)
                joints = six_values(request["joint_deg"])
                result = (ctypes.c_double * 6)()
                if request.get("type") == "fk":
                    if not library.doosan_fk(handle, joints, result):
                        raise RuntimeError("Doosan SDK FK 실패")
                    emit({"type": "fk", "id": request["id"], "posx": list(result)})
                elif request.get("type") == "ik":
                    pose = six_values(request["pos"])
                    provider_started = time.perf_counter()
                    succeeded = library.doosan_ik(handle, pose, joints, result)
                    provider_ms = (time.perf_counter() - provider_started) * 1000.0
                    if not succeeded:
                        raise RuntimeError("Doosan SDK IK 실패")
                    emit({"type": "ik", "id": request["id"], "joint_deg": list(result), "provider_ms": provider_ms})
                else:
                    raise ValueError("알 수 없는 Doosan SDK 요청")
            except Exception as exc:
                emit(
                    {"type": "error", "id": request.get("id") if isinstance(request, dict) else None, "error": str(exc)}
                )
    finally:
        library.doosan_close(handle)
    return 0


if __name__ == "__main__":
    sys.exit(main())
