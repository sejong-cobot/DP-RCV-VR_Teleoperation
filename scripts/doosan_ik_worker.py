"""ROS 2 subprocess for Doosan's own IK services. JSON lines over stdio."""

import json
import math
import sys
import time

import rclpy
from dsr_msgs2.srv import Fkin, GetSolutionSpace, Ikin


def emit(message):
    print(json.dumps(message), flush=True)


def call(node, client, request, timeout=2.0):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        raise TimeoutError(f"Doosan 서비스 응답 시간 초과: {client.srv_name}")
    result = future.result()
    if result is None:
        raise RuntimeError(f"Doosan 서비스 호출 실패: {client.srv_name}")
    return result


def main():
    namespace = sys.argv[1].strip("/")
    rclpy.init()
    node = rclpy.create_node("doosan_teleop_ik_bridge")
    try:
        space_client = node.create_client(GetSolutionSpace, f"/{namespace}/aux_control/get_solution_space")
        ik_client = node.create_client(Ikin, f"/{namespace}/motion/ikin")
        fk_client = node.create_client(Fkin, f"/{namespace}/motion/fkin")
        if not all(client.wait_for_service(timeout_sec=5.0) for client in (space_client, ik_client, fk_client)):
            emit(
                {
                    "type": "fatal",
                    "error": f"/{namespace}/motion/ikin, motion/fkin 또는 get_solution_space 서비스가 없습니다",
                }
            )
            return 2
        emit({"type": "ready"})
        for line in sys.stdin:
            request = None
            try:
                request = json.loads(line)
                joint_deg = [float(v) for v in request["joint_deg"]]
                if len(joint_deg) != 6 or not all(map(math.isfinite, joint_deg)):
                    raise ValueError("Doosan 관절값 6개가 유한해야 합니다")
                if request.get("type") == "fk":
                    fk = call(node, fk_client, Fkin.Request(pos=joint_deg, ref=0))
                    if not fk.success:
                        raise RuntimeError("Doosan FK로 TCP 프레임을 확인하지 못했습니다")
                    emit({"type": "fk", "id": request["id"], "posx": list(fk.conv_posx)})
                    continue
                pos = [float(v) for v in request["pos"]]
                if len(pos) != 6 or not all(map(math.isfinite, pos)):
                    raise ValueError("IK 입력은 유한한 6D pose여야 합니다")
                provider_started = time.perf_counter()
                space = call(node, space_client, GetSolutionSpace.Request(pos=joint_deg))
                if not space.success or not 0 <= space.sol_space <= 7:
                    raise RuntimeError("현재 관절의 Doosan solution space를 구하지 못했습니다")
                ik = call(node, ik_client, Ikin.Request(pos=pos, sol_space=space.sol_space, ref=0))
                if not ik.success:
                    raise RuntimeError("Doosan IK가 목표 pose를 풀지 못했습니다")
                provider_ms = (time.perf_counter() - provider_started) * 1000.0
                emit({"type": "ik", "id": request["id"], "joint_deg": list(ik.conv_posj), "provider_ms": provider_ms})
            except Exception as exc:
                emit(
                    {
                        "type": "error",
                        "id": request.get("id") if isinstance(request, dict) else None,
                        "error": str(exc),
                    }
                )
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
