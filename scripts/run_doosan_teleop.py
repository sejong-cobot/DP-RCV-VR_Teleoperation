"""Run the Doosan H2017 scene and optional XR teleoperation.

Run from the project root:
    OMNI_KIT_ACCEPT_EULA=YES uv run --no-sync python scripts/run_doosan_teleop.py \
        --xr --viz kit --livestream 2 --teleop
"""

import argparse
import importlib.util
import os
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from isaaclab.app import add_launcher_args, launch_simulation

from doosan_teleop.assets import DOOSAN_TELEOP_ASSETS_DIR

parser = argparse.ArgumentParser(description="Doosan H2017 시뮬레이션과 XR 원격 조작")
parser.add_argument("--steps", type=int, default=0, help="검증용 실행 스텝 수. 0이면 창을 닫을 때까지 실행")
parser.add_argument("--teleop", action="store_true", help="Quest 3 오른쪽 컨트롤러 상대 pose로 H2017 조작")
parser.add_argument("--warehouse", action="store_true", help="창고 USD 장면을 열고 H1 로봇을 사용")
parser.add_argument("--scale", type=float, default=1.0, help="트리거 이후 컨트롤러의 상대 위치·회전 배율(기본 1.0)")
parser.add_argument(
    "--joint_speed_scale",
    type=float,
    default=0.8,
    help="H2017 모델 관절 최고 속도에 대한 명령 배율(0 초과~1 이하, 기본 0.8)",
)
parser.add_argument("--diagnose_latency", action="store_true", help="5초마다 IK·시뮬레이션·관절 추종 지연 출력")
parser.add_argument(
    "--render_interval",
    type=int,
    default=None,
    help="렌더링 사이의 물리 스텝 수(기본: 창고 8, 단독 로봇 1)",
)
parser.add_argument(
    "--doosan_controller",
    choices=("virtual", "existing", "ros"),
    default="virtual",
    help="IK 제공자: 프로젝트 전용 H2017 가상 컨트롤러(기본), 기존 Doosan 컨트롤러, ROS2 서비스",
)
parser.add_argument("--doosan_host", default="127.0.0.1", help="--doosan_controller existing의 컨트롤러 IP")
parser.add_argument("--doosan_port", type=int, default=12345, help="--doosan_controller existing의 컨트롤러 TCP 포트")
parser.add_argument("--doosan_namespace", default="dsr01", help="Doosan IK ROS2 서비스 네임스페이스")
add_launcher_args(parser)
args = parser.parse_args()

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402
from isaaclab_physx.physics import PhysxCfg  # noqa: E402

PROJECT_ROOT = Path(__file__).resolve().parents[1]
H2017_USD = DOOSAN_TELEOP_ASSETS_DIR / "robot/h2017.usd"
WAREHOUSE_ASSETS = DOOSAN_TELEOP_ASSETS_DIR / "warehouse"
WAREHOUSE_USD = WAREHOUSE_ASSETS / "warehouse_initial.usdc"
WAREHOUSE_GRAVITY_MODEL = WAREHOUSE_ASSETS / "robot_control.py"
WAREHOUSE_URDF = WAREHOUSE_ASSETS / "h2017.urdf"
ROBOT_PRIM = "/World/H2017"
WAREHOUSE_ROBOT_PRIM = "/World/Stations/H1/Robot"
FRONT_CAMERA_PRIM = "/World/H2017FrontCamera"
FRONT_CAMERA_EYE = (2.8, 0.0, 1.55)
FRONT_CAMERA_TARGET = (0.0, 0.0, 0.95)
WAREHOUSE_CAMERA_EYE = (0.95, 1.8, 1.55)
WAREHOUSE_CAMERA_TARGET = (2.35, 1.8, 0.95)
JOINT_NAMES = [f"joint_{i}" for i in range(1, 7)]
JOINT_MAX_VELOCITIES = np.array([1.7453, 1.3963, 1.7453, 3.1416, 3.1416, 3.927])
CLOUDXR_DUAL_SIGNAL_PORT = 49101
CLOUDXR_DUAL_MEDIA_PORT = 47998
PC_WEBRTC_DUAL_MEDIA_PORT = 48020


def _gf_pose(matrix):
    from doosan_teleop.teleop.relative_pose import Pose

    position = np.array(matrix.ExtractTranslation(), dtype=float)
    quat = matrix.ExtractRotationQuat()
    xyzw = [*quat.GetImaginary(), quat.GetReal()]
    return Pose(position, Rotation.from_quat(xyzw))


def _right_controller_pose(xr_core):
    from omni.kit.xr.core import XRPoseValidityFlags

    from doosan_teleop.teleop.relative_pose import Pose

    if not xr_core.is_xr_display_enabled():
        return None, 0.0
    device = xr_core.get_input_device("/user/hand/right")
    if device is None or not device.has_input_gesture("trigger", "value"):
        return None, 0.0
    desc = device.get_virtual_world_pose_desc("")
    flags = XRPoseValidityFlags.POSITION_VALID | XRPoseValidityFlags.ORIENTATION_VALID
    if desc is None or desc.validity_flags & flags != flags:
        return None, 0.0
    matrix = device.get_virtual_world_pose()
    pose = _gf_pose(matrix)
    return Pose(pose.position, pose.rotation), float(device.get_input_gesture_value("trigger", "value"))


def _right_a_pressed(xr_core) -> bool | None:
    """Return None until the Quest right controller exposes its A button."""
    if not xr_core.is_xr_display_enabled():
        return None
    device = xr_core.get_input_device("/user/hand/right")
    if device is None or not device.has_input_gesture("a", "click"):
        return None
    return float(device.get_input_gesture_value("a", "click")) >= 0.5


def _right_squeeze_value(xr_core) -> float:
    """OpenXR calls the Quest grip button `squeeze`; missing input means released."""
    if not xr_core.is_xr_display_enabled():
        return 0.0
    device = xr_core.get_input_device("/user/hand/right")
    if device is None or not device.has_input_gesture("squeeze", "value"):
        return 0.0
    return float(device.get_input_gesture_value("squeeze", "value"))


def _warehouse_gravity_model():
    spec = importlib.util.spec_from_file_location("warehouse_robot_control", WAREHOUSE_GRAVITY_MODEL)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"창고 중력 보정 코드를 읽을 수 없습니다: {WAREHOUSE_GRAVITY_MODEL}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.CalibratedGravity()


def _robot_poses(robot, base_id, tool_id):
    from doosan_teleop.teleop.relative_pose import Pose

    poses = robot.data.body_pose_w.torch[0].cpu().numpy()
    # CPU simulation exposes a zero-copy view updated in place each step.
    # Anchors and queued goals must hold independent pose snapshots.
    tcp = Pose(poses[tool_id, :3].copy(), Rotation.from_quat(poses[tool_id, 3:]))
    base = Pose(poses[base_id, :3].copy(), Rotation.from_quat(poses[base_id, 3:]))
    return tcp, base


def main() -> None:
    if args.warehouse:
        if not WAREHOUSE_USD.is_file():
            raise FileNotFoundError(f"창고 초기 USD 파일이 없습니다: {WAREHOUSE_USD}")
        if not WAREHOUSE_GRAVITY_MODEL.is_file():
            raise FileNotFoundError(f"창고 중력 보정 소스가 없습니다: {WAREHOUSE_GRAVITY_MODEL}")
        if not WAREHOUSE_URDF.is_file():
            raise FileNotFoundError(f"창고 H2017 URDF 파일이 없습니다: {WAREHOUSE_URDF}")
    elif not H2017_USD.is_file():
        raise FileNotFoundError(f"H2017 USD 파일이 없습니다: {H2017_USD}")
    if args.steps < 0:
        parser.error("--steps는 0 이상의 정수여야 합니다")
    if not np.isfinite(args.scale) or args.scale <= 0:
        parser.error("--scale은 0보다 큰 유한한 숫자여야 합니다")
    if not np.isfinite(args.joint_speed_scale) or not 0 < args.joint_speed_scale <= 1:
        parser.error("--joint_speed_scale은 0 초과 1 이하의 유한한 숫자여야 합니다")
    if args.teleop and not args.xr:
        parser.error("--teleop에는 --xr이 필요합니다")
    if args.diagnose_latency and not args.teleop:
        parser.error("--diagnose_latency에는 --teleop이 필요합니다")
    if args.render_interval is not None and args.render_interval < 1:
        parser.error("--render_interval은 1 이상의 정수여야 합니다")
    if not args.doosan_namespace.replace("_", "").isalnum():
        parser.error("--doosan_namespace는 영문자, 숫자, 밑줄만 사용하세요")
    if args.teleop and args.doosan_controller == "ros" and not (PROJECT_ROOT / ".ros2/install/setup.bash").is_file():
        parser.error("Doosan ROS2 메시지가 없습니다. README의 colcon 빌드 명령을 먼저 실행하세요")
    if args.teleop and args.doosan_controller != "ros" and not (PROJECT_ROOT / ".ros2/sdk/libdoosan_ik.so").is_file():
        parser.error("Doosan SDK가 없습니다. bash scripts/build_doosan_sdk.sh를 먼저 실행하세요")
    if not 1 <= args.doosan_port <= 65535:
        parser.error("--doosan_port는 1~65535여야 합니다")
    livestream_mode = args.livestream if args.livestream >= 0 else int(os.environ.get("LIVESTREAM", "0"))
    if args.xr and livestream_mode > 0:
        # CloudXR's StreamSDK binds UDP 47998 during WebRTC setup even when its
        # media-port is configured differently. Give Kit a separate media port.
        kit_media_port = (
            f"--/exts/omni.kit.livestream.app/primaryStream/streamPort={PC_WEBRTC_DUAL_MEDIA_PORT}"
        )
        args.kit_args = f"{args.kit_args or ''} {kit_media_port}".strip()
    render_interval = args.render_interval or (8 if args.warehouse else 1)
    sim_cfg = SimulationCfg(
        dt=1.0 / (240.0 if args.warehouse else 60.0),
        render_interval=render_interval,
        device="cpu" if args.warehouse else args.device,
        physics=PhysxCfg(),
    )
    with launch_simulation(sim_cfg, args), ExitStack() as stage_scope:
        import carb.settings
        import omni.kit.app
        import omni.usd
        import torch
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

        from isaaclab.actuators import ImplicitActuatorCfg
        from isaaclab.assets.articulation import Articulation, ArticulationCfg
        from isaaclab_physx.sim.schemas import PhysxRigidBodyCfg

        robot_prim = WAREHOUSE_ROBOT_PRIM if args.warehouse else ROBOT_PRIM
        camera_eye = WAREHOUSE_CAMERA_EYE if args.warehouse else FRONT_CAMERA_EYE
        camera_target = WAREHOUSE_CAMERA_TARGET if args.warehouse else FRONT_CAMERA_TARGET
        if args.warehouse:
            context = omni.usd.get_context()
            if not context.open_stage(str(WAREHOUSE_USD)):
                raise RuntimeError(f"창고 USD를 열지 못했습니다: {WAREHOUSE_USD}")
            stage_scope.enter_context(sim_utils.use_stage(context.get_stage()))
            sim = SimulationContext(sim_cfg)
            scene = sim.stage.GetPrimAtPath(sim.cfg.physics_prim_path)
            PhysxSchema.PhysxSceneAPI.Apply(scene).CreateCollisionSystemAttr("SAT")
            omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
                "isaacsim.robot.surface_gripper", True
            )
            robot_cfg = ArticulationCfg(
                prim_path=robot_prim,
                actuators={
                    "shoulder": ImplicitActuatorCfg(
                        joint_names_expr=JOINT_NAMES[:3], joint_effort_limit=372.0, stiffness=80000.0, damping=5000.0
                    ),
                    "wrist_1": ImplicitActuatorCfg(
                        joint_names_expr=["joint_4"], joint_effort_limit=163.0, stiffness=80000.0, damping=5000.0
                    ),
                    "wrist_2": ImplicitActuatorCfg(
                        joint_names_expr=["joint_5"], joint_effort_limit=96.0, stiffness=80000.0, damping=5000.0
                    ),
                    "wrist_3": ImplicitActuatorCfg(
                        joint_names_expr=["joint_6"], joint_effort_limit=50.0, stiffness=80000.0, damping=5000.0
                    ),
                },
            )
        else:
            sim = SimulationContext(sim_cfg)
            ground = sim_utils.GroundPlaneCfg(color=(0.10, 0.12, 0.14))
            ground.func("/World/Ground", ground)
            light = sim_utils.DomeLightCfg(intensity=2500.0, color=(0.75, 0.75, 0.75))
            light.func("/World/Light", light)
            robot_cfg = ArticulationCfg(
                prim_path=robot_prim,
                spawn=sim_utils.UsdFileCfg(
                    usd_path=str(H2017_USD),
                    rigid_props=PhysxRigidBodyCfg(disable_gravity=True),
                ),
                init_state=ArticulationCfg.InitialStateCfg(
                    joint_pos={
                        "joint_1": 0.2,
                        "joint_2": -0.8,
                        "joint_3": 1.3,
                        "joint_4": 0.4,
                        "joint_5": 0.9,
                        "joint_6": -0.3,
                    },
                ),
                actuators={
                    "shoulder": ImplicitActuatorCfg(
                        joint_names_expr=JOINT_NAMES[:3], joint_effort_limit=372.0, stiffness=1000.0, damping=80.0
                    ),
                    "wrist_1": ImplicitActuatorCfg(
                        joint_names_expr=["joint_4"], joint_effort_limit=163.0, stiffness=500.0, damping=40.0
                    ),
                    "wrist_2": ImplicitActuatorCfg(
                        joint_names_expr=["joint_5"], joint_effort_limit=96.0, stiffness=350.0, damping=25.0
                    ),
                    "wrist_3": ImplicitActuatorCfg(
                        joint_names_expr=["joint_6"], joint_effort_limit=50.0, stiffness=200.0, damping=20.0
                    ),
                },
            )
        sim.set_camera_view(camera_eye, camera_target)
        robot = Articulation(robot_cfg)

        # A real USD camera keeps the front view fixed for the Kit/WebRTC viewport.
        camera = UsdGeom.Camera.Define(sim.stage, FRONT_CAMERA_PRIM)
        camera.CreateFocalLengthAttr(24.0)
        camera.CreateHorizontalApertureAttr(36.0)
        camera.CreateVerticalApertureAttr(20.25)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
        camera_to_world = (
            Gf.Matrix4d()
            .SetLookAt(Gf.Vec3d(*camera_eye), Gf.Vec3d(*camera_target), Gf.Vec3d(0.0, 0.0, 1.0))
            .GetInverse()
        )
        UsdGeom.Xformable(camera.GetPrim()).AddTransformOp().Set(camera_to_world)

        articulation_root_path = f"{robot_prim}/root_joint" if args.warehouse else f"{robot_prim}/h2017/root_joint"
        articulation_root = sim.stage.GetPrimAtPath(articulation_root_path)
        if not articulation_root.HasAPI(UsdPhysics.ArticulationRootAPI):
            raise RuntimeError("H2017 articulation root를 찾지 못했습니다")

        xr_anchor = None
        if args.warehouse and args.xr:
            xr_anchor = UsdGeom.Xform.Define(sim.stage, "/World/XRAnchor")
            UsdGeom.Xformable(xr_anchor.GetPrim()).AddTransformOp().Set(camera_to_world)
            carb.settings.get_settings().set_string("/persistent/xr/anchorMode", "custom anchor")
            carb.settings.get_settings().set_string("/xrstage/customAnchor", "/World/XRAnchor")

        with ExitStack() as cleanup:
            ik_client = None
            clutch = None
            xr_core = None
            tool_offset = None
            target_marker_translate = None
            target_marker_position = None
            if args.xr:
                from isaaclab_teleop import CLOUDXR_JS_ENV, cloudxr_eula_accepted
                from isaacteleop.cloudxr import CloudXRLauncher

                dual_stream = livestream_mode > 0
                if dual_stream:
                    from doosan_teleop.teleop.cloudxr_proxy import CloudXrWssProxy

                    os.environ["NV_CXR_SERVER_PORT"] = str(CLOUDXR_DUAL_SIGNAL_PORT)
                    os.environ["NV_CXR_MEDIA_PORT"] = str(CLOUDXR_DUAL_MEDIA_PORT)
                cleanup.enter_context(
                    CloudXRLauncher(
                        install_dir=str(Path.home() / ".cloudxr"),
                        env_config=CLOUDXR_JS_ENV,
                        accept_eula=cloudxr_eula_accepted(),
                        start_wss_proxy=not dual_stream,
                    )
                )
                if dual_stream:
                    cleanup.enter_context(
                        CloudXrWssProxy(
                            backend_port=CLOUDXR_DUAL_SIGNAL_PORT,
                            backend_host=os.environ.get("NV_CXR_ENDPOINT_IP") or "localhost",
                        )
                    )
                    print(
                        f"[INFO] 동시 스트리밍: Isaac Sim WebRTC 49100/tcp·{PC_WEBRTC_DUAL_MEDIA_PORT}/udp; "
                        f"CloudXR {CLOUDXR_DUAL_SIGNAL_PORT}/tcp·{CLOUDXR_DUAL_MEDIA_PORT}/udp; "
                        "Quest WSS 48322/tcp",
                        flush=True,
                    )
                print("[INFO] Quest 3 CloudXR 런타임 시작 완료", flush=True)
                print(
                    "[INFO] Quest 3 브라우저 클라이언트: "
                    "https://nvidia.github.io/IsaacTeleop/client/release-1.4.x/",
                    flush=True,
                )
                print("[INFO] Isaac Sim WebRTC Streaming Client 앱은 CloudXR에 연결하지 마세요", flush=True)

                # The headless XR profile enables AR only after the Kit extensions are loaded.
                if sim.get_setting("/isaaclab/xr/auto_start"):
                    carb.settings.get_settings().set("/xr/profile/ar/enabled", True)

            sim.reset()
            if "kit" in (args.visualizer or []) or livestream_mode > 0:
                from omni.kit.viewport.utility import get_active_viewport

                viewport = get_active_viewport()
                if viewport is None:
                    raise RuntimeError("Kit viewport를 찾지 못해 정면 카메라를 표시할 수 없습니다")
                viewport.set_active_camera(FRONT_CAMERA_PRIM)
                print(f"[INFO] PC/Kit 정면 카메라: {FRONT_CAMERA_PRIM}", flush=True)
            gravity_model = None
            gripper = None
            if args.warehouse:
                from isaacsim.robot.surface_gripper import GripperView

                gravity_model = _warehouse_gravity_model()
                gripper = GripperView(paths=f"{robot_prim}/SurfaceGripper")
                robot.update(sim.get_physics_dt())
            else:
                # The standalone USD needs its nonsingular initial joint state applied explicitly.
                start_joint_pos = robot.data.default_joint_pos.torch.clone()
                start_joint_vel = robot.data.default_joint_vel.torch.clone()
                robot.write_joint_state_to_sim(start_joint_pos, start_joint_vel)
                robot.set_joint_position_target(start_joint_pos)
                robot.write_data_to_sim()
                robot.reset()
                sim.step()
                robot.update(sim.get_physics_dt())
            joint_ids, found = robot.find_joints(JOINT_NAMES, preserve_order=True)
            if found != JOINT_NAMES:
                raise RuntimeError(f"H2017 관절 매핑 오류: {found}")
            joint_limits = np.asarray(robot.data.joint_pos_limits.torch[0, joint_ids].cpu(), dtype=float)
            if joint_limits.shape != (6, 2) or not np.all(np.isfinite(joint_limits)):
                raise RuntimeError(f"H2017 관절 범위를 읽을 수 없습니다: {joint_limits}")
            print(f"[INFO] H2017 관절 범위(deg): {np.rad2deg(joint_limits).round(1).tolist()}", flush=True)
            if args.warehouse:
                initial = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float)
                assert gravity_model is not None
                drive_initial = gravity_model.drive_target(initial)
                robot.actuators.target_command.set_position_index(
                    value=torch.tensor(drive_initial[None, :], device=sim.device, dtype=torch.float32),
                    joint_ids=joint_ids,
                )
                robot.write_data_to_sim()
                sim.step()
                robot.update(sim.get_physics_dt())
            base_ids, base_found = robot.find_bodies("base_link")
            tool_ids, tool_found = robot.find_bodies("tool0")
            if base_found != ["base_link"] or tool_found != ["tool0"]:
                raise RuntimeError("H2017 base_link/tool0 물리 링크를 찾지 못했습니다")
            print(f"[INFO] H2017 joints: {robot.joint_names}; bodies: {robot.body_names}", flush=True)
            print(
                f"[INFO] H2017 초기 관절각(deg): "
                f"{np.rad2deg(robot.data.joint_pos.torch[0, joint_ids].cpu().numpy()).round(1).tolist()}",
                flush=True,
            )
            if args.teleop:
                from omni.kit.xr.core import XRCore

                from doosan_teleop.teleop.doosan_ik_client import DoosanIkClient
                from doosan_teleop.teleop.relative_pose import (
                    RelativePoseClutch,
                    compose,
                    from_doosan_posx,
                    in_base_frame,
                    inverse,
                )

                if args.doosan_controller == "virtual":
                    from doosan_teleop.teleop.virtual_controller import VirtualDoosanController

                    controller_instance = cleanup.enter_context(VirtualDoosanController())
                    print(
                        f"[INFO] 현재 사용자 전용 Doosan H2017 가상 컨트롤러: 127.0.0.1:{controller_instance.port}",
                        flush=True,
                    )
                    ik_client = DoosanIkClient(
                        PROJECT_ROOT, sdk_host="127.0.0.1", sdk_port=controller_instance.port, sdk_virtual=True
                    )
                elif args.doosan_controller == "existing":
                    ik_client = DoosanIkClient(PROJECT_ROOT, sdk_host=args.doosan_host, sdk_port=args.doosan_port)
                else:
                    ik_client = DoosanIkClient(PROJECT_ROOT, args.doosan_namespace)
                cleanup.callback(ik_client.close)
                ik_client.await_ready()
                xr_core = XRCore.get_singleton()
                if xr_anchor is not None:
                    anchor_layer = xr_anchor.GetPrim().GetPrimStack()[0].layer.identifier
                    xr_core.set_world_transform_matrix("/World/XRAnchor", camera_to_world, anchor_layer)
                    print(f"[INFO] XR 시작 시점: H1 앞 {WAREHOUSE_CAMERA_EYE}", flush=True)
                clutch = RelativePoseClutch(scale=args.scale)
                tcp_start, base_start = _robot_poses(robot, base_ids[0], tool_ids[0])
                cup_lock = None
                if args.warehouse:
                    from doosan_teleop.teleop.horizontal_cup import HorizontalCupLock

                    cup_ids, cup_found = robot.find_bodies("link_6")
                    if cup_found != ["link_6"]:
                        raise RuntimeError("H1 흡착컵 기준인 link_6 물리 링크를 찾지 못했습니다")
                    cup_quat = robot.data.body_pose_w.torch[0, cup_ids[0], 3:].cpu().numpy()
                    cup_rotation = Rotation.from_quat(cup_quat)
                    tool_to_cup = tcp_start.rotation.inv() * cup_rotation
                    cup_normal_sign = cup_rotation.apply([0.0, 0.0, 1.0])[2]
                    cup_lock = HorizontalCupLock(tool_to_cup, cup_normal_sign)
                joint_start = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float)
                doosan_tcp_start = from_doosan_posx(ik_client.get_fk(np.rad2deg(joint_start).tolist()))
                tool_offset = compose(inverse(doosan_tcp_start), in_base_frame(tcp_start, base_start))
                # The sphere marks the requested USD tool0 position, including unreachable goals.
                # It has no rigid body or collider and does not affect the gripper or robot.
                target_marker = UsdGeom.Sphere.Define(sim.stage, "/World/TeleopTarget")
                target_marker.CreateRadiusAttr(0.01)
                target_marker.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.15, 0.05)])
                target_marker_translate = target_marker.AddTranslateOp()
                target_marker_position = tcp_start.position.copy()
                target_marker_translate.Set(Gf.Vec3d(*(float(value) for value in target_marker_position)))
                print(
                    f"[INFO] Doosan IK 연결 완료. 오른쪽 트리거를 누르면 상대 pose 조작을 시작합니다. "
                    f"컨트롤러 위치·회전 배율: {args.scale:g}x",
                    flush=True,
                )
                print("[INFO] 붉은 작은 구: XR이 요청한 tool0 목표 위치 (반지름 1 cm)", flush=True)
                if cup_lock is not None:
                    print(
                        "[INFO] 트리거와 오른손 그립을 함께 누르면 흡착컵 수평 유지; "
                        "월드 X·Y와 yaw를 고정하고 Z 이동만 적용",
                        flush=True,
                    )

            button_toggle = None
            cup_joints = None
            grasp_state = None
            if args.warehouse and args.teleop:
                from isaacsim.robot.surface_gripper.bindings._surface_gripper import GripperStatus
                from usd.schema.isaac import robot_schema

                from doosan_teleop.teleop.button_toggle import ButtonToggle
                from doosan_teleop.teleop.suction_cups import GraspRetryState, attached_cup_indices

                button_toggle = ButtonToggle()
                assert gripper is not None
                gripper_prim = sim.stage.GetPrimAtPath(f"{robot_prim}/SurfaceGripper")
                cup_paths = gripper_prim.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).GetTargets()
                if len(cup_paths) != 6:
                    raise RuntimeError(f"H1 흡착 접촉점은 6개여야 합니다: {len(cup_paths)}개")
                cup_joints = [UsdPhysics.Joint(sim.stage.GetPrimAtPath(path)) for path in cup_paths]
                if not all(joint for joint in cup_joints):
                    raise RuntimeError("H1 흡착 접촉점의 물리 joint를 찾지 못했습니다")
                # Isaac Sim normally keeps attachment changes only in native memory.
                # Writeback exposes each joint's body1 target for a six-cup count.
                if not gripper.surface_gripper_interface.set_write_to_usd(True):
                    raise RuntimeError("SurfaceGripper의 컵별 USD 상태 기록을 켜지 못했습니다")
                retry_seconds = float(gripper.get_surface_gripper_properties()[3][0])
                grasp_state = GraspRetryState(max(1, int(np.ceil(retry_seconds / sim.get_physics_dt()))))
                print(
                    "[INFO] 오른손 A 버튼: 실패 시 자동 Open 후 다음 누름으로 재시도, 성공 시 다음 누름으로 해제",
                    flush=True,
                )
            last_gripper_readout = None
            target = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float).copy()
            desired = target.copy()
            request_epoch = 0
            pending_epoch = -1
            previous_pressed = False
            queued_goal = None
            last_error = ""
            diag_since = time.perf_counter()
            diag_steps = 0
            diag_step_ms = deque(maxlen=300)
            diag_physics_ms = deque(maxlen=300)
            diag_render_ms = deque(maxlen=300)
            diag_ik_ms = deque(maxlen=300)
            diag_provider_ms = deque(maxlen=300)
            diag_xr_read_ms = deque(maxlen=300)
            diag_xr_valid = 0
            diag_last_hand = None
            diag_last_tcp = None
            diag_last_goal = None
            diag_hand_path_m = 0.0
            diag_hand_rotation_deg = 0.0
            diag_tcp_path_m = 0.0
            diag_goal_path_m = 0.0
            diag_goal_rotation_deg = 0.0
            diag_goal_updates = 0
            diag_max_ik_change_deg = 0.0
            diag_pending_at = {}
            diag_ik_accepted = 0
            diag_ik_rejected = 0
            joint_velocities = JOINT_MAX_VELOCITIES * args.joint_speed_scale
            if args.diagnose_latency:
                print(
                    f"[DIAG] 관절 속도 상한(deg/s): {np.rad2deg(joint_velocities).round(1).tolist()} "
                    f"(모델 최대값의 {args.joint_speed_scale:.0%})",
                    flush=True,
                )
                print(f"[DIAG] 렌더 간격: 물리 {render_interval}스텝마다 1회", flush=True)
            asset_path = WAREHOUSE_USD if args.warehouse else H2017_USD
            print(f"[INFO] H2017 로드 완료: {robot_prim} ({asset_path})", flush=True)
            count = 0
            while sim.is_running() and (args.steps == 0 or count < args.steps):
                if args.teleop:
                    from doosan_teleop.teleop.relative_pose import (
                        compose,
                        doosan_posx,
                        in_base_frame,
                        inverse,
                        nearest_valid_joints,
                    )

                    assert (
                        clutch is not None and ik_client is not None and xr_core is not None and tool_offset is not None
                    )
                    xr_read_started = time.perf_counter() if args.diagnose_latency else 0.0
                    controller, trigger = _right_controller_pose(xr_core)
                    if button_toggle is not None:
                        assert gripper is not None and grasp_state is not None
                        a_pressed = _right_a_pressed(xr_core) if controller is not None else None
                        vacuum_command = button_toggle.update(a_pressed)
                        if vacuum_command is not None:
                            gripper.apply_gripper_action([1.0 if vacuum_command else -1.0])
                            grasp_state.command(vacuum_command, count)
                            last_gripper_readout = None
                            state = "켜기" if vacuum_command else "해제"
                            print(f"[INFO] A 버튼 흡착 명령: {state}", flush=True)
                    if args.diagnose_latency:
                        diag_xr_read_ms.append((time.perf_counter() - xr_read_started) * 1000.0)
                        diag_xr_valid += controller is not None
                    tcp, base = _robot_poses(robot, base_ids[0], tool_ids[0])
                    tcp_goal = clutch.update(controller, trigger, tcp)
                    if clutch.pressed != previous_pressed:
                        request_epoch += 1
                        last_error = ""
                        queued_goal = None
                        if clutch.pressed:
                            # Re-clutch at the EE's current pose, without following an old goal.
                            target = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float).copy()
                            desired = target.copy()
                            assert target_marker_translate is not None
                            target_marker_translate.Set(Gf.Vec3d(*(float(value) for value in tcp.position)))
                            target_marker_position = tcp.position.copy()
                            if args.diagnose_latency:
                                diag_last_goal = (tcp.position.copy(), tcp.rotation)
                        previous_pressed = clutch.pressed
                        state_message = "트리거 누름: 기준 pose 저장" if clutch.pressed else "트리거 해제: 목표 유지"
                        print(f"[INFO] {state_message}", flush=True)
                    if cup_lock is not None:
                        squeeze = _right_squeeze_value(xr_core) if controller is not None else 0.0
                        grip_held = squeeze > 0.45 if cup_lock.active else squeeze >= 0.65
                        if not clutch.pressed:
                            cup_lock.stop()
                        elif grip_held != cup_lock.active:
                            assert controller is not None
                            request_epoch += 1
                            last_error = ""
                            queued_goal = None
                            # A mode switch uses the actual robot pose as the new hand anchor.
                            target = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float).copy()
                            desired = target.copy()
                            clutch.reanchor(controller, tcp)
                            assert target_marker_translate is not None
                            target_marker_translate.Set(Gf.Vec3d(*(float(value) for value in tcp.position)))
                            target_marker_position = tcp.position.copy()
                            if args.diagnose_latency:
                                diag_last_goal = (tcp.position.copy(), tcp.rotation)
                            if grip_held:
                                tcp_goal = cup_lock.start(tcp)
                                print("[INFO] 그립 누름: 흡착컵 수평 유지, X·Y·yaw 고정, Z 이동만 적용", flush=True)
                            else:
                                cup_lock.stop()
                                tcp_goal = None
                                print("[INFO] 그립 해제: 자유 회전", flush=True)
                        elif cup_lock.active:
                            assert controller is not None
                            tcp_goal = cup_lock.constrain(tcp_goal)
                    if args.diagnose_latency:
                        if clutch.pressed and controller is not None:
                            if diag_last_hand is not None and diag_last_tcp is not None:
                                diag_hand_path_m += float(np.linalg.norm(controller.position - diag_last_hand[0]))
                                diag_hand_rotation_deg += float(
                                    np.rad2deg((controller.rotation * diag_last_hand[1].inv()).magnitude())
                                )
                                diag_tcp_path_m += float(np.linalg.norm(tcp.position - diag_last_tcp))
                            diag_last_hand = (controller.position.copy(), controller.rotation)
                            diag_last_tcp = tcp.position.copy()
                        else:
                            diag_last_hand = None
                            diag_last_tcp = None
                            diag_last_goal = None
                    for result in ik_client.poll():
                        if args.diagnose_latency and result.get("id") in diag_pending_at:
                            diag_ik_ms.append((time.perf_counter() - diag_pending_at.pop(result["id"])) * 1000.0)
                            if "provider_ms" in result:
                                diag_provider_ms.append(result["provider_ms"])
                        if result.get("type") == "ik" and pending_epoch == request_epoch and clutch.pressed:
                            actual = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float)
                            candidate = nearest_valid_joints(result["joint_deg"], actual, joint_limits)
                            if candidate is not None:
                                if args.diagnose_latency:
                                    diag_max_ik_change_deg = max(
                                        diag_max_ik_change_deg,
                                        float(np.rad2deg(np.max(np.abs(candidate - desired)))),
                                    )
                                desired = candidate
                                last_error = ""
                                diag_ik_accepted += 1
                            else:
                                diag_ik_rejected += 1
                                if last_error != "joint_limit":
                                    print(
                                        "[WARN] IK 결과가 관절 범위 또는 연속성 제한을 벗어남: "
                                        f"현재={np.rad2deg(actual).round(3).tolist()} deg, "
                                        f"IK={np.asarray(result['joint_deg']).round(3).tolist()} deg, "
                                        f"관절 범위={np.rad2deg(joint_limits).round(3).tolist()} deg "
                                        "(또는 현재 자세에서 45° 초과 점프)",
                                        flush=True,
                                    )
                                    last_error = "joint_limit"
                        elif result.get("type") == "error" and result.get("error") != last_error:
                            print(f"[WARN] Doosan IK: {result['error']}", flush=True)
                            last_error = result["error"]
                        elif result.get("type") == "fatal":
                            raise RuntimeError(result["error"])
                    if tcp_goal is not None:
                        if args.diagnose_latency:
                            diag_goal_updates += 1
                            if diag_last_goal is not None:
                                diag_goal_path_m += float(np.linalg.norm(tcp_goal.position - diag_last_goal[0]))
                                diag_goal_rotation_deg += float(
                                    np.rad2deg((tcp_goal.rotation * diag_last_goal[1].inv()).magnitude())
                                )
                            diag_last_goal = (tcp_goal.position.copy(), tcp_goal.rotation)
                        assert target_marker_translate is not None and target_marker_position is not None
                        if np.linalg.norm(tcp_goal.position - target_marker_position) >= 0.0001:
                            target_marker_translate.Set(Gf.Vec3d(*(float(value) for value in tcp_goal.position)))
                            target_marker_position = tcp_goal.position.copy()
                        queued_goal = tcp_goal
                    if queued_goal is not None and not ik_client.pending:
                        actual = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float)
                        sim_goal_base = in_base_frame(queued_goal, base)
                        vendor_goal_base = compose(sim_goal_base, inverse(tool_offset))
                        request_id = ik_client.submit(doosan_posx(vendor_goal_base), np.rad2deg(actual).tolist())
                        if args.diagnose_latency and request_id is not None:
                            diag_pending_at[request_id] = time.perf_counter()
                        if request_id is not None:
                            pending_epoch = request_epoch
                            queued_goal = None
                    max_step = joint_velocities * sim.get_physics_dt()
                    target += np.clip(desired - target, -max_step, max_step)
                if args.warehouse:
                    assert gravity_model is not None
                    drive_target = gravity_model.drive_target(target)
                    robot.actuators.target_command.set_position_index(
                        value=torch.tensor(drive_target[None, :], device=sim.device, dtype=torch.float32),
                        joint_ids=joint_ids,
                    )
                elif args.teleop:
                    robot.actuators.target_command.set_position_index(
                        value=torch.tensor(target[None, :], device=sim.device, dtype=torch.float32), joint_ids=joint_ids
                    )
                robot.write_data_to_sim()
                render_this_step = count % render_interval == 0
                step_started = time.perf_counter() if args.diagnose_latency else 0.0
                sim.step(render=render_this_step)
                step_ms = (time.perf_counter() - step_started) * 1000.0 if args.diagnose_latency else 0.0
                robot.update(sim.get_physics_dt())
                if button_toggle is not None and count % 24 == 0:
                    assert gripper is not None and cup_joints is not None and grasp_state is not None
                    status = GripperStatus(gripper.get_surface_gripper_status()[0])
                    gripped_objects = gripper.get_gripped_objects()[0]
                    attached_cups = attached_cup_indices(cup_joints, gripped_objects)
                    readout = (status, attached_cups, tuple(gripped_objects))
                    if readout != last_gripper_readout:
                        cup_numbers = [index + 1 for index in attached_cups]
                        count_text = (
                            "확인 불가/6"
                            if status == GripperStatus.Closed and not attached_cups
                            else f"{len(attached_cups)}/6"
                        )
                        print(
                            f"[INFO] 흡착 컵: {count_text} 부착 "
                            f"(컵 번호 {cup_numbers}, {status.name})",
                            flush=True,
                        )
                        if status == GripperStatus.Closed and not attached_cups:
                            print(
                                "[WARN] Closed 상태지만 컵별 joint 대상이 보이지 않습니다. 컵 수를 확인하세요.",
                                flush=True,
                            )
                        if grasp_state.requested and status == GripperStatus.Closing:
                            print("[INFO] 흡착 시도 중: 컵을 상자 상면에 접촉시키세요.", flush=True)
                        last_gripper_readout = readout
                    if grasp_state.observe(status.name, count):
                        gripper.apply_gripper_action([-1.0])
                        button_toggle.sync_open()
                        print("[INFO] 흡착 실패: 자동 Open. A를 놓고 다시 누르면 바로 재시도합니다.", flush=True)
                if args.diagnose_latency:
                    diag_step_ms.append(step_ms)
                    (diag_render_ms if render_this_step else diag_physics_ms).append(step_ms)
                    diag_steps += 1
                    elapsed = time.perf_counter() - diag_since
                    if elapsed >= 5.0:
                        actual = np.asarray(robot.data.joint_pos.torch[0, joint_ids].cpu(), dtype=float)
                        command_error = float(np.rad2deg(np.max(np.abs(target - actual))))
                        goal_error = float(np.rad2deg(np.max(np.abs(desired - actual))))
                        slew_error = float(np.rad2deg(np.max(np.abs(desired - target))))
                        realtime_factor = diag_steps * sim.get_physics_dt() / elapsed
                        ik_summary = (
                            f"{np.median(diag_ik_ms):.1f}ms (p95 {np.percentile(diag_ik_ms, 95):.1f}ms)"
                            if diag_ik_ms
                            else "요청 없음"
                        )
                        provider_summary = (
                            f"{np.median(diag_provider_ms):.1f}ms (p95 {np.percentile(diag_provider_ms, 95):.1f}ms)"
                            if diag_provider_ms
                            else "응답 없음"
                        )
                        render_summary = f"{np.median(diag_render_ms):.1f}ms" if diag_render_ms else "없음"
                        physics_summary = f"{np.median(diag_physics_ms):.1f}ms" if diag_physics_ms else "없음"
                        print(
                            f"[DIAG] loop={diag_steps / elapsed:.1f}Hz "
                            f"(실시간 배율 {realtime_factor:.2f}x), "
                            f"XR 읽기={np.median(diag_xr_read_ms):.2f}ms (유효 {diag_xr_valid}/{diag_steps}), "
                            f"sim.step={np.median(diag_step_ms):.1f}ms "
                            f"(p95 {np.percentile(diag_step_ms, 95):.1f}ms), "
                            f"물리 전용={physics_summary}, 렌더 스텝={render_summary}, "
                            f"IK 왕복={ik_summary}, Doosan 호출={provider_summary}, "
                            f"채택/거절={diag_ik_accepted}/{diag_ik_rejected} "
                            f"({diag_ik_accepted / elapsed:.1f}Hz), "
                            f"IK목표-속도제한 오차={slew_error:.1f}°, "
                            f"명령-실제 오차={command_error:.1f}°, IK목표-실제 오차={goal_error:.1f}°",
                            flush=True,
                        )
                        print(
                            f"[POSE] 최근 {elapsed:.1f}초 트리거 중 XR 손 경로={diag_hand_path_m * 100:.1f}cm/"
                            f"{diag_hand_rotation_deg:.1f}°, 목표 경로={diag_goal_path_m * 100:.1f}cm/"
                            f"{diag_goal_rotation_deg:.1f}° ({diag_goal_updates}회 갱신), "
                            f"실제 TCP 경로={diag_tcp_path_m * 100:.1f}cm, "
                            f"IK해 최대변화={diag_max_ik_change_deg:.1f}°",
                            flush=True,
                        )
                        diag_since = time.perf_counter()
                        diag_steps = 0
                        diag_step_ms.clear()
                        diag_physics_ms.clear()
                        diag_render_ms.clear()
                        diag_ik_ms.clear()
                        diag_provider_ms.clear()
                        diag_xr_read_ms.clear()
                        diag_xr_valid = 0
                        diag_hand_path_m = 0.0
                        diag_hand_rotation_deg = 0.0
                        diag_tcp_path_m = 0.0
                        diag_goal_path_m = 0.0
                        diag_goal_rotation_deg = 0.0
                        diag_goal_updates = 0
                        diag_max_ik_change_deg = 0.0
                        diag_ik_accepted = 0
                        diag_ik_rejected = 0
                count += 1
            print(f"[INFO] 시뮬레이션 종료: {count} steps", flush=True)


if __name__ == "__main__":
    main()
