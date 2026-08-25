"""Shared standalone Isaac Sim startup helpers."""

from __future__ import annotations

import math
import os
import sys
import time
from collections import deque
from functools import lru_cache
from pathlib import Path


def bootstrap_repo_path(script_path: str | Path) -> None:
    repo_root = Path(script_path).resolve().parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))


def prefer_internal_ros_libraries() -> None:
    """Remove sourced ROS overlays so Isaac can load its bundled ROS libraries."""
    ros_markers = ("/opt/ros/", "/ros/", "site-packages/rclpy", "_rclpy_pybind11")
    for key in ("ROS_DISTRO", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH"):
        os.environ.pop(key, None)

    for key in ("PYTHONPATH", "LD_LIBRARY_PATH"):
        if key not in os.environ:
            continue
        os.environ[key] = os.pathsep.join(
            path
            for path in os.environ[key].split(os.pathsep)
            if not any(marker in path for marker in ros_markers)
        )
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")


def append_internal_ros_libs_from_isaacsim_path() -> None:
    configured_root = os.environ.get("ISAACSIM_PATH") or os.environ.get(
        "isaac_sim_package_path"
    )
    if configured_root:
        root = Path(configured_root)
    else:
        # Under isaacsim/python.sh this resolves from
        # <isaacsim>/kit/python/bin/python3 without requiring shell variables.
        executable = Path(sys.executable).resolve()
        root = executable.parents[3] if len(executable.parents) > 3 else Path()
    candidates = (
        root / "exts/isaacsim.ros2.core/humble/lib",
        root / "exts/isaacsim.ros2.bridge/humble/lib",
    )
    existing = [str(path) for path in candidates if path.exists()]
    current = os.environ.get("LD_LIBRARY_PATH")
    if current:
        existing.append(current)
    if existing:
        os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(existing)


def create_simulation_app(headless: bool):
    from isaacsim.simulation_app import SimulationApp

    return SimulationApp({"headless": headless})


class SimulationRateTracker:
    """Measure rendered FPS and simulation-time progress over a rolling window."""

    def __init__(self, window_seconds: float = 1.0) -> None:
        if window_seconds <= 0.0:
            raise ValueError("window_seconds must be positive")
        self._window_seconds = window_seconds
        self._samples: deque[tuple[float, float]] = deque()

    def sample(
        self, simulation_time: float, wall_time: float | None = None
    ) -> tuple[float, float] | None:
        """Record one rendered frame and return (FPS, real-time factor)."""
        now = time.perf_counter() if wall_time is None else wall_time
        if self._samples and (
            now <= self._samples[-1][0]
            or simulation_time < self._samples[-1][1]
        ):
            self._samples.clear()
        self._samples.append((now, simulation_time))

        # Keep enough samples to cover the requested averaging interval.
        cutoff = now - self._window_seconds
        while len(self._samples) > 2 and self._samples[1][0] <= cutoff:
            self._samples.popleft()
        if len(self._samples) < 2:
            return None

        wall_delta = now - self._samples[0][0]
        if wall_delta <= 0.0:
            return None
        simulation_delta = simulation_time - self._samples[0][1]
        fps = (len(self._samples) - 1) / wall_delta
        return fps, max(0.0, simulation_delta / wall_delta)


class ViewportStatsOverlay:
    """Display rendered FPS and real-time factor in the active viewport."""

    def __init__(self, enabled: bool = True) -> None:
        self._frame = None
        self._fps_label = None
        self._rtf_label = None
        self._tracker = SimulationRateTracker()
        self._last_text_update = 0.0
        if not enabled:
            return

        import omni.ui as ui
        from omni.kit.viewport.utility import get_active_viewport_window

        viewport_window = get_active_viewport_window()
        if viewport_window is None:
            print("[simulation_stats] Active viewport is unavailable")
            return

        self._frame = viewport_window.get_frame("dual_manipulation_simulation_stats")
        self._frame.visible = True
        with self._frame:
            with ui.Placer(offset_x=12, offset_y=52):
                with ui.ZStack(width=190, height=62):
                    ui.Rectangle(
                        style={
                            "background_color": 0xCC202020,
                            "border_color": 0xFF707070,
                            "border_width": 1,
                            "border_radius": 4,
                        }
                    )
                    with ui.VStack(spacing=2):
                        ui.Spacer(height=7)
                        self._fps_label = ui.Label(
                            "  FPS: measuring...",
                            height=20,
                            style={"color": 0xFFFFFFFF, "font_size": 15},
                        )
                        self._rtf_label = ui.Label(
                            "  Real-time factor: measuring...",
                            height=20,
                            style={"color": 0xFFFFFFFF, "font_size": 15},
                        )

    def update(self, simulation_time: float) -> None:
        """Sample one rendered frame and refresh the HUD at a low UI rate."""
        now = time.perf_counter()
        rates = self._tracker.sample(float(simulation_time), now)
        if (
            rates is None
            or self._fps_label is None
            or self._rtf_label is None
            or now - self._last_text_update < 0.2
        ):
            return
        fps, real_time_factor = rates
        self._fps_label.text = f"  FPS: {fps:6.1f}"
        self._rtf_label.text = f"  Real-time factor: {real_time_factor:5.2f}x"
        self._last_text_update = now

    def destroy(self) -> None:
        """Hide the overlay before the application shuts down."""
        if self._frame is not None:
            self._frame.visible = False
        self._frame = None
        self._fps_label = None
        self._rtf_label = None


def enable_ros2_bridge(simulation_app) -> None:
    import carb
    import isaacsim.core.experimental.utils.app as app_utils

    carb.settings.get_settings().set("/app/omni.graph.scriptnode/enable_opt_in", False)
    app_utils.enable_extension("omni.graph.scriptnode")
    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

def enable_collision_viewer(simulation_app) -> None:
    import carb
    import isaacsim.core.experimental.utils.app as app_utils
    app_utils.enable_extension("omni.physx.ui")
    settings = carb.settings.get_settings()
    settings.set_int(
        "/persistent/physics/visualizationDisplayColliders",
        1,
    )
    simulation_app.update()


def wait_for_stage_load(simulation_app) -> None:
    from isaacsim.core.utils.stage import is_stage_loading

    while is_stage_loading():
        simulation_app.update()

def enable_graph_ui(simulation_app):
    import isaacsim.core.experimental.utils.app as app_utils
    app_utils.enable_extension("omni.graph.window.action")
    app_utils.enable_extension("omni.graph.window.generic")
    app_utils.enable_extension("omni.graph.ui")
    simulation_app.update()


@lru_cache(maxsize=1)
def _load_camera_calibration() -> dict:
    """Load the shared D435i intrinsics and per-camera mount extrinsics."""
    import yaml

    calibration_path = Path(__file__).resolve().parents[1] / "env/urdf/camera.yaml"
    with calibration_path.open(encoding="utf-8") as stream:
        calibration = yaml.safe_load(stream)
    if not isinstance(calibration, dict):
        raise ValueError(f"Camera calibration must be a mapping: {calibration_path}")
    return calibration


def _configure_camera_from_yaml(camera_prim_path: str, topic_prefix: str) -> dict:
    """Apply YAML intrinsics to a camera and its configured pose to its parent."""
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom

    calibration = _load_camera_calibration()
    intrinsics = calibration["intrinsics"]
    camera_key = topic_prefix.strip("/")
    extrinsics = calibration["cameras"][camera_key]["extrinsics"]

    width, height = (int(value) for value in intrinsics["resolution"])
    fx, fy, cx, cy = (
        float(intrinsics[name]) for name in ("fx", "fy", "cx", "cy")
    )
    coefficients = [float(value) for value in intrinsics["distortion_coefficients"]]
    if width <= 0 or height <= 0 or fx <= 0.0 or fy <= 0.0:
        raise ValueError("camera.yaml resolution and focal lengths must be positive")
    if intrinsics.get("distortion_model") != "opencvPinhole":
        raise ValueError("camera.yaml distortion_model must be opencvPinhole")
    if len(coefficients) != 12:
        raise ValueError("camera.yaml distortion_coefficients must contain 12 values")

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Cannot configure cameras without an open USD stage")
    camera_prim = stage.GetPrimAtPath(camera_prim_path)
    if not camera_prim.IsValid() or not camera_prim.IsA(UsdGeom.Camera):
        raise ValueError(f"Invalid USD camera prim: {camera_prim_path}")

    frame_id = str(calibration["cameras"][camera_key]["frame_id"])
    # IsaacComputeTransformTree honors this attribute. It keeps the TF child
    # frame identical to the frame_id used by RGB, aligned depth, and CameraInfo.
    camera_prim.CreateAttribute(
        "isaac:nameOverride", Sdf.ValueTypeNames.String
    ).Set(frame_id)

    # Isaac Sim's ROS2CameraInfoHelper reads K and D from this modern schema.
    camera_prim.ApplyAPI("OmniLensDistortionOpenCvPinholeAPI")
    camera_prim.GetAttribute("omni:lensdistortion:model").Set("opencvPinhole")
    prefix = "omni:lensdistortion:opencvPinhole"
    camera_prim.GetAttribute(f"{prefix}:imageSize").Set(Gf.Vec2i(width, height))
    for name, value in (("fx", fx), ("fy", fy), ("cx", cx), ("cy", cy)):
        camera_prim.GetAttribute(f"{prefix}:{name}").Set(value)
    coefficient_names = (
        "k1", "k2", "p1", "p2", "k3", "k4",
        "k5", "k6", "s1", "s2", "s3", "s4",
    )
    for name, value in zip(coefficient_names, coefficients):
        camera_prim.GetAttribute(f"{prefix}:{name}").Set(value)

    # Keep the ordinary USD pinhole attributes consistent with the calibration.
    camera = UsdGeom.Camera(camera_prim)
    focal_length = 20.0
    camera.GetFocalLengthAttr().Set(focal_length)
    camera.GetHorizontalApertureAttr().Set(width * focal_length / fx)
    camera.GetVerticalApertureAttr().Set(height * focal_length / fy)

    mount_prim = camera_prim.GetParent()
    attachment_prim = mount_prim.GetParent()
    if not attachment_prim.IsValid():
        raise ValueError(f"Camera mount has no valid attachment parent: {mount_prim.GetPath()}")
    mount_xform = UsdGeom.Xformable(mount_prim)
    translation = Gf.Vec3d(*map(float, extrinsics["translation_xyz_m"]))
    rotation = Gf.Vec3f(*map(float, extrinsics["rotation_rpy_degrees"]))
    translate_op = next(
        (op for op in mount_xform.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate),
        None,
    )
    rotate_op = next(
        (op for op in mount_xform.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ),
        None,
    )
    if translate_op is None:
        translate_op = mount_xform.AddTranslateOp()
    if rotate_op is None:
        rotate_op = mount_xform.AddRotateXYZOp()
    translate_op.Set(translation)
    rotate_op.Set(rotation)

    return {
        "width": width,
        "height": height,
        "frame_id": frame_id,
        "parent_prim_path": str(attachment_prim.GetPath()),
    }


def create_camera_graph(graph_path: str, camera_prim_path: str, topic_prefix: str) -> None:
    import omni.graph.core as og
    import usdrt.Sdf
    import isaacsim.core.experimental.utils.prim as prim_utils

    camera_config = _configure_camera_from_yaml(camera_prim_path, topic_prefix)
    try:
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("CreateRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("ComputeCameraTF", "isaacsim.core.nodes.IsaacComputeTransformTree"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("RGBPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("DepthPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("CameraInfoPublish", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                    ("TFPublish", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("CreateRenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(camera_prim_path)]),
                    ("CreateRenderProduct.inputs:width", camera_config["width"]),
                    ("CreateRenderProduct.inputs:height", camera_config["height"]),
                    ("ComputeCameraTF.inputs:targetPrims", [usdrt.Sdf.Path(camera_prim_path)]),
                    (
                        "ComputeCameraTF.inputs:parentPrim",
                        [usdrt.Sdf.Path(camera_config["parent_prim_path"])],
                    ),
                    ("RGBPublish.inputs:topicName", f"{topic_prefix}/color/image_raw"),
                    ("RGBPublish.inputs:type", "rgb"),
                    ("RGBPublish.inputs:frameId", camera_config["frame_id"]),
                    ("RGBPublish.inputs:resetSimulationTimeOnStop", True),
                    (
                        "DepthPublish.inputs:topicName",
                        f"{topic_prefix}/aligned_depth_to_color/image_raw",
                    ),
                    ("DepthPublish.inputs:type", "depth"),
                    ("DepthPublish.inputs:frameId", camera_config["frame_id"]),
                    ("DepthPublish.inputs:resetSimulationTimeOnStop", True),
                    (
                        "CameraInfoPublish.inputs:topicName",
                        f"{topic_prefix}/color/camera_info",
                    ),
                    ("CameraInfoPublish.inputs:frameId", camera_config["frame_id"]),
                    ("CameraInfoPublish.inputs:resetSimulationTimeOnStop", True),
                    ("TFPublish.inputs:topicName", "/tf_static"),
                    ("TFPublish.inputs:staticPublisher", True),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "CreateRenderProduct.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "ComputeCameraTF.inputs:execIn"),
                    ("CreateRenderProduct.outputs:execOut", "RGBPublish.inputs:execIn"),
                    ("CreateRenderProduct.outputs:execOut", "DepthPublish.inputs:execIn"),
                    ("CreateRenderProduct.outputs:execOut", "CameraInfoPublish.inputs:execIn"),
                    ("CreateRenderProduct.outputs:renderProductPath", "RGBPublish.inputs:renderProductPath"),
                    ("CreateRenderProduct.outputs:renderProductPath", "DepthPublish.inputs:renderProductPath"),
                    ("CreateRenderProduct.outputs:renderProductPath", "CameraInfoPublish.inputs:renderProductPath"),
                    ("Context.outputs:context", "RGBPublish.inputs:context"),
                    ("Context.outputs:context", "DepthPublish.inputs:context"),
                    ("Context.outputs:context", "CameraInfoPublish.inputs:context"),
                    ("ComputeCameraTF.outputs:execOut", "TFPublish.inputs:execIn"),
                    ("ComputeCameraTF.outputs:parentFrames", "TFPublish.inputs:parentFrames"),
                    ("ComputeCameraTF.outputs:childFrames", "TFPublish.inputs:childFrames"),
                    ("ComputeCameraTF.outputs:translations", "TFPublish.inputs:translations"),
                    ("ComputeCameraTF.outputs:orientations", "TFPublish.inputs:orientations"),
                    ("ReadSimTime.outputs:simulationTime", "TFPublish.inputs:timeStamp"),
                    ("Context.outputs:context", "TFPublish.inputs:context"),
                ],
            },
        )

        # Set camera tick rate
        camera_prim = prim_utils.get_prim_at_path(camera_prim_path)
        camera_prim.ApplyAPI("OmniSensorAPI")
        camera_prim.GetAttribute("omni:sensor:tickRate").Set(20)
    
    except Exception as e:
        print(e)


def _prepare_mit_joint_drives(
    robot_root_path: str,
) -> dict[str, tuple[float, float, float | None]]:
    """Capture drive gains and disable native drives for effort-only MIT control."""
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Cannot configure MIT control without an open USD stage")

    gains: dict[str, tuple[float, float, float | None]] = {}
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith(robot_root_path + "/"):
            continue

        # Revolute and prismatic joints use different DriveAPI instance names.
        for drive_type in ("angular", "linear"):
            prefix = f"drive:{drive_type}:physics"
            stiffness = prim.GetAttribute(f"{prefix}:stiffness")
            damping = prim.GetAttribute(f"{prefix}:damping")
            if not stiffness.IsValid() or not damping.IsValid():
                continue

            kp = float(stiffness.Get() or 0.0)
            kd = float(damping.Get() or 0.0)
            max_force_attr = prim.GetAttribute(f"{prefix}:maxForce")
            max_force_raw = max_force_attr.Get() if max_force_attr.IsValid() else None
            max_force_value = float(max_force_raw) if max_force_raw is not None else math.inf
            max_force = max_force_value if math.isfinite(max_force_value) else None
            gains[prim.GetName()] = (kp, kd, max_force)

            # MIT torque is computed explicitly, so native PD gains must be off.
            stiffness.Set(0.0)
            damping.Set(0.0)
            break

    if not gains:
        raise RuntimeError(f"No driven joints found below {robot_root_path}")
    return gains


def _make_mit_controller_script(
    gains: dict[str, tuple[float, float, float | None]],
) -> str:
    """Build the ScriptNode program implementing fixed-gain MIT control."""
    template = """
GAINS = __GAINS__

def compute(db):
    names = [str(name) for name in db.inputs.jointNames]
    positions = list(db.inputs.positionCommand)
    velocities = list(db.inputs.velocityCommand)
    feedforward = list(db.inputs.effortCommand)

    # A valid MIT command supplies q_des, v_des, and torque_ff per joint.
    if not (len(names) == len(positions) == len(velocities) == len(feedforward)):
        db.outputs.jointNames = []
        db.outputs.effortCommand = []
        return

    measured = {
        str(name): (float(position), float(velocity))
        for name, position, velocity in zip(
            db.inputs.measuredJointNames,
            db.inputs.measuredPositions,
            db.inputs.measuredVelocities,
        )
    }
    output_names = []
    output_efforts = []
    for name, q_des, v_des, torque_ff in zip(
        names, positions, velocities, feedforward
    ):
        if name not in measured or name not in GAINS:
            continue
        q, velocity = measured[name]
        kp, kd, max_force = GAINS[name]
        torque = kp * (float(q_des) - q)
        torque += kd * (float(v_des) - velocity) + float(torque_ff)

        # Match the physical joint's configured effort/force limit.
        if max_force is not None:
            torque = max(-max_force, min(max_force, torque))
        output_names.append(name)
        output_efforts.append(torque)

    db.outputs.jointNames = output_names
    db.outputs.effortCommand = output_efforts
"""
    return template.replace("__GAINS__", repr(gains))


def create_ros_action_graph(
    articulation_root_path: str,
    control_mode: str = "pd",
    robot_root_path: str | None = None,
) -> None:
    """Create the ROS 2 action graph for joint state communication.

    Args:
        articulation_root_path: USD prim path for the active articulation root.
        control_mode: ``pd`` uses native position/velocity drives; ``mit``
            computes PD plus feed-forward torque and applies effort only.
        robot_root_path: Root used to discover joint drives in MIT mode.
    """
    import omni.graph.core as og
    import usdrt.Sdf
    from env.config import JOINT_CONTROL_MODES

    if control_mode not in JOINT_CONTROL_MODES:
        raise ValueError(
            f"Unknown joint control mode {control_mode!r}; expected {JOINT_CONTROL_MODES}"
        )
    if control_mode == "mit" and robot_root_path is None:
        raise ValueError("robot_root_path is required for MIT control")

    RAW_JOINT_STATES_TOPIC = "/isaac_joint_states"

    publish_name_mapper_script = """
def compute(db):
    counts = {}
    mapped_names = []
    for raw_name in db.inputs.jointNames:
        name = str(raw_name)
        if name == "base_slider_joint":
            mapped_names.append(name)
            continue

        if name.endswith("_0"):
            mapped_names.append(f"right_{name[:-2]}")
            continue

        if name.startswith("panda_"):
            count = counts.get(name, 0)
            counts[name] = count + 1
            prefix = "left" if count == 0 else "right"
            mapped_names.append(f"{prefix}_{name}")
            continue

        mapped_names.append(name)

    db.outputs.jointNames = mapped_names
"""

    joint_name_mapper_script = """
def compute(db):
    mapping = {
        "slider": "base_slider_joint",
        "base_slider": "base_slider_joint",
        "BaseSliderJoint": "base_slider_joint",
        "base_slider_joint": "base_slider_joint",
        "left_panda_joint1": "left_fr3_joint1",
        "left_panda_joint2": "left_fr3_joint2",
        "left_panda_joint3": "left_fr3_joint3",
        "left_panda_joint4": "left_fr3_joint4",
        "left_panda_joint5": "left_fr3_joint5",
        "left_panda_joint6": "left_fr3_joint6",
        "left_panda_joint7": "left_fr3_joint7",
        "left_panda_finger_joint1": "left_fr3_finger_joint1",
        "left_panda_finger_joint2": "left_fr3_finger_joint2",
        "right_panda_joint1": "right_fr3_joint1",
        "right_panda_joint2": "right_fr3_joint2",
        "right_panda_joint3": "right_fr3_joint3",
        "right_panda_joint4": "right_fr3_joint4",
        "right_panda_joint5": "right_fr3_joint5",
        "right_panda_joint6": "right_fr3_joint6",
        "right_panda_joint7": "right_fr3_joint7",
        "right_panda_finger_joint1": "right_fr3_finger_joint1",
        "right_panda_finger_joint2": "right_fr3_finger_joint2",
    }
    db.outputs.jointNames = [mapping.get(str(name), str(name)) for name in db.inputs.jointNames]
"""

    # Build the mode-specific command path while sharing ROS state publishing.
    controller_nodes = []
    controller_attributes = []
    controller_values = []
    if control_mode == "mit":
        mit_gains = _prepare_mit_joint_drives(robot_root_path)
        controller_nodes.append(("MITController", "omni.graph.scriptnode.ScriptNode"))
        controller_attributes.extend(
            [
                ("MITController.inputs:jointNames", "token[]"),
                ("MITController.inputs:positionCommand", "double[]"),
                ("MITController.inputs:velocityCommand", "double[]"),
                ("MITController.inputs:effortCommand", "double[]"),
                ("MITController.inputs:measuredJointNames", "token[]"),
                ("MITController.inputs:measuredPositions", "double[]"),
                ("MITController.inputs:measuredVelocities", "double[]"),
                ("MITController.outputs:jointNames", "token[]"),
                ("MITController.outputs:effortCommand", "double[]"),
            ]
        )
        controller_values.append(
            ("MITController.inputs:script", _make_mit_controller_script(mit_gains))
        )

    if control_mode == "pd":
        controller_connections = [
            ("JointNameMapper.outputs:execOut", "ArticulationController.inputs:execIn"),
            (
                "JointNameMapper.outputs:jointNames",
                "ArticulationController.inputs:jointNames",
            ),
            (
                "SubscribeJointState.outputs:positionCommand",
                "ArticulationController.inputs:positionCommand",
            ),
            (
                "SubscribeJointState.outputs:velocityCommand",
                "ArticulationController.inputs:velocityCommand",
            ),
        ]
    else:
        controller_connections = [
            ("PublishNameMapper.outputs:execOut", "MITController.inputs:execIn"),
            ("JointNameMapper.outputs:jointNames", "MITController.inputs:jointNames"),
            (
                "SubscribeJointState.outputs:positionCommand",
                "MITController.inputs:positionCommand",
            ),
            (
                "SubscribeJointState.outputs:velocityCommand",
                "MITController.inputs:velocityCommand",
            ),
            (
                "SubscribeJointState.outputs:effortCommand",
                "MITController.inputs:effortCommand",
            ),
            (
                "PublishNameMapper.outputs:jointNames",
                "MITController.inputs:measuredJointNames",
            ),
            (
                "ReadJointState.outputs:jointPositions",
                "MITController.inputs:measuredPositions",
            ),
            (
                "ReadJointState.outputs:jointVelocities",
                "MITController.inputs:measuredVelocities",
            ),
            ("MITController.outputs:execOut", "ArticulationController.inputs:execIn"),
            (
                "MITController.outputs:jointNames",
                "ArticulationController.inputs:jointNames",
            ),
            (
                "MITController.outputs:effortCommand",
                "ArticulationController.inputs:effortCommand",
            ),
        ]

    try:
        og.Controller.edit(
            {"graph_path": "/ROS_Control_DualArm", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("PublishNameMapper", "omni.graph.scriptnode.ScriptNode"),
                    ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                    ("JointNameMapper", "omni.graph.scriptnode.ScriptNode"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ] + controller_nodes,
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("PublishNameMapper.inputs:jointNames", "token[]"),
                    ("PublishNameMapper.outputs:jointNames", "token[]"),
                    ("JointNameMapper.inputs:jointNames", "token[]"),
                    ("JointNameMapper.outputs:jointNames", "token[]"),
                ] + controller_attributes,
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
                    ("ReadJointState.outputs:execOut", "PublishNameMapper.inputs:execIn"),
                    ("ReadJointState.outputs:jointNames", "PublishNameMapper.inputs:jointNames"),
                    ("PublishNameMapper.outputs:execOut", "PublishJointState.inputs:execIn"),
                    ("PublishNameMapper.outputs:jointNames", "PublishJointState.inputs:jointNames"),
                    ("ReadJointState.outputs:jointPositions", "PublishJointState.inputs:jointPositions"),
                    ("ReadJointState.outputs:jointVelocities", "PublishJointState.inputs:jointVelocities"),
                    ("ReadJointState.outputs:jointEfforts", "PublishJointState.inputs:jointEfforts"),
                    ("ReadJointState.outputs:jointDofTypes", "PublishJointState.inputs:jointDofTypes"),
                    ("ReadJointState.outputs:stageMetersPerUnit", "PublishJointState.inputs:stageMetersPerUnit"),
                    ("ReadJointState.outputs:sensorTime", "PublishJointState.inputs:sensorTime"),
                    ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                    ("Context.outputs:context", "PublishJointState.inputs:context"),
                    ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                    ("SubscribeJointState.outputs:execOut", "JointNameMapper.inputs:execIn"),
                    ("SubscribeJointState.outputs:jointNames", "JointNameMapper.inputs:jointNames"),
                ] + controller_connections,
                og.Controller.Keys.SET_VALUES: [
                    ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(articulation_root_path)]),
                    ("PublishNameMapper.inputs:script", publish_name_mapper_script),
                    ("JointNameMapper.inputs:script", joint_name_mapper_script),
                    ("ArticulationController.inputs:robotPath", articulation_root_path),
                    ("PublishJointState.inputs:topicName", RAW_JOINT_STATES_TOPIC),
                    ("SubscribeJointState.inputs:topicName", "isaac_joint_commands"),
                ] + controller_values,
            },
        )
    except Exception as error:
        raise RuntimeError(
            f"Failed to create ROS joint graph in {control_mode!r} mode"
        ) from error


def create_clock_graph(graph_path: str) -> None:
    import omni.graph.core as og

    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("Context.outputs:context", "PublishClock.inputs:context"),
            ],
        },
    )


def build_ros2_interface(control_mode: str = "pd") -> None:
    from env.config import (
        DUAL_ARM,
        DUAL_ARM_GEOMETRY,
        EGOCENTRIC,
        LEFT_HANDEYE,
        RIGHT_HANDEYE,
    )

    create_camera_graph("/ROS_Camera_Egocentric", f"{EGOCENTRIC}/RGBDCameraEgocentric", "/egocentric")
    create_camera_graph("/ROS_Camera_LeftHandeye", f"{LEFT_HANDEYE}/RGBDCameraLeft", "/left_handeye")
    create_camera_graph("/ROS_Camera_RightHandeye", f"{RIGHT_HANDEYE}/RGBDCameraRight", "/right_handeye")

    create_clock_graph("/ROS_Clock")
    create_ros_action_graph(DUAL_ARM_GEOMETRY, control_mode, DUAL_ARM)

    # _create_control_graph(
    #     "/ROS_Control_LeftFranka",
    #     LEFT_FRANKA,
    #     "/left_franka/joint_states",
    #     "/left_franka/joint_command",
    # )
    # _create_control_graph(
    #     "/ROS_Control_RightFranka",
    #     RIGHT_FRANKA,
    #     "/right_franka/joint_states",
    #     "/right_franka/joint_command",
    # )
    # _create_control_graph(
    #     "/ROS_Control_SlidingJoint",
    #     RAIL_LINK,
    #     "/sliding_joint/joint_states",
    #     "/sliding_joint/joint_command",
    # )
