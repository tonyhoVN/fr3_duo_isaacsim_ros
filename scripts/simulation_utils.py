"""Shared standalone Isaac Sim startup helpers."""

from __future__ import annotations

import os
import sys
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

def create_camera_graph(graph_path: str, camera_prim_path: str, topic_prefix: str) -> None:
    import omni.graph.core as og
    import usdrt.Sdf
    import isaacsim.core.experimental.utils.prim as prim_utils

    try:
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("CreateRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("RGBPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("DepthPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("CreateRenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(camera_prim_path)]),
                    ("CreateRenderProduct.inputs:width", 1280),
                    ("CreateRenderProduct.inputs:height", 720),
                    ("RGBPublish.inputs:topicName", f"{topic_prefix}/rgb"),
                    ("RGBPublish.inputs:type", "rgb"),
                    ("RGBPublish.inputs:resetSimulationTimeOnStop", True),
                    ("DepthPublish.inputs:topicName", f"{topic_prefix}/depth"),
                    ("DepthPublish.inputs:type", "depth"),
                    ("DepthPublish.inputs:resetSimulationTimeOnStop", True),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "CreateRenderProduct.inputs:execIn"),
                    ("CreateRenderProduct.outputs:execOut", "RGBPublish.inputs:execIn"),
                    ("CreateRenderProduct.outputs:execOut", "DepthPublish.inputs:execIn"),
                    ("CreateRenderProduct.outputs:renderProductPath", "RGBPublish.inputs:renderProductPath"),
                    ("CreateRenderProduct.outputs:renderProductPath", "DepthPublish.inputs:renderProductPath"),
                    ("Context.outputs:context", "RGBPublish.inputs:context"),
                    ("Context.outputs:context", "DepthPublish.inputs:context"),
                ],
            },
        )

        # Set camera tick rate
        camera_prim = prim_utils.get_prim_at_path(camera_prim_path)
        camera_prim.ApplyAPI("OmniSensorAPI")
        camera_prim.GetAttribute("omni:sensor:tickRate").Set(20)
    
    except Exception as e:
        print(e)


def create_ros_action_graph(articulation_root_path: str) -> None:
    """Create the ROS 2 action graph for joint state communication.

    Args:
        articulation_root_path: USD prim path for the active articulation root.
    """
    import omni.graph.core as og
    import usdrt.Sdf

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
                ],
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("PublishNameMapper.inputs:jointNames", "token[]"),
                    ("PublishNameMapper.outputs:jointNames", "token[]"),
                    ("JointNameMapper.inputs:jointNames", "token[]"),
                    ("JointNameMapper.outputs:jointNames", "token[]"),
                ],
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
                    ("JointNameMapper.outputs:execOut", "ArticulationController.inputs:execIn"),
                    ("JointNameMapper.outputs:jointNames", "ArticulationController.inputs:jointNames"),
                    (
                        "SubscribeJointState.outputs:positionCommand",
                        "ArticulationController.inputs:positionCommand",
                    ),
                    (
                        "SubscribeJointState.outputs:velocityCommand",
                        "ArticulationController.inputs:velocityCommand",
                    ),
                    ("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(articulation_root_path)]),
                    ("PublishNameMapper.inputs:script", publish_name_mapper_script),
                    ("JointNameMapper.inputs:script", joint_name_mapper_script),
                    ("ArticulationController.inputs:robotPath", articulation_root_path),
                    ("PublishJointState.inputs:topicName", RAW_JOINT_STATES_TOPIC),
                    ("SubscribeJointState.inputs:topicName", "isaac_joint_commands"),
                ],
            },
        )
    except Exception as e:
        print(e)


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


def build_ros2_interface() -> None:
    from env.config import EGOCENTRIC, LEFT_HANDEYE, RAIL_LINK, RIGHT_HANDEYE, DUAL_ARM_GEOMETRY

    create_camera_graph("/ROS_Camera_Egocentric", f"{EGOCENTRIC}/RGBDCameraEgocentric", "/egocentric")
    create_camera_graph("/ROS_Camera_LeftHandeye", f"{LEFT_HANDEYE}/RGBDCameraLeft", "/left_handeye")
    create_camera_graph("/ROS_Camera_RightHandeye", f"{RIGHT_HANDEYE}/RGBDCameraRight", "/right_handeye")

    create_clock_graph("/ROS_Clock")
    create_ros_action_graph(DUAL_ARM_GEOMETRY)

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