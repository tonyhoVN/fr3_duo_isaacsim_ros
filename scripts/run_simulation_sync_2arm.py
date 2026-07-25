from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path


def _bootstrap_repo_path() -> None:
    if __package__ in {None, ""}:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def _prefer_internal_ros_libraries() -> None:
    """Strip sourced system ROS overlays so Isaac Sim can load its bundled ROS libs.

    Isaac Sim's ROS bridge decides whether to use system ROS or its internal
    libraries based on the active environment. If a shell has `/opt/ros/...`
    sourced, standalone scripts can end up importing the wrong `rclpy` build.
    """
    ros_path_markers = ("/opt/ros/", "/ros/", "site-packages/rclpy", "_rclpy_pybind11")

    for key in ("ROS_DISTRO", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH"):
        os.environ.pop(key, None)

    if "PYTHONPATH" in os.environ:
        py_paths = [
            path
            for path in os.environ["PYTHONPATH"].split(os.pathsep)
            if not any(marker in path for marker in ros_path_markers)
        ]
        os.environ["PYTHONPATH"] = os.pathsep.join(py_paths)

    if "LD_LIBRARY_PATH" in os.environ:
        ld_paths = [
            path
            for path in os.environ["LD_LIBRARY_PATH"].split(os.pathsep)
            if not any(marker in path for marker in ros_path_markers)
        ]
        os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(ld_paths)

    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")


def _append_internal_ros_libs_from_isaacsim_path() -> None:
    isaacsim_root = os.environ.get("ISAACSIM_PATH")
    if not isaacsim_root:
        return

    root = Path(isaacsim_root)
    candidates = [
        root / "exts" / "isaacsim.ros2.core" / "humble" / "lib",
        root / "exts" / "isaacsim.ros2.bridge" / "humble" / "lib",
    ]
    existing = [str(path) for path in candidates if path.exists()]
    if not existing:
        return

    current = os.environ.get("LD_LIBRARY_PATH", "")
    merged = existing + ([current] if current else [])
    os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(merged)


def _create_simulation_app(headless: bool):
    from isaacsim.simulation_app import SimulationApp

    return SimulationApp({"headless": headless})


def _enable_ros2_bridge(simulation_app) -> None:
    import isaacsim.core.experimental.utils.app as app_utils

    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()


def _wait_for_stage_load(simulation_app) -> None:
    from isaacsim.core.utils.stage import is_stage_loading

    while is_stage_loading():
        simulation_app.update()


def _create_camera_graph(graph_path: str, camera_prim_path: str, topic_prefix: str) -> None:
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


def _create_control_graph(graph_path: str, articulation_path: str, joint_state_topic: str, command_topic: str) -> None:
    import omni.graph.core as og
    import usdrt.Sdf

    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("PublishJointState.inputs:targetPrim", [usdrt.Sdf.Path(articulation_path)]),
                ("PublishJointState.inputs:topicName", joint_state_topic),
                ("SubscribeJointState.inputs:topicName", command_topic),
                ("ArticulationController.inputs:robotPath", articulation_path),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                ("Context.outputs:context", "PublishJointState.inputs:context"),
                ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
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
        },
    )

_SPLIT_JOINT_STATE_SCRIPT = '''
# FrankaLeft and FrankaRight are two references of the same franka.usd asset
# sharing one PhysX articulation (rooted at the rail link), so their joints
# carry identical names ("panda_joint1", ...). We can't tell the arms apart
# by name, so split the combined DOF array by locating the first and second
# occurrence of the first arm joint's name and slicing out each arm's
# contiguous 9-DOF block (7 arm joints + 2 finger joints).
FIRST_ARM_JOINT_NAME = "panda_joint1"
DOFS_PER_ARM = 9


def compute(db: og.Database):
    names = list(db.inputs.jointNames)

    first = names.index(FIRST_ARM_JOINT_NAME) if FIRST_ARM_JOINT_NAME in names else None
    second = None
    if first is not None:
        try:
            second = names.index(FIRST_ARM_JOINT_NAME, first + 1)
        except ValueError:
            second = None

    if first is None or second is None:
        db.log_warning(f"SplitJointState: could not locate both '{FIRST_ARM_JOINT_NAME}' occurrences")
        db.outputs.leftNames = []
        db.outputs.leftPositions = []
        db.outputs.leftVelocities = []
        db.outputs.leftEfforts = []
        db.outputs.leftDofTypes = []
        db.outputs.rightNames = []
        db.outputs.rightPositions = []
        db.outputs.rightVelocities = []
        db.outputs.rightEfforts = []
        db.outputs.rightDofTypes = []
        return True

    positions = list(db.inputs.jointPositions)
    velocities = list(db.inputs.jointVelocities)
    efforts = list(db.inputs.jointEfforts)
    dof_types = list(db.inputs.jointDofTypes)

    left = slice(first, first + DOFS_PER_ARM)
    right = slice(second, second + DOFS_PER_ARM)

    db.outputs.leftNames = names[left]
    db.outputs.leftPositions = positions[left]
    db.outputs.leftVelocities = velocities[left]
    db.outputs.leftEfforts = efforts[left]
    db.outputs.leftDofTypes = dof_types[left]

    db.outputs.rightNames = names[right]
    db.outputs.rightPositions = positions[right]
    db.outputs.rightVelocities = velocities[right]
    db.outputs.rightEfforts = efforts[right]
    db.outputs.rightDofTypes = dof_types[right]

    return True
'''


def _create_split_joint_state_node(graph_path: str):
    """Create the ScriptNode that splits the combined dual-arm DOF arrays into per-arm arrays."""
    import omni.graph.core as og

    (_, (split_node,), _, _) = og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {og.Controller.Keys.CREATE_NODES: ("SplitJointState", "omni.graph.scriptnode.ScriptNode")},
    )

    array_ports = [
        ("jointNames", og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT, og.BaseDataType.TOKEN),
        ("jointPositions", og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT, og.BaseDataType.DOUBLE),
        ("jointVelocities", og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT, og.BaseDataType.DOUBLE),
        ("jointEfforts", og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT, og.BaseDataType.DOUBLE),
        ("jointDofTypes", og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT, og.BaseDataType.UCHAR),
    ]
    for side in ("left", "right"):
        array_ports.extend(
            [
                (f"{side}Names", og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT, og.BaseDataType.TOKEN),
                (f"{side}Positions", og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT, og.BaseDataType.DOUBLE),
                (f"{side}Velocities", og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT, og.BaseDataType.DOUBLE),
                (f"{side}Efforts", og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT, og.BaseDataType.DOUBLE),
                (f"{side}DofTypes", og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT, og.BaseDataType.UCHAR),
            ]
        )

    for name, port_type, base_type in array_ports:
        prefix = "inputs" if port_type == og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT else "outputs"
        split_node.create_attribute(f"{prefix}:{name}", og.Type(base_type, 1, 1), port_type)

    og.Controller.edit(
        graph_path,
        {og.Controller.Keys.SET_VALUES: [("SplitJointState.inputs:script", _SPLIT_JOINT_STATE_SCRIPT)]},
    )

    return split_node


def _create_ros_action_graph(articulation_root_path: str) -> None:
    """Create the ROS 2 action graph for joint state communication.

    Publishes the left and right Franka arms' joint states on separate
    topics (/joint_states/left, /joint_states/right) since both arms belong
    to a single shared articulation and cannot be told apart by joint name
    alone (see _SPLIT_JOINT_STATE_SCRIPT).

    Args:
        articulation_root_path: USD prim path for the active articulation root.
    """
    import omni.graph.core as og
    import usdrt.Sdf

    graph_path = "/ROS_Control_DualArm"

    try:
        _create_split_joint_state_node(graph_path)

        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("PublishJointStateLeft", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("PublishJointStateRight", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
                    ("ReadJointState.outputs:execOut", "SplitJointState.inputs:execIn"),
                    ("ReadJointState.outputs:jointNames", "SplitJointState.inputs:jointNames"),
                    ("ReadJointState.outputs:jointPositions", "SplitJointState.inputs:jointPositions"),
                    ("ReadJointState.outputs:jointVelocities", "SplitJointState.inputs:jointVelocities"),
                    ("ReadJointState.outputs:jointEfforts", "SplitJointState.inputs:jointEfforts"),
                    ("ReadJointState.outputs:jointDofTypes", "SplitJointState.inputs:jointDofTypes"),
                    ("SplitJointState.outputs:execOut", "PublishJointStateLeft.inputs:execIn"),
                    ("SplitJointState.outputs:execOut", "PublishJointStateRight.inputs:execIn"),
                    ("SplitJointState.outputs:leftNames", "PublishJointStateLeft.inputs:jointNames"),
                    ("SplitJointState.outputs:leftPositions", "PublishJointStateLeft.inputs:jointPositions"),
                    ("SplitJointState.outputs:leftVelocities", "PublishJointStateLeft.inputs:jointVelocities"),
                    ("SplitJointState.outputs:leftEfforts", "PublishJointStateLeft.inputs:jointEfforts"),
                    ("SplitJointState.outputs:leftDofTypes", "PublishJointStateLeft.inputs:jointDofTypes"),
                    ("SplitJointState.outputs:rightNames", "PublishJointStateRight.inputs:jointNames"),
                    ("SplitJointState.outputs:rightPositions", "PublishJointStateRight.inputs:jointPositions"),
                    ("SplitJointState.outputs:rightVelocities", "PublishJointStateRight.inputs:jointVelocities"),
                    ("SplitJointState.outputs:rightEfforts", "PublishJointStateRight.inputs:jointEfforts"),
                    ("SplitJointState.outputs:rightDofTypes", "PublishJointStateRight.inputs:jointDofTypes"),
                    (
                        "ReadJointState.outputs:stageMetersPerUnit",
                        "PublishJointStateLeft.inputs:stageMetersPerUnit",
                    ),
                    (
                        "ReadJointState.outputs:stageMetersPerUnit",
                        "PublishJointStateRight.inputs:stageMetersPerUnit",
                    ),
                    ("ReadJointState.outputs:sensorTime", "PublishJointStateLeft.inputs:sensorTime"),
                    ("ReadJointState.outputs:sensorTime", "PublishJointStateRight.inputs:sensorTime"),
                    ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Context.outputs:context", "PublishJointStateLeft.inputs:context"),
                    ("Context.outputs:context", "PublishJointStateRight.inputs:context"),
                    ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJointStateLeft.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJointStateRight.inputs:timeStamp"),
                    ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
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
                    ("ArticulationController.inputs:robotPath", articulation_root_path),
                    ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(articulation_root_path)]),
                    ("PublishJointStateLeft.inputs:topicName", "/joint_states/left"),
                    ("PublishJointStateRight.inputs:topicName", "/joint_states/right"),
                    ("SubscribeJointState.inputs:topicName", "isaac_joint_commands"),
                ],
            },
        )
    except Exception as e:
        print(e)


def _create_clock_graph(graph_path: str) -> None:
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


def _build_ros2_interface() -> None:
    from env.config import EGOCENTRIC, LEFT_HANDEYE, RAIL_LINK, RIGHT_HANDEYE

    _create_camera_graph("/ROS_Camera_Egocentric", f"{EGOCENTRIC}/RGBDCameraEgocentric", "/egocentric")
    _create_camera_graph("/ROS_Camera_LeftHandeye", f"{LEFT_HANDEYE}/RGBDCameraLeft", "/left_handeye")
    _create_camera_graph("/ROS_Camera_RightHandeye", f"{RIGHT_HANDEYE}/RGBDCameraRight", "/right_handeye")

    _create_clock_graph("/ROS_Clock")
    _create_ros_action_graph(RAIL_LINK)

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


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the Isaac Sim scene with ROS 2 bridge graphs.")
    parser.add_argument("--headless", action="store_true", help="Launch Isaac Sim without a viewport.")
    parser.add_argument("--fps", type=float, default=60.0, help="Target wall-clock frame rate.")
    args, kit_args = parser.parse_known_args()

    _bootstrap_repo_path()
    _prefer_internal_ros_libraries()
    _append_internal_ros_libs_from_isaacsim_path()

    from env.config import OUTPUT_USDA, PHYSICS_DT, RENDER_DT

    simulation_app = _create_simulation_app(args.headless)
    try:
        if kit_args:
            print(f"[run_simulation_sync] Passing through Isaac Kit args: {' '.join(kit_args)}")

        _enable_ros2_bridge(simulation_app)
        print("[run_simulation_sync] ROS 2 bridge enabled")

        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage
        import omni.timeline

        open_stage(usd_path=OUTPUT_USDA)
        _wait_for_stage_load(simulation_app)
        print(f"[run_simulation_sync] Stage loaded: {OUTPUT_USDA}")

        world = World(physics_dt=PHYSICS_DT, rendering_dt=RENDER_DT)
        world.reset()

        _build_ros2_interface()

        for _ in range(10):
            simulation_app.update()

        print("[run_simulation_sync] ROS 2 camera/control graphs created")
        print(f"[run_simulation_sync] Simulation running at fixed wall-clock {args.fps:g} FPS")
        target_frame_dt = 1.0 / max(1.0, args.fps)

        timeline = omni.timeline.get_timeline_interface()
        timeline.pause()

        while simulation_app.is_running():
            frame_start = time.perf_counter()
            world.step(render=True)
            # elapsed = time.perf_counter() - frame_start
            # sleep_time = target_frame_dt - elapsed
            # if sleep_time > 0:
            #     time.sleep(sleep_time)
    finally:
        try:
            import omni.timeline

            omni.timeline.get_timeline_interface().stop()
        except Exception:
            pass

        simulation_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
