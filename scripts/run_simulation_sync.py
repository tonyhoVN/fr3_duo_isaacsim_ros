from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path


RAW_JOINT_STATES_TOPIC = "/joint_states"
LEFT_JOINT_STATES_TOPIC = "/joint_states/left"
RIGHT_JOINT_STATES_TOPIC = "/joint_states/right"
SLIDER_JOINT_STATES_TOPIC = "/joint_states/slider"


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
    import carb

    carb.settings.get_settings().set("/app/omni.graph.scriptnode/enable_opt_in", False)
    app_utils.enable_extension("omni.graph.scriptnode")
    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

def _enable_graph_ui(simulation_app):
    import isaacsim.core.experimental.utils.app as app_utils
    app_utils.enable_extension("omni.graph.window.action")
    app_utils.enable_extension("omni.graph.window.generic")
    app_utils.enable_extension("omni.graph.ui")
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


def _create_ros_action_graph(articulation_root_path: str) -> None:
    """Create the ROS 2 action graph for joint state communication.

    Args:
        articulation_root_path: USD prim path for the active articulation root.
    """
    import omni.graph.core as og
    import usdrt.Sdf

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
    from env.config import EGOCENTRIC, LEFT_HANDEYE, RAIL_LINK, RIGHT_HANDEYE, DUAL_ARM_GEOMETRY

    _create_camera_graph("/ROS_Camera_Egocentric", f"{EGOCENTRIC}/RGBDCameraEgocentric", "/egocentric")
    _create_camera_graph("/ROS_Camera_LeftHandeye", f"{LEFT_HANDEYE}/RGBDCameraLeft", "/left_handeye")
    _create_camera_graph("/ROS_Camera_RightHandeye", f"{RIGHT_HANDEYE}/RGBDCameraRight", "/right_handeye")

    _create_clock_graph("/ROS_Clock")
    _create_ros_action_graph(DUAL_ARM_GEOMETRY)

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


def _subset_joint_state(source, indices: list[int]):
    from sensor_msgs.msg import JointState

    msg = JointState()
    msg.header = source.header
    msg.name = [source.name[index] for index in indices]
    msg.position = [source.position[index] for index in indices] if source.position else []
    msg.velocity = [source.velocity[index] for index in indices] if source.velocity else []
    msg.effort = [source.effort[index] for index in indices] if source.effort else []
    return msg


def _split_joint_indices(joint_names: list[str]) -> tuple[list[int], list[int], list[int]]:
    lower_names = [name.lower() for name in joint_names]

    slider_indices = [
        index
        for index, name in enumerate(lower_names)
        if "basesliderjoint" in name or "base_slider" in name or "slider" in name
    ]
    left_indices = [
        index
        for index, name in enumerate(lower_names)
        if "frankaleft" in name or "left" in name
    ]
    right_indices = [
        index
        for index, name in enumerate(lower_names)
        if "frankaright" in name or "right" in name
    ]

    if left_indices and right_indices:
        return left_indices, right_indices, slider_indices

    panda_indices = [index for index, name in enumerate(lower_names) if "panda" in name]
    if len(panda_indices) >= 14:
        midpoint = len(panda_indices) // 2
        left_indices = panda_indices[:midpoint]
        right_indices = panda_indices[midpoint:]

    if not slider_indices:
        arm_indices = set(left_indices + right_indices)
        non_arm_indices = [index for index in range(len(joint_names)) if index not in arm_indices]
        if len(non_arm_indices) == 1:
            slider_indices = non_arm_indices

    return left_indices, right_indices, slider_indices


class JointStateSplitter:
    def __init__(self):
        import rclpy
        from sensor_msgs.msg import JointState

        if not rclpy.ok():
            rclpy.init(args=None)

        self._rclpy = rclpy
        self._node = rclpy.create_node("dual_arm_joint_state_splitter")
        self._printed_layout = False
        self._left_pub = self._node.create_publisher(JointState, LEFT_JOINT_STATES_TOPIC, 10)
        self._right_pub = self._node.create_publisher(JointState, RIGHT_JOINT_STATES_TOPIC, 10)
        self._slider_pub = self._node.create_publisher(JointState, SLIDER_JOINT_STATES_TOPIC, 10)
        self._subscription = self._node.create_subscription(
            JointState,
            RAW_JOINT_STATES_TOPIC,
            self._on_joint_state,
            10,
        )

    def spin_once(self) -> None:
        self._rclpy.spin_once(self._node, timeout_sec=0.0)

    def close(self) -> None:
        self._node.destroy_subscription(self._subscription)
        self._node.destroy_publisher(self._left_pub)
        self._node.destroy_publisher(self._right_pub)
        self._node.destroy_publisher(self._slider_pub)
        self._node.destroy_node()

    def _on_joint_state(self, msg) -> None:
        left_indices, right_indices, slider_indices = _split_joint_indices(list(msg.name))

        if not self._printed_layout:
            print(f"[run_simulation_sync] Raw combined joint state topic: {RAW_JOINT_STATES_TOPIC}")
            print(f"[run_simulation_sync] Joint names from Isaac: {list(msg.name)}")
            print(f"[run_simulation_sync] Publishing left arm joints on: {LEFT_JOINT_STATES_TOPIC}")
            print(f"[run_simulation_sync] Publishing right arm joints on: {RIGHT_JOINT_STATES_TOPIC}")
            print(f"[run_simulation_sync] Publishing slider joint on: {SLIDER_JOINT_STATES_TOPIC}")
            self._printed_layout = True

        if left_indices:
            self._left_pub.publish(_subset_joint_state(msg, left_indices))
        if right_indices:
            self._right_pub.publish(_subset_joint_state(msg, right_indices))
        if slider_indices:
            self._slider_pub.publish(_subset_joint_state(msg, slider_indices))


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
    joint_state_splitter = None
    try:
        if kit_args:
            print(f"[run_simulation_sync] Passing through Isaac Kit args: {' '.join(kit_args)}")

        _enable_ros2_bridge(simulation_app) # Enable ROS2 brigde
        # _enable_graph_ui(simulation_app) # Enable Omni graph ui 
        # print("[run_simulation_sync] ROS 2 bridge enabled")

        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage
        import omni.timeline

        open_stage(usd_path=OUTPUT_USDA)
        _wait_for_stage_load(simulation_app)
        # print(f"[run_simulation_sync] Stage loaded: {OUTPUT_USDA}")

        world = World(physics_dt=PHYSICS_DT, rendering_dt=RENDER_DT)
        world.reset()

        _build_ros2_interface()
        # joint_state_splitter = JointStateSplitter()

        for _ in range(10):
            simulation_app.update()

        target_frame_dt = 1.0 / max(1.0, args.fps)

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()

        while simulation_app.is_running():
            # frame_start = time.perf_counter()
            world.step(render=True)
            # joint_state_splitter.spin_once()
            # elapsed = time.perf_counter() - frame_start
            # sleep_time = target_frame_dt - elapsed
            # if sleep_time > 0:
            #     time.sleep(sleep_time)
    finally:
        if joint_state_splitter is not None:
            joint_state_splitter.close()

        try:
            import omni.timeline

            omni.timeline.get_timeline_interface().stop()
        except Exception:
            pass

        simulation_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
