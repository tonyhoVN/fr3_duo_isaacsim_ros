"""Generate the dual-FR3 URDF, import it into Isaac Sim, and export the scene.

Run with Isaac Sim 6.0.1:

    /home/hier-tony/isaacsim/python.sh env/two_franka_table_urdf.py
"""

from __future__ import annotations

import argparse
import hashlib
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from isaacsim.simulation_app import SimulationApp

from env.config import (
    DUAL_ARM,
    FR3_DYNAMICS_YAML,
    FRANKA_DESCRIPTION_DIR,
    GRID_ENV_USD,
    PRISMATIC_DYNAMICS_YAML,
    PRISMATIC_FR3_DUO_SRDF,
    PRISMATIC_FR3_DUO_URDF,
    TABLE_USD,
    TWO_FRANKA_URDF_ASSET_DIR,
    TWO_FRANKA_URDF_OUTPUT,
    WORLD,
)
# from env.generate_urdf import generate_models


def set_translate(prim, xyz: tuple[float, float, float]) -> None:
    from pxr import Gf, UsdGeom

    xform = UsdGeom.Xformable(prim)
    operation = next(
        (
            item
            for item in xform.GetOrderedXformOps()
            if item.GetOpType() == UsdGeom.XformOp.TypeTranslate
        ),
        None,
    )
    if operation is None:
        operation = xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble)
    operation.Set(Gf.Vec3d(*xyz))


def set_rotate_xyz(prim, rpy_degrees: tuple[float, float, float]) -> None:
    from pxr import Gf, UsdGeom

    operation = UsdGeom.Xformable(prim).AddRotateXYZOp(
        precision=UsdGeom.XformOp.PrecisionFloat
    )
    operation.Set(Gf.Vec3f(*rpy_degrees))


def add_reference(stage, prim_path: str, asset_path: str):
    prim = stage.DefinePrim(prim_path, "Xform")
    prim.GetReferences().AddReference(asset_path)
    return prim


def make_camera(
    stage,
    mount_path: str,
    camera_name: str,
) -> str:
    """Create a camera using intrinsics and mount extrinsics from camera.yaml."""
    import yaml
    from pxr import Gf, Sdf, UsdGeom

    camera_keys = {
        "RGBDCameraEgocentric": "egocentric",
        "RGBDCameraLeft": "left_handeye",
        "RGBDCameraRight": "right_handeye",
    }
    try:
        camera_key = camera_keys[camera_name]
    except KeyError as error:
        raise ValueError(f"No camera.yaml mapping for camera {camera_name!r}") from error

    calibration_path = Path(__file__).resolve().parent / "urdf/camera.yaml"
    with calibration_path.open(encoding="utf-8") as stream:
        calibration = yaml.safe_load(stream)
    intrinsics = calibration["intrinsics"]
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

    mount = UsdGeom.Xform.Define(stage, mount_path).GetPrim()
    set_translate(
        mount, tuple(float(value) for value in extrinsics["translation_xyz_m"])
    )
    set_rotate_xyz(
        mount,
        tuple(float(value) for value in extrinsics["rotation_rpy_degrees"]),
    )
    camera_path = f"{mount_path}/{camera_name}"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    focal_length = 20.0
    camera.CreateFocalLengthAttr(focal_length)
    camera.CreateHorizontalApertureAttr(width * focal_length / fx)
    camera.CreateVerticalApertureAttr(height * focal_length / fy)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 5.0))
    camera.CreateFStopAttr(0.0)
    camera.CreateFocusDistanceAttr(1.0)
    camera.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    camera_prim = camera.GetPrim()
    camera_prim.CreateAttribute(
        "isaac:nameOverride", Sdf.ValueTypeNames.String
    ).Set(str(calibration["cameras"][camera_key]["frame_id"]))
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
    return camera_path


def import_combined_urdf(urdf_path: Path, asset_dir: Path) -> Path:
    """Import one complete articulation, with a content-addressed cache."""
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    digest = hashlib.sha256(urdf_path.read_bytes()).hexdigest()[:12]
    import_dir = asset_dir / f"prismatic_fr3_duo_{digest}"
    marker = import_dir / ".asset_path"

    # Prefer the exact root path returned by the importer on an earlier run.
    if marker.is_file():
        cached = Path(marker.read_text(encoding="utf-8").strip())
        if cached.is_file():
            print(f"Using cached combined URDF asset: {cached}")
            return cached.resolve()

    # Adopt caches created before the root-path marker was introduced.
    asset_name = urdf_path.stem
    for extension in (".usd", ".usda", ".usdc"):
        cached = import_dir / asset_name / f"{asset_name}{extension}"
        if cached.is_file():
            marker.write_text(str(cached.resolve()), encoding="utf-8")
            print(f"Using cached combined URDF asset: {cached}")
            return cached.resolve()

    import_dir.mkdir(parents=True, exist_ok=True)
    config = URDFImporterConfig(
        urdf_path=str(urdf_path.resolve()),
        usd_path=str(import_dir.resolve()),
        merge_fixed_joints=False,
        fix_base=True,
        allow_self_collision=False,
        joint_drive_type="force",
        joint_target_type="position",
        ros_package_paths=[
            {
                "name": "franka_description",
                "path": str(FRANKA_DESCRIPTION_DIR.resolve()),
            }
        ],
    )
    result = Path(URDFImporter(config).import_urdf()).resolve()
    if not result.is_file():
        raise RuntimeError(f"URDF importer did not create the expected asset: {result}")
    marker.write_text(str(result), encoding="utf-8")
    print(f"Imported combined dual-FR3 asset: {result}")
    return result


def _find_unique_prim(stage, root_path: str, name: str, schema) -> object:
    matches = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith(root_path + "/")
        and prim.GetName() == name
        and schema(prim)
    ]
    if len(matches) != 1:
        raise RuntimeError(
            f"Expected one {name!r} below {root_path}; "
            f"found {[str(prim.GetPath()) for prim in matches]}"
        )
    return matches[0]


def _load_ready_positions(srdf_path: Path) -> dict[str, float]:
    root = ET.parse(srdf_path).getroot()
    result: dict[str, float] = {}
    for state in root.findall("./group_state[@name='ready']"):
        for joint in state.findall("joint"):
            name, value = joint.get("name"), joint.get("value")
            if name is None or value is None:
                raise RuntimeError(f"Malformed ready group state in {srdf_path}")
            result[name] = float(value)
    if len(result) != 14:
        raise RuntimeError(f"Expected 14 ready arm joints, found {len(result)}")
    return result


def _load_arm_dynamics() -> dict[str, tuple[float, float]]:
    import yaml

    with FR3_DYNAMICS_YAML.open(encoding="utf-8") as stream:
        source = yaml.safe_load(stream)
    return {
        f"joint{index}": (
            float(source[f"joint{index}"]["dynamic"]["K"]),
            float(source[f"joint{index}"]["dynamic"]["D"]),
        )
        for index in range(1, 8)
    }


def _load_slider_dynamics() -> tuple[float, float]:
    import yaml

    with PRISMATIC_DYNAMICS_YAML.open(encoding="utf-8") as stream:
        dynamic = yaml.safe_load(stream)["base_slider_joint"]["dynamic"]
    return float(dynamic["K"]), float(dynamic["D"])


def set_initial_revolute_joint_position(
    prim, position_radians: float, stiffness: float, damping: float
) -> None:
    from pxr import PhysxSchema, UsdPhysics

    position_degrees = math.degrees(position_radians)
    state = PhysxSchema.JointStateAPI.Apply(prim, "angular")
    state.CreatePositionAttr().Set(position_degrees)
    state.CreateVelocityAttr().Set(0.0)
    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
    drive.CreateTypeAttr("force")
    drive.CreateTargetPositionAttr().Set(position_degrees)
    drive.CreateTargetVelocityAttr().Set(0.0)
    drive.CreateStiffnessAttr().Set(stiffness)
    drive.CreateDampingAttr().Set(damping)


def initialize_joints(stage, srdf_path: Path) -> None:
    from pxr import PhysxSchema, UsdPhysics

    arm_dynamics = _load_arm_dynamics()
    for joint_name, position in _load_ready_positions(srdf_path).items():
        joint = _find_unique_prim(stage, DUAL_ARM, joint_name, UsdPhysics.RevoluteJoint)
        key = joint_name.rsplit("_", 1)[-1]
        stiffness, damping = arm_dynamics[key]
        set_initial_revolute_joint_position(joint, position, stiffness, damping)

    slider = _find_unique_prim(
        stage, DUAL_ARM, "base_slider_joint", UsdPhysics.PrismaticJoint
    )
    stiffness, damping = _load_slider_dynamics()
    state = PhysxSchema.JointStateAPI.Apply(slider, "linear")
    state.CreatePositionAttr().Set(0.0)
    state.CreateVelocityAttr().Set(0.0)
    drive = UsdPhysics.DriveAPI.Apply(slider, "linear")
    drive.CreateTypeAttr("force")
    drive.CreateTargetPositionAttr().Set(0.0)
    drive.CreateTargetVelocityAttr().Set(0.0)
    drive.CreateStiffnessAttr().Set(stiffness)
    drive.CreateDampingAttr().Set(damping)

    for joint_name in (
    "left_fr3_finger_joint1",
    "right_fr3_finger_joint1",
    ):
        finger = _find_unique_prim(
            stage, DUAL_ARM, joint_name, UsdPhysics.PrismaticJoint
        )

        state = PhysxSchema.JointStateAPI.Apply(finger, "linear")
        state.CreatePositionAttr().Set(0.0)
        state.CreateVelocityAttr().Set(0.0)

        drive = UsdPhysics.DriveAPI.Apply(finger, "linear")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr().Set(0.0)
        drive.CreateTargetVelocityAttr().Set(0.0)
        drive.CreateStiffnessAttr().Set(1000.0)
        drive.CreateDampingAttr().Set(10.0)
        drive.CreateMaxForceAttr().Set(100.0)


def build_stage(
    output_path: Path = TWO_FRANKA_URDF_OUTPUT,
    asset_dir: Path = TWO_FRANKA_URDF_ASSET_DIR,
):
    """Generate, import, initialize, and export the dual-FR3 table scene."""
    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    # urdf_path, srdf_path = generate_models(
    #     urdf_output=PRISMATIC_FR3_DUO_URDF,
    #     srdf_output=PRISMATIC_FR3_DUO_SRDF,
    # )
    robot_asset = import_combined_urdf(PRISMATIC_FR3_DUO_URDF, asset_dir)

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError("Failed to create a new USD stage")

    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetTimeCodesPerSecond(60.0)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(1_000_000.0)

    world = UsdGeom.Xform.Define(stage, WORLD)
    stage.SetDefaultPrim(world.GetPrim())
    add_reference(stage, f"{WORLD}/GridRoomEnvironment", GRID_ENV_USD)

    physics_scene = UsdPhysics.Scene.Define(stage, f"{WORLD}/physicsScene")
    physics_scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    physics_scene.CreateGravityMagnitudeAttr(9.81)
    physics_scene.GetPrim().AddAppliedSchema("PhysxSceneAPI")
    physics_scene.GetPrim().AddAppliedSchema("NewtonSceneAPI")

    light = UsdLux.SphereLight.Define(stage, f"{WORLD}/SphereLightRoom")
    light.CreateIntensityAttr(50_000.0)
    light.CreateRadiusAttr(50.0)
    set_translate(light.GetPrim(), (0.0, 0.0, 525.0))

    UsdGeom.Xform.Define(stage, f"{WORLD}/Environment")
    table = add_reference(stage, f"{WORLD}/Environment/Table", TABLE_USD)
    set_translate(table, (0.3, 0.0, 0.0))
    set_rotate_xyz(table, (0.0, 0.0, 90.0))

    robot = add_reference(stage, DUAL_ARM, str(robot_asset))
    set_translate(robot, (0.0, 0.0, 1.0))
    initialize_joints(stage, PRISMATIC_FR3_DUO_SRDF)

    rail = _find_unique_prim(stage, DUAL_ARM, "rail_link", UsdPhysics.RigidBodyAPI)
    base = _find_unique_prim(stage, DUAL_ARM, "base_link", UsdPhysics.RigidBodyAPI)
    left_hand = _find_unique_prim(
        stage, DUAL_ARM, "left_fr3_hand", UsdPhysics.RigidBodyAPI
    )
    right_hand = _find_unique_prim(
        stage, DUAL_ARM, "right_fr3_hand", UsdPhysics.RigidBodyAPI
    )
    articulation_roots = [
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith(DUAL_ARM)
        and prim.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    if len(articulation_roots) != 1:
        raise RuntimeError(
            "Combined URDF must import as one articulation; found "
            f"{[str(prim.GetPath()) for prim in articulation_roots]}"
        )

    egocentric = make_camera(
        stage,
        f"{base.GetPath()}/EgocentricCamera",
        "RGBDCameraEgocentric",
    )
    left_camera = make_camera(
        stage,
        f"{left_hand.GetPath()}/HandEyeCameraLeft",
        "RGBDCameraLeft",
    )
    right_camera = make_camera(
        stage,
        f"{right_hand.GetPath()}/HandEyeCameraRight",
        "RGBDCameraRight",
    )

    output_path = output_path.resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not stage.GetRootLayer().Export(str(output_path)):
        raise RuntimeError(f"Failed to export scene: {output_path}")

    print(f"Generated URDF: {PRISMATIC_FR3_DUO_URDF}")
    print(f"Generated SRDF: {PRISMATIC_FR3_DUO_SRDF}")
    print(f"Exported Isaac Sim scene: {output_path}")
    print("Initial arm group state: ready")
    print(f"ROS 2 articulation target: {rail.GetPath()}")
    print(f"Egocentric camera: {egocentric}")
    print(f"Left hand-eye camera: {left_camera}")
    print(f"Right hand-eye camera: {right_camera}")
    return stage


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=TWO_FRANKA_URDF_OUTPUT)
    parser.add_argument("--asset-dir", type=Path, default=TWO_FRANKA_URDF_ASSET_DIR)
    parser.add_argument(
        "--headless", action=argparse.BooleanOptionalAction, default=True
    )
    args = parser.parse_args()

    simulation_app = SimulationApp({"headless": args.headless})
    try:
        build_stage(args.output, args.asset_dir)
    finally:
        simulation_app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
