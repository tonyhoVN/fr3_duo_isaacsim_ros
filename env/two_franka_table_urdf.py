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
from env.generate_urdf import generate_models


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
    translation: tuple[float, float, float],
    rotation_xyz_degrees: tuple[float, float, float],
) -> str:
    from pxr import Gf, UsdGeom

    mount = UsdGeom.Xform.Define(stage, mount_path).GetPrim()
    set_translate(mount, translation)
    set_rotate_xyz(mount, rotation_xyz_degrees)
    camera_path = f"{mount_path}/{camera_name}"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    camera.CreateFocalLengthAttr(20.13)
    camera.CreateHorizontalApertureAttr(20.955)
    camera.CreateVerticalApertureAttr(15.71625)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 5.0))
    camera.CreateFStopAttr(0.0)
    camera.CreateFocusDistanceAttr(1.0)
    camera.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    return camera_path


def import_combined_urdf(urdf_path: Path, asset_dir: Path) -> Path:
    """Import one complete articulation, with a content-addressed cache."""
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    digest = hashlib.sha256(urdf_path.read_bytes()).hexdigest()[:12]
    import_dir = asset_dir / f"prismatic_fr3_duo_{digest}"
    cached = sorted(
        path
        for pattern in ("*.usd", "*.usda", "*.usdc")
        for path in import_dir.rglob(pattern)
        if path.is_file()
    )
    if cached:
        print(f"Using cached combined URDF asset: {cached[0]}")
        return cached[0].resolve()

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


def build_stage(
    output_path: Path = TWO_FRANKA_URDF_OUTPUT,
    asset_dir: Path = TWO_FRANKA_URDF_ASSET_DIR,
):
    """Generate, import, initialize, and export the dual-FR3 table scene."""
    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    urdf_path, srdf_path = generate_models(
        urdf_output=PRISMATIC_FR3_DUO_URDF,
        srdf_output=PRISMATIC_FR3_DUO_SRDF,
    )
    robot_asset = import_combined_urdf(urdf_path, asset_dir)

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
    set_translate(robot, (0.0, 0.0, 1.03))
    initialize_joints(stage, srdf_path)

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
        (0.0, 0.0, 1.0),
        (25.0, 0.0, -90.0),
    )
    left_camera = make_camera(
        stage,
        f"{left_hand.GetPath()}/HandEyeCameraLeft",
        "RGBDCameraLeft",
        (0.06, 0.0, 0.02),
        (0.0, 180.0, -90.0),
    )
    right_camera = make_camera(
        stage,
        f"{right_hand.GetPath()}/HandEyeCameraRight",
        "RGBDCameraRight",
        (0.06, 0.0, 0.02),
        (0.0, 180.0, -90.0),
    )

    output_path = output_path.resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if not stage.GetRootLayer().Export(str(output_path)):
        raise RuntimeError(f"Failed to export scene: {output_path}")

    print(f"Generated URDF: {urdf_path}")
    print(f"Generated SRDF: {srdf_path}")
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
