"""Recreate two_franka_table.usda programmatically in Isaac Sim 6.0.1.

Run from Isaac Sim's Script Editor after opening a new/empty stage.
The script authors the stage and saves it beside this script as
`two_franka_table_generated.usda` by default.
"""

from __future__ import annotations

from pathlib import Path

from isaacsim.simulation_app import SimulationApp
simulation_app = SimulationApp({"headless": True})
# Headless — we're just authoring USD, not rendering interactively

# import omni.usd
from env.config import *
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

# -----------------------------------------------------------------------------
# Helpers
# -----------------------------------------------------------------------------
def set_translate(prim: Usd.Prim, xyz: tuple[float, float, float]) -> None:
    xform = UsdGeom.Xformable(prim)

    translate_op = None
    for op in xform.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
            break

    if translate_op is None:
        translate_op = xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble)

    translate_op.Set(Gf.Vec3d(*xyz))


def set_rotate_xyz(prim: Usd.Prim, rpy_deg: tuple[float, float, float]) -> None:
    xform = UsdGeom.Xformable(prim)
    op = xform.AddRotateXYZOp(precision=UsdGeom.XformOp.PrecisionFloat)
    op.Set(Gf.Vec3f(*rpy_deg))


def set_scale(prim: Usd.Prim, xyz: tuple[float, float, float]) -> None:
    xform = UsdGeom.Xformable(prim)
    op = xform.AddScaleOp(precision=UsdGeom.XformOp.PrecisionDouble)
    op.Set(Gf.Vec3d(*xyz))


def add_reference(stage: Usd.Stage, prim_path: str, asset_path: str) -> Usd.Prim:
    prim = stage.DefinePrim(prim_path, "Xform")
    prim.GetReferences().AddReference(asset_path)
    return prim


def make_camera(
    stage: Usd.Stage,
    mount_path: str,
    camera_name: str,
    translation: tuple[float, float, float],
    rotation_xyz_deg: tuple[float, float, float],
) -> str:
    mount = UsdGeom.Xform.Define(stage, mount_path).GetPrim()
    set_translate(mount, translation)
    set_rotate_xyz(mount, rotation_xyz_deg)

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


def disable_root_joint(stage: Usd.Stage, franka_path: str) -> None:
    root_joint_path = f"{franka_path}/rootJoint"
    root_joint_prim = stage.OverridePrim(root_joint_path)
    UsdPhysics.Joint(root_joint_prim).CreateJointEnabledAttr(False)


def remove_nested_articulation_root(stage: Usd.Stage, franka_path: str) -> None:
    """Remove ArticulationRootAPI wherever the referenced Franka authored it.

    The current Isaac 6.0 Franka asset normally authors it on the reference root,
    but this traversal also handles a child prim location.
    """
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path == franka_path or path.startswith(franka_path + "/"):
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)


def set_isaac_name_override(prim: Usd.Prim, override_name: str) -> None:
    attr = prim.GetAttribute("isaac:nameOverride")
    if not attr:
        attr = prim.CreateAttribute("isaac:nameOverride", Sdf.ValueTypeNames.String)
    attr.Set(override_name)


def set_urdf_joint_limits(prim: Usd.Prim, *, effort: float, velocity: float) -> None:
    effort_attr = prim.GetAttribute("urdf:limit:effort")
    if not effort_attr:
        effort_attr = prim.CreateAttribute("urdf:limit:effort", Sdf.ValueTypeNames.Double)
    effort_attr.Set(effort)

    velocity_attr = prim.GetAttribute("urdf:limit:velocity")
    if not velocity_attr:
        velocity_attr = prim.CreateAttribute("urdf:limit:velocity", Sdf.ValueTypeNames.Double)
    velocity_attr.Set(velocity)


def set_inertial_properties(
    prim: Usd.Prim,
    *,
    mass: float,
    diagonal_inertia: tuple[float, float, float],
    center_of_mass: tuple[float, float, float] = (0.0, 0.0, 0.0),
    principal_axes: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
) -> None:
    mass_api = UsdPhysics.MassAPI.Apply(prim)
    mass_api.CreateMassAttr(mass)
    mass_api.CreateCenterOfMassAttr(Gf.Vec3f(*center_of_mass))
    mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*diagonal_inertia))
    mass_api.CreatePrincipalAxesAttr(Gf.Quatf(*principal_axes))


def namespace_franka_robot_schema(stage: Usd.Stage, franka_path: str, prefix: str) -> None:
    """Give each referenced Franka unique Isaac link/joint names.

    The referenced asset keeps prim paths like ``.../FrankaLeft/panda_link0``.
    Isaac's URDF exporter reads ``isaac:nameOverride`` first, so the exported
    URDF receives unique names such as ``left_panda_link0`` without physically
    renaming referenced prims.
    """
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path != franka_path and not path.startswith(franka_path + "/"):
            continue

        prim_name = prim.GetName()
        if not prim_name.startswith("panda_"):
            continue

        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.AddAppliedSchema("IsaacLinkAPI")
            set_isaac_name_override(prim, f"{prefix}_{prim_name}")
            inertial = FRANKA_LINK_INERTIAL_OVERRIDES.get(prim_name)
            if inertial is not None:
                set_inertial_properties(prim, **inertial)
            continue

        if UsdPhysics.Joint(prim):
            prim.AddAppliedSchema("IsaacJointAPI")
            set_isaac_name_override(prim, f"{prefix}_{prim_name}")
            limit = FRANKA_URDF_LIMITS.get(prim_name)
            if limit is not None:
                set_urdf_joint_limits(prim, **limit)


# -----------------------------------------------------------------------------
# Stage creation
# -----------------------------------------------------------------------------
def build_stage(output_path: str = OUTPUT_USDA) -> Usd.Stage:
    # Create new stage
    import omni.usd
    usd_context = omni.usd.get_context()
    usd_context.new_stage()  # explicitly creates a new, empty stage
    stage = usd_context.get_stage()

    if stage is None:
        raise RuntimeError("Failed to create a new USD stage.")

    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetTimeCodesPerSecond(60.0)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(1_000_000.0)

    world = UsdGeom.Xform.Define(stage, WORLD)
    stage.SetDefaultPrim(world.GetPrim())

    # Environment
    grid = add_reference(stage, f"{WORLD}/GridRoomEnvironment", GRID_ENV_USD)
    set_translate(grid, (0.0, 0.0, 0.0))

    physics_scene = UsdPhysics.Scene.Define(stage, f"{WORLD}/physicsScene")
    physics_scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    physics_scene.CreateGravityMagnitudeAttr(9.81)

    # PhysX and Newton scene API schemas are applied by name so the script does
    # not require importing backend-specific Python schema modules.
    scene_prim = physics_scene.GetPrim()
    scene_prim.AddAppliedSchema("PhysxSceneAPI")
    scene_prim.AddAppliedSchema("NewtonSceneAPI")

    light = UsdLux.SphereLight.Define(stage, f"{WORLD}/SphereLightRoom")
    light.CreateIntensityAttr(50_000.0)
    light.CreateRadiusAttr(50.0)
    light.CreateSpecularAttr(1.0)
    set_translate(light.GetPrim(), (0.0, 0.0, 525.0))

    UsdGeom.Xform.Define(stage, f"{WORLD}/Environment")
    table = add_reference(stage, f"{WORLD}/Environment/Table", TABLE_USD)
    set_translate(table, (0.3, 0.0, 0.0))
    set_rotate_xyz(table, (0.0, 0.0, 90.0))

    ##### Dual-arm articulation
    UsdGeom.Xform.Define(stage, DUAL_ARM)

    # Rail
    rail_prim = UsdGeom.Xform.Define(stage, RAIL_LINK).GetPrim()
    set_translate(rail_prim, (0.0, 0.0, 1.03))
    UsdPhysics.RigidBodyAPI.Apply(rail_prim)
    set_inertial_properties(rail_prim, **RAIL_LINK_INERTIAL)
    UsdPhysics.ArticulationRootAPI.Apply(rail_prim)

    rail_geom = UsdGeom.Cube.Define(stage, f"{RAIL_LINK}/RailGeometry")
    rail_geom.CreateSizeAttr(1.0)
    # rail_geom.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    set_scale(rail_geom.GetPrim(), (0.015, 1.0, 0.015))

    rail_fixed = UsdPhysics.FixedJoint.Define(stage, f"{RAIL_LINK}/RailFixedJoint")
    rail_fixed.CreateBody1Rel().SetTargets([Sdf.Path(RAIL_LINK)])
    rail_fixed.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 1.03))
    rail_fixed.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    rail_fixed.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    rail_fixed.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    # Moving base
    base_system = UsdGeom.Xform.Define(stage, BASE_SYSTEM).GetPrim()
    set_translate(base_system, (0.0, 0.0, 1.03))

    base_prim = UsdGeom.Xform.Define(stage, BASE_LINK).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base_prim)
    set_inertial_properties(base_prim, **BASE_LINK_INERTIAL)

    base_geom = UsdGeom.Cube.Define(stage, f"{BASE_LINK}/BaseGeometry")
    base_geom.CreateSizeAttr(1.0)
    set_scale(base_geom.GetPrim(), (0.3, 1.0, 0.05))

    make_camera(
        stage,
        EGOCENTRIC,
        "RGBDCameraEgocentric",
        (0.0, 0.0, 1.0),
        (25.0, 0.0, -90.0),
    )

    # Slider Joint
    slider = UsdPhysics.PrismaticJoint.Define(stage, f"{BASE_SYSTEM}/BaseSliderJoint")
    slider.CreateBody0Rel().SetTargets([Sdf.Path(RAIL_LINK)])
    slider.CreateBody1Rel().SetTargets([Sdf.Path(BASE_LINK)])
    slider.CreateAxisAttr(UsdPhysics.Tokens.y)
    slider.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    slider.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    slider.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    slider.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    slider.CreateLowerLimitAttr(-0.5)
    slider.CreateUpperLimitAttr(0.5)
    set_urdf_joint_limits(slider.GetPrim(), **SLIDER_URDF_LIMIT)

    drive = UsdPhysics.DriveAPI.Apply(slider.GetPrim(), "linear")
    drive.CreateTypeAttr("force")
    drive.CreateTargetPositionAttr(0.0)
    drive.CreateTargetVelocityAttr(0.0)
    drive.CreateStiffnessAttr(10_000.0)
    drive.CreateDampingAttr(2_000.0)
    drive.CreateMaxForceAttr(100_000.0)

    from pxr import PhysxSchema
    slider_state = PhysxSchema.JointStateAPI.Apply(slider.GetPrim(), "linear")
    slider_state.CreatePositionAttr(0.0)
    slider_state.CreateVelocityAttr(0.0)

    # Frankas dual arms
    left = add_reference(stage, LEFT_FRANKA, FRANKA_USD)
    set_translate(left, (0.0, 0.3, 1.055))
    set_rotate_xyz(left, (0.0, 0.0, 0.0))

    right = add_reference(stage, RIGHT_FRANKA, FRANKA_USD)
    set_translate(right, (0.0, -0.3, 1.055))
    set_rotate_xyz(right, (0.0, 0.0, 0.0))

    remove_nested_articulation_root(stage, LEFT_FRANKA)
    remove_nested_articulation_root(stage, RIGHT_FRANKA)
    disable_root_joint(stage, LEFT_FRANKA)
    disable_root_joint(stage, RIGHT_FRANKA)
    namespace_franka_robot_schema(stage, LEFT_FRANKA, "left")
    namespace_franka_robot_schema(stage, RIGHT_FRANKA, "right")

    # Hand-eye camera
    make_camera(
        stage,
        LEFT_HANDEYE,
        "RGBDCameraLeft",
        (0.06, 0.0, 0.02),
        (0.0, 180.0, -90.0),
    )
    make_camera(
        stage,
        RIGHT_HANDEYE,
        "RGBDCameraRight",
        (0.06, 0.0, 0.02),
        (0.0, 180.0, -90.0),
    )

    left_mount = UsdPhysics.FixedJoint.Define(stage, f"{LEFT_FRANKA}/LeftArmMount")
    left_mount.CreateBody0Rel().SetTargets([Sdf.Path(BASE_LINK)])
    left_mount.CreateBody1Rel().SetTargets([Sdf.Path(f"{LEFT_FRANKA}/panda_link0")])
    left_mount.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.3, 0.0))
    left_mount.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, -0.025))

    right_mount = UsdPhysics.FixedJoint.Define(stage, f"{RIGHT_FRANKA}/RightArmMount")
    right_mount.CreateBody0Rel().SetTargets([Sdf.Path(BASE_LINK)])
    right_mount.CreateBody1Rel().SetTargets([Sdf.Path(f"{RIGHT_FRANKA}/panda_link0")])
    right_mount.CreateLocalPos0Attr(Gf.Vec3f(0.0, -0.3, 0.0))
    right_mount.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, -0.025))

    # Save the generated layer.
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    stage.GetRootLayer().Export(str(output))
    print(f"Created stage and exported: {output}")

    return stage


if __name__ == "__main__":
    current_dir = Path(__file__).resolve().parent
    output_path = current_dir / "two_franka_table_generated.usda"
    build_stage(str(output_path))

simulation_app.close()
    
