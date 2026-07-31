import shutil

from isaacsim.simulation_app import SimulationApp

app = SimulationApp({"headless": True})

from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
from env.config import OUTPUT_USDA, ENV_FOLDER_DIR
from env.franka_description_meshes import (
    remove_link_visual_origin,
    set_joint_origin_xyz,
    use_franka_description_meshes,
)

# app_utils.enable_extension("isaacsim.asset.exporter.urdf")
# app.update()

urdf_dir = ENV_FOLDER_DIR / "urdf"
urdf_path = urdf_dir / "two_franka_table.urdf"
exported_mesh_dir = urdf_dir / "meshes"


def clear_exported_meshes() -> None:
    if not exported_mesh_dir.exists():
        return
    if not exported_mesh_dir.is_dir():
        raise NotADirectoryError(
            f"Expected exported mesh directory: {exported_mesh_dir}"
        )
    shutil.rmtree(exported_mesh_dir)


try:
    clear_exported_meshes()

    converter = UsdToUrdfConverter(
        stage=OUTPUT_USDA,
        root_prim_path="/World/DualArmSystem",
        mesh_dir_name="meshes",
        mesh_path_prefix="file://",
    )

    output = converter.convert(str(urdf_path))
    mesh_count = use_franka_description_meshes(
        urdf_path=urdf_path,
        description_dir=ENV_FOLDER_DIR / "franka_description",
    )
    # remove_link_visual_origin(urdf_path, "RailLink")
    set_joint_origin_xyz(urdf_path, "BaseSliderJoint", (0.0, 0.0, 0.0))

    # clear_exported_meshes()
    print(f"Exported URDF: {output}")
    print(
        f"Replaced {mesh_count} Franka mesh references "
        "with franka_description assets"
    )
finally:
    app.close()
