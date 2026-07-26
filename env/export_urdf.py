from isaacsim.simulation_app import SimulationApp

app = SimulationApp({"headless": True})

import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
from env.config import OUTPUT_USDA, ENV_FOLDER_DIR

# app_utils.enable_extension("isaacsim.asset.exporter.urdf")
# app.update()

urdf_dir = ENV_FOLDER_DIR / "urdf"
urdf_path = urdf_dir / "two_franka_table.urdf"

converter = UsdToUrdfConverter(
    stage=OUTPUT_USDA,
    root_prim_path="/World/DualArmSystem",
    mesh_dir_name="meshes",
    mesh_path_prefix="file://",
)

output = converter.convert(str(urdf_path))
print(f"Exported URDF: {output}")

app.close()
