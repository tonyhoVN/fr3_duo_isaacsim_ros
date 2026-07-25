# -----------------------------------------------------------------------------
# Configuration
# -----------------------------------------------------------------------------
from pathlib import Path
WORLD = "/World"
DUAL_ARM = f"{WORLD}/DualArmSystem"
BASE_SYSTEM = f"{DUAL_ARM}/BaseSystem"
BASE_LINK = f"{BASE_SYSTEM}/BaseLink"
RAIL_LINK = f"{DUAL_ARM}/RailLink"

LEFT_FRANKA = f"{DUAL_ARM}/FrankaLeft"
RIGHT_FRANKA = f"{DUAL_ARM}/FrankaRight"

EGOCENTRIC = f"{BASE_SYSTEM}/EgocentricCamera"
LEFT_HANDEYE = f"{LEFT_FRANKA}/panda_hand/HandEyeCameraLeft"
RIGHT_HANDEYE = f"{RIGHT_FRANKA}/panda_hand/HandEyeCameraRight"

GRID_ENV_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/Environments/Grid/default_environment.usd"
)
TABLE_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/SimReady/Industrial/Warehouse/Equipment/"
    "Heavy_Duty_Packing_Table_C01/sm_table_packing_heavyduty_c01_01.usd"
)
FRANKA_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
)

ENV_FOLDER_DIR = Path(__file__).resolve().parent
USDA_FILE_NAME = "two_franka_table_generated.usda"
OUTPUT_USDA = f"{str(ENV_FOLDER_DIR)}/{USDA_FILE_NAME}"

### Simulation ###
PHYSICS_DT = 1.0/60.0
RENDER_DT = 1.0/60.0