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

### URDF export joint limits ###
SLIDER_URDF_LIMIT = {
    "effort": 100_000.0,
    "velocity": 1.0,
}

FRANKA_URDF_LIMITS = {
    "panda_joint1": {"effort": 87.0, "velocity": 2.17499993},
    "panda_joint2": {"effort": 87.0, "velocity": 2.17499993},
    "panda_joint3": {"effort": 87.0, "velocity": 2.17499993},
    "panda_joint4": {"effort": 87.0, "velocity": 2.17499993},
    "panda_joint5": {"effort": 12.0, "velocity": 2.6100004},
    "panda_joint6": {"effort": 12.0, "velocity": 2.6100004},
    "panda_joint7": {"effort": 12.0, "velocity": 2.6100004},
    "panda_finger_joint1": {"effort": 20.0, "velocity": 0.00349066},
    "panda_finger_joint2": {"effort": 20.0, "velocity": 0.17453293},
}

### URDF export inertial properties ###
RAIL_LINK_INERTIAL = {
    "mass": 1.0,
    "diagonal_inertia": (0.0001, 0.0001, 0.0001),
}

BASE_LINK_INERTIAL = {
    "mass": 5.0,
    "diagonal_inertia": (0.4177, 0.0385, 0.4542),
}

FRANKA_LINK_INERTIAL_OVERRIDES = {
    "panda_hand": {
        "mass": 0.6544,
        "center_of_mass": (-0.0000376, 0.0119128, 0.0207260),
        "diagonal_inertia": (0.00186, 0.0002997222757852358, 0.0017402777242147643),
        "principal_axes": (0.9999758998387784, 0.006942603375197364, 0.0, 0.0),
    },
    "panda_leftfinger": {
        "mass": 0.0291,
        "center_of_mass": (0.0, 0.0152850, 0.0219675),
        "diagonal_inertia": (0.00000849, 0.000001607684373181859, 0.000008692315626818141),
        "principal_axes": (0.7587369874951602, 0.651397101472496, 0.0, 0.0),
    },
    "panda_rightfinger": {
        "mass": 0.0291,
        "center_of_mass": (0.0, 0.0152850, 0.0219675),
        "diagonal_inertia": (0.00000849, 0.000001607684373181859, 0.000008692315626818141),
        "principal_axes": (0.7587369874951602, 0.651397101472496, 0.0, 0.0),
    },
}
