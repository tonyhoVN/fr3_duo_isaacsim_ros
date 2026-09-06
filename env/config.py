# -----------------------------------------------------------------------------
# Configuration
# -----------------------------------------------------------------------------
from pathlib import Path
WORLD = "/World"
DUAL_ARM = f"{WORLD}/DualArmSystem"
DUAL_ARM_GEOMETRY = f"{DUAL_ARM}/Geometry"
RAIL_LINK = f"{DUAL_ARM_GEOMETRY}/rail_link"
BASE_LINK = f"{RAIL_LINK}/base_link"
BASE_SYSTEM = BASE_LINK

LEFT_FRANKA = f"{BASE_LINK}/left_fr3_link0"
RIGHT_FRANKA = f"{BASE_LINK}/right_fr3_link0"

EGOCENTRIC = f"{BASE_LINK}/EgocentricCamera"
LEFT_HANDEYE = f"{LEFT_FRANKA}/left_fr3_link1/left_fr3_link2/left_fr3_link3/left_fr3_link4/left_fr3_link5/left_fr3_link6/left_fr3_link7/left_fr3_link8/left_fr3_hand/HandEyeCameraLeft"
RIGHT_HANDEYE = f"{RIGHT_FRANKA}/right_fr3_link1/right_fr3_link2/right_fr3_link3/right_fr3_link4/right_fr3_link5/right_fr3_link6/right_fr3_link7/right_fr3_link8/right_fr3_hand/HandEyeCameraRight"

GRID_ENV_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/Environments/Grid/default_environment.usd"
)
TABLE_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/SimReady/Industrial/Warehouse/Equipment/"
    "Heavy_Duty_Packing_Table_C01/sm_table_packing_heavyduty_c01_01.usd"
)

### Scene lighting ###
# A low dome-light level prevents fully black surfaces. Broad sphere lights then
# illuminate the work area from several directions without hard shadows.
SCENE_DOME_LIGHT = {
    "intensity": 350.0,
    "color": (0.95, 0.97, 1.0),
    "specular": 0.35,
}
SCENE_SPHERE_LIGHTS = (
    {
        "name": "OverheadKey",
        "position": (0.3, 0.0, 4.5),
        "intensity": 2.0,
        "radius": 1.5,
        "color": (1.0, 0.96, 0.90),
        "specular": 0.65,
        "cast_shadows": False,
    },
    {
        "name": "LeftFill",
        "position": (0.3, -2.5, 2.8),
        "intensity": 1.0,
        "radius": 1.25,
        "color": (0.94, 0.97, 1.0),
        "specular": 0.35,
        "cast_shadows": False,
    },
    {
        "name": "FrontFill",
        "position": (2.2, 0.0, 2.6),
        "intensity": 1.0,
        "radius": 1.25,
        "color": (1.0, 0.98, 0.94),
        "specular": 0.35,
        "cast_shadows": False,
    },
    {
        "name": "RightFill",
        "position": (0.8, 2.5, 2.8),
        "intensity": 1.0,
        "radius": 1.25,
        "color": (0.94, 0.97, 1.0),
        "specular": 0.35,
        "cast_shadows": False,
    },
)
FRANKA_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
    "Isaac/6.0/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"
)

ENV_FOLDER_DIR = Path(__file__).resolve().parent
USDA_FILE_NAME = "two_franka_table_generated.usda"
OUTPUT_USDA = f"{str(ENV_FOLDER_DIR)}/{USDA_FILE_NAME}"

### Xacro-imported dual-FR3 scene ###
ROS_VERSION = "humble"
FRANKA_DESCRIPTION_DIR = ENV_FOLDER_DIR / "franka_description"
FR3_URDF_XACRO = FRANKA_DESCRIPTION_DIR / "robots/fr3/fr3.urdf.xacro"
FR3_SRDF_XACRO = FRANKA_DESCRIPTION_DIR / "robots/fr3/fr3.srdf.xacro"
FR3_DYNAMICS_YAML = FRANKA_DESCRIPTION_DIR / "robots/fr3/dynamics.yaml"
DUAL_FR3_URDF_DIR = ENV_FOLDER_DIR / "urdf"
PRISMATIC_FR3_DUO_URDF_XACRO = DUAL_FR3_URDF_DIR / "prismatic_fr3_duo.urdf.xacro"
PRISMATIC_FR3_DUO_SRDF_XACRO = DUAL_FR3_URDF_DIR / "prismatic_fr3_duo.srdf.xacro"
PRISMATIC_FR3_DUO_URDF = DUAL_FR3_URDF_DIR / "prismatic_fr3_duo.urdf"
PRISMATIC_FR3_DUO_SRDF = DUAL_FR3_URDF_DIR / "prismatic_fr3_duo.srdf"
PRISMATIC_DYNAMICS_YAML = DUAL_FR3_URDF_DIR / "dynamics.yaml"
TWO_FRANKA_URDF_OUTPUT = ENV_FOLDER_DIR / "two_franka_table_generated.usda"
TWO_FRANKA_URDF_ASSET_DIR = ENV_FOLDER_DIR / "two_franka_table_urdf_assets"
XACRO_EXECUTABLE = Path(f"/opt/ros/{ROS_VERSION}/bin/xacro")
ROS_PYTHON_PATHS = (
    f"/opt/ros/{ROS_VERSION}/local/lib/python3.10/dist-packages",
    f"/opt/ros/{ROS_VERSION}/lib/python3.10/site-packages",
)

### Simulation ###
PHYSICS_DT = 1.0/200.0
RENDER_DT = 1.0/10.0
JOINT_CONTROL_MODES = ("pd", "mit", "direct_force_g_compensation")
FIXED_JOINTS = ["base_slider_joint"]
JOINT_COMMAND_TOPIC = "/isaac_joint_commands"
JOINT_STATE_TOPIC = "/isaac_joint_states"
JOINT_GAIN_SERVICE = "/set_isaac_joint_gains"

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
    "diagonal_inertia": (0.001, 0.001, 0.001),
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
