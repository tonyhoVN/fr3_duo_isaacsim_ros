# Dual Manipulation Isaac Sim Project

This project sets up a simple Isaac Sim scene for a bimanipulation-style testbed:

- two Franka robots
- a shared table
- a small Python launcher that opens the scene and steps the simulation

## Project layout

- `env/`
  - scene generation assets and USD output
- `scripts/`
  - runnable entry points
- `utils/`
  - shared path and project helpers

## Files

- `env/build_two_franka_table_env.py` generates the USD scene file.
- `env/two_franka_table.usda` is the generated Isaac Sim scene.
- `test.py` launches the simulation and publishes object state snapshots.
- `read.py` watches those snapshots from a second terminal and prints object poses.
- `utils/project_paths.py` stores shared path constants.
- `utils/object_state.py` handles the small JSON state exchange between processes.

## What the scene does

The scene builder creates a minimal USD stage with:

- a world prim
- a simple table
- two Franka robot references positioned on opposite sides of the table

## How to run

Run with default python intepreter of Isaacsim. Or 
 
1. Build URDF and USDA model (skip if already built).
```bash
python3 env/generate_urdf.py
~/isaacsim/python.sh env/two_franka_table_urdf.py
```

2. Run standalone to start simulation
- Before run the simulation, activate ROS bridge in terminal
```bash
export isaac_sim_package_path=$HOME/isaacsim

export ROS_DISTRO=humble

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$isaac_sim_package_path/exts/isaacsim.ros2.core/humble/lib
```
- Then run simulation using isaacsim python
```bash 
~/isaacsim/python.sh scripts/run_simulation_sync.py
```

The default `pd` mode consumes desired position and velocity. To enable MIT
control, where each command is interpreted as
`Kp(q_des-q) + Kd(v_des-v) + torque_ff`, run:

```bash
~/isaacsim/python.sh scripts/run_simulation_sync.py --control-mode mit
```

The object-spawning runner supports the same option:

```bash
~/isaacsim/python.sh scripts/run_simulation_obj.py --control-mode mit
```

MIT mode uses the stiffness and damping already configured on each USD joint as
`Kp` and `Kd`. Publish `name`, `position`, `velocity`, and `effort` arrays of the
same length; `effort` is the feed-forward torque (or force for prismatic joints).
The resulting effort is clamped to each joint's configured maximum force.

To command effort directly while Isaac Sim compensates gravity, use:

```bash
~/isaacsim/python.sh scripts/run_simulation_sync.py \
  --control-mode direct_force_g_compensation
```

In `direct_force_g_compensation` mode, publish matching `name` and `effort`
arrays. Position and velocity are ignored for non-gripper joints. On every
physics step Isaac computes the gravity-compensation effort and applies
`effort_final = clip(effort_ROS, -limit, limit) + effort_gravity`. Only the
incoming ROS effort is clamped to the joint's configured force limit; gravity
compensation is added after clipping. Native PD gains are disabled only for
non-fixed, non-gripper joints, and `/set_isaac_joint_gains` is not created in
this mode. Before the first valid `name` and `effort` command, the native PD
controller remains active to hold the robot's initial pose. The first valid
effort command switches the movable arm joints permanently to direct-force
control for that simulation run.

The left and right gripper finger joints always remain under their native PD
drives, including in MIT and direct-force modes. Include their desired positions
and velocities in `/isaac_joint_commands`; any finger effort value is ignored.

### Hold selected joints fixed

Use `--fixed-joints` followed by one or more canonical joint names. Fixed joints
are removed from incoming ROS commands and retain their native PD drive at the
startup target in every control mode. For example:

```bash
~/isaacsim/python.sh scripts/run_simulation_sync.py \
  --control-mode direct_force_g_compensation \
  --fixed-joints base_slider_joint left_fr3_joint7 right_fr3_joint7
```

The same option is supported by `run_simulation_obj.py`. Set the default list in
`env/config.py` with `FIXED_JOINTS` if the same joints should always be held.

For example, send zero additional torque to one joint so it receives gravity
compensation only:

```bash
ros2 topic pub --rate 200 /isaac_joint_commands sensor_msgs/msg/JointState "{
  name: ['left_fr3_joint1'],
  effort: [0.0]
}"
```

Joint commands are consumed from `/isaac_joint_commands`, and measured joint
states are published on `/isaac_joint_states`. Both graph paths execute on every
physics step (200 Hz by default), independently of the viewport render rate.
The ROS `/clock` publisher, joint-state publisher, and joint-command subscriber
share one `OnPhysicsStep` trigger, so each executes exactly once per PhysX step.

### Change joint gains while running

Both PD and MIT modes expose `/set_isaac_joint_gains` with the standard
`rcl_interfaces/srv/SetParametersAtomically` service type. Parameter names use
`<joint_name>.kp` or `<joint_name>.kd`; numeric values must be finite and
nonnegative. A request is validated completely before any gain is changed.

For example, update both gains of the left arm's first joint:

```bash
ros2 service call /set_isaac_joint_gains \
  rcl_interfaces/srv/SetParametersAtomically "{
    parameters: [
      {name: 'left_fr3_joint1.kp', value: {type: 3, double_value: 600.0}},
      {name: 'left_fr3_joint1.kd', value: {type: 3, double_value: 40.0}}
    ]
  }"
```

ROS parameter value type `3` means `double`. A request may update one gain, both
gains, or gains for several joints. In PD mode the service changes the native
PhysX drive gains. In MIT mode it changes the gain snapshot read by the
controller on every physics step.

For example, continuously hold one revolute joint at zero position and velocity
while adding `0.5 Nm` feed-forward torque:

```bash
ros2 topic pub --rate 200 /isaac_joint_commands sensor_msgs/msg/JointState "{
  name: ['left_fr3_joint1'],
  position: [0.0],
  velocity: [0.0],
  effort: [0.5]
}"
```

If want to run simulation match wall-clock real time
```bash
~/isaacsim/python.sh scripts/run_simulation_sync.py \
--/app/runLoops/main/rateLimitEnabled=true \
--/app/runLoops/main/rateLimitFrequency=60 \
--/app/runLoops/main/manualModeEnabled=true
```

- Try publish 
```bash
ros2 topic pub --once /isaac_joint_commands sensor_msgs/msg/JointState "{
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''},
  name: ['base_slider_joint'],
  position: [0.5]
}"
```

Move every controllable joint with a limit-aware sine trajectory:

```bash
python3 scripts/publish_sine_joint_commands.py
```

The default is a 0.1 Hz trajectory at 10% of the available joint travel.
Use `--duration 30` to stop after 30 seconds or `--amplitude-scale 0.1` for
smaller motion.

## YCB objects

Follow instruction of `env/ycb-tools/README.md` to download and generate mesh models 
for YCB objects.

Generate URDF files for every downloaded YCB model:

```bash
python3 env/create_ycb_urdf.py
```

Generate only selected models:

```bash
python3 env/create_ycb_urdf.py --objects cracker_box banana power_drill
```

Start the normal dual-FR3 scenario and randomly spawn five dynamic YCB objects
on the table:

```bash
~/isaacsim/python.sh scripts/run_simulation_obj.py --number 5
```

Use `--seed` for reproducible selection and placement, or restrict the object
pool with `--objects`:

```bash
~/isaacsim/python.sh scripts/run_simulation_obj.py \
  --number 3 \
  --seed 42 \
  --objects cracker_box banana power_drill \
  --x-range -0.3 0.3 \
  --y-range -0.3 0.0
```
```bash
~/isaacsim/python.sh scripts/run_simulation_obj.py \
  --number 10 \
  --x-range -0.3 0.3 \
  --y-range -0.3 0.0
```


The runner detects the table bounds when the referenced table asset is loaded.
`--x-range MIN MAX` and `--y-range MIN MAX` are expressed in the table's local
coordinate frame, so the table's world translation and rotation are applied to
the sampled object positions. `--table-height Z` remains a world Z coordinate.
Every object receives a physics material with static friction `0.8` and dynamic
friction `0.6` by default. Override these with `--static-friction` and
`--dynamic-friction`.

## Generate URDF and SRDF models

Generate the combined dual-FR3 descriptions directly from xacro:

```bash
python3 env/generate_urdf.py
```

This creates `env/urdf/prismatic_fr3_duo.urdf` and
`env/urdf/prismatic_fr3_duo.srdf`.

Test the URDF:

Source ``source /opt/ros/humble/setup.bash`` in all terminal

- Terminal 1
```
ros2 run robot_state_publisher robot_state_publisher \
  env/urdf/prismatic_fr3_duo.urdf
```

- Terminal 2
```
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```

- Terminal 3
```
rviz2
```

## Notes

- The simulation writes snapshots to `/tmp/isaacsim_object_state.json` by default.
- Set `ISAACSIM_STATE_PATH` if you want the two processes to use a different state file.
- The current example publishes the cube pose, but the same pattern works for any prim you query inside the simulation loop.
- `scripts/run_simulation_sync.py` now publishes ROS 2 image streams for `egocentric`, `left_handeye`, and `right_handeye`, and publishes joint states for the two Franka arms plus the sliding rail.
