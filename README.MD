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
 
1. Build USDA model (skip if already built).
```bash
~/isaacsim/python.sh env/two_franka_table.py
```

2. Run standalone to start simulation
```bash 
~/isaacsim/python.sh scripts/run_simulation_sync.py
```
If want to run simulation match wall-clock real time
```bash
~/isaacsim/python.sh scripts/run_simulation_sync.py \
--/app/runLoops/main/rateLimitEnabled=true \
--/app/runLoops/main/rateLimitFrequency=60 \
--/app/runLoops/main/manualModeEnabled=true
```


## Notes

- The simulation writes snapshots to `/tmp/isaacsim_object_state.json` by default.
- Set `ISAACSIM_STATE_PATH` if you want the two processes to use a different state file.
- The current example publishes the cube pose, but the same pattern works for any prim you query inside the simulation loop.
- `scripts/run_simulation_sync.py` now publishes ROS 2 image streams for `egocentric`, `left_handeye`, and `right_handeye`, and publishes joint states for the two Franka arms plus the sliding rail.
