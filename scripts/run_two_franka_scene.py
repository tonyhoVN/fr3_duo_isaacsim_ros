from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from isaacsim.simulation_app import SimulationApp

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from env.build_two_franka_table_env import build_scene_usd
from utils.project_paths import SCENE_USD_PATH


def _bootstrap_isaac_sim_path() -> None:
    isaac_sim_path = os.environ.get("ISAACSIM_PATH")
    if not isaac_sim_path:
        return
    python_path = Path(isaac_sim_path) / "python"
    if python_path.exists() and str(python_path) not in sys.path:
        sys.path.insert(0, str(python_path))

def _resolve_franka_usd_path() -> str:
    override = os.environ.get("FRANKA_USD_PATH")
    if override:
        return override

    try:
        from omni.isaac.core.utils.nucleus import get_assets_root_path  # type: ignore

        assets_root = get_assets_root_path()
    except Exception:
        assets_root = ""

    if assets_root:
        return f"{assets_root}/Isaac/Robots/Franka/franka.usd"

    return "omniverse://localhost/NVIDIA/Assets/Isaac/4.0/Isaac/Robots/Franka/franka.usd"


def _create_simulation_app(headless: bool):
    return SimulationApp({"headless": headless})


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the two-Franka Isaac Sim scene.")
    parser.add_argument(
        "--scene",
        type=Path,
        default=SCENE_USD_PATH,
        help="Path to the USD scene to open.",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Launch Isaac Sim without a viewport.",
    )
    parser.add_argument(
        "--build-scene",
        action="store_true",
        help="Regenerate the USD scene before launching.",
    )
    args = parser.parse_args()

    _bootstrap_isaac_sim_path()

    simulation_app = _create_simulation_app(args.headless)
    try:
        scene_path = args.scene
        if args.build_scene or not scene_path.exists():
            scene_path = build_scene_usd(scene_path, _resolve_franka_usd_path())

        from omni.isaac.core import World  # type: ignore
        from omni.isaac.core.utils.extensions import enable_extension  # type: ignore
        from omni.isaac.core.utils.stage import open_stage  # type: ignore
    except Exception as exc:
        simulation_app.close()
        raise RuntimeError(
            "Isaac Sim Python modules are unavailable. "
            "Launch this script from an Isaac Sim Python environment."
        ) from exc

    try:
        if enable_extension is not None:
            try:
                enable_extension("omni.isaac.ros2_bridge")
            except Exception:
                pass

        if open_stage is None:
            raise RuntimeError("Isaac Sim stage loading API is unavailable.")

        open_stage(str(scene_path))

        # Give the stage a moment to finish loading before creating the World wrapper.
        for _ in range(10):
            simulation_app.update()

        world = World(stage_units_in_meters=1.0)
        world.reset()
        for _ in range(600):
            world.step(render=not args.headless)
    finally:
        simulation_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
