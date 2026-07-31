"""Generate and validate the combined dual-FR3 URDF and SRDF."""

from __future__ import annotations

import argparse
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    from env.config import (
        FRANKA_DESCRIPTION_DIR,
        PRISMATIC_FR3_DUO_SRDF,
        PRISMATIC_FR3_DUO_SRDF_XACRO,
        PRISMATIC_FR3_DUO_URDF,
        PRISMATIC_FR3_DUO_URDF_XACRO,
        ROS_PYTHON_PATHS,
        ROS_VERSION,
        XACRO_EXECUTABLE,
    )
except ModuleNotFoundError:
    from config import (  # type: ignore[no-redef]
        FRANKA_DESCRIPTION_DIR,
        PRISMATIC_FR3_DUO_SRDF,
        PRISMATIC_FR3_DUO_SRDF_XACRO,
        PRISMATIC_FR3_DUO_URDF,
        PRISMATIC_FR3_DUO_URDF_XACRO,
        ROS_PYTHON_PATHS,
        ROS_VERSION,
        XACRO_EXECUTABLE,
    )


def _xacro_environment(prefix: Path) -> dict[str, str]:
    marker = prefix / "share/ament_index/resource_index/packages/franka_description"
    package_link = prefix / "share/franka_description"
    marker.parent.mkdir(parents=True)
    marker.write_text(str(prefix), encoding="utf-8")
    package_link.parent.mkdir(parents=True, exist_ok=True)
    package_link.symlink_to(FRANKA_DESCRIPTION_DIR.resolve(), target_is_directory=True)

    environment = os.environ.copy()
    environment.pop("PYTHONHOME", None)
    existing_prefixes = environment.get("AMENT_PREFIX_PATH", "")
    environment["AMENT_PREFIX_PATH"] = os.pathsep.join(
        value
        for value in (str(prefix), f"/opt/ros/{ROS_VERSION}", existing_prefixes)
        if value
    )
    environment["PYTHONPATH"] = os.pathsep.join(ROS_PYTHON_PATHS)
    return environment


def _expand(source: Path, output: Path, environment: dict[str, str]) -> None:
    if not source.is_file():
        raise FileNotFoundError(f"Xacro source does not exist: {source}")
    output.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            str(XACRO_EXECUTABLE),
            str(source.resolve()),
            "robot_types:=['fr3','fr3']",
            "arm_prefixes:=['left','right']",
            "hand:=true",
            "ee_id:=franka_hand",
            "-o",
            str(output.resolve()),
        ],
        cwd=source.parent,
        check=True,
        env=environment,
    )


def _duplicates(elements: list[ET.Element]) -> set[str]:
    names = [element.get("name", "") for element in elements]
    return {name for name in names if name and names.count(name) > 1}


def validate_urdf(path: Path) -> None:
    root = ET.parse(path).getroot()
    if root.tag != "robot" or root.get("name") != "prismatic_fr3_duo":
        raise RuntimeError(f"Unexpected URDF root in {path}")

    links = root.findall("link")
    joints = root.findall("joint")
    duplicate_links = _duplicates(links)
    duplicate_joints = _duplicates(joints)
    if duplicate_links or duplicate_joints:
        raise RuntimeError(
            f"Duplicate URDF names: links={duplicate_links}, joints={duplicate_joints}"
        )

    link_names = {link.get("name") for link in links}
    joint_names = {joint.get("name") for joint in joints}
    required_links = {
        "rail_link",
        "base_link",
        "left_fr3_link0",
        "left_fr3_hand",
        "right_fr3_link0",
        "right_fr3_hand",
    }
    required_joints = {
        "base_slider_joint",
        "left_base_joint",
        "right_base_joint",
        *(f"{side}_fr3_joint{index}" for side in ("left", "right") for index in range(1, 8)),
    }
    missing = (required_links - link_names) | (required_joints - joint_names)
    if missing:
        raise RuntimeError(f"Generated URDF is missing: {sorted(missing)}")

    children = {
        child.get("link")
        for joint in joints
        if (child := joint.find("child")) is not None
    }
    roots = link_names - children
    if roots != {"rail_link"}:
        raise RuntimeError(f"URDF must have only rail_link as its root; found {roots}")


def validate_srdf(path: Path) -> None:
    root = ET.parse(path).getroot()
    if root.tag != "robot" or root.get("name") != "prismatic_fr3_duo":
        raise RuntimeError(f"Unexpected SRDF root in {path}")
    ready_states = root.findall("./group_state[@name='ready']")
    ready_joints = {
        joint.get("name")
        for state in ready_states
        for joint in state.findall("joint")
    }
    expected = {
        f"{side}_fr3_joint{index}"
        for side in ("left", "right")
        for index in range(1, 8)
    }
    if ready_joints != expected:
        raise RuntimeError(
            f"SRDF ready state does not contain exactly the 14 FR3 joints: "
            f"missing={sorted(expected - ready_joints)}, "
            f"extra={sorted(ready_joints - expected)}"
        )


def generate_models(
    urdf_xacro: Path = PRISMATIC_FR3_DUO_URDF_XACRO,
    srdf_xacro: Path = PRISMATIC_FR3_DUO_SRDF_XACRO,
    urdf_output: Path = PRISMATIC_FR3_DUO_URDF,
    srdf_output: Path = PRISMATIC_FR3_DUO_SRDF,
) -> tuple[Path, Path]:
    if not XACRO_EXECUTABLE.is_file():
        raise FileNotFoundError(f"xacro executable does not exist: {XACRO_EXECUTABLE}")
    with tempfile.TemporaryDirectory(prefix="dual_fr3_xacro_") as directory:
        environment = _xacro_environment(Path(directory))
        _expand(urdf_xacro, urdf_output, environment)
        _expand(srdf_xacro, srdf_output, environment)
    validate_urdf(urdf_output)
    validate_srdf(srdf_output)
    return urdf_output.resolve(), srdf_output.resolve()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf-xacro", type=Path, default=PRISMATIC_FR3_DUO_URDF_XACRO)
    parser.add_argument("--srdf-xacro", type=Path, default=PRISMATIC_FR3_DUO_SRDF_XACRO)
    parser.add_argument("--urdf-output", type=Path, default=PRISMATIC_FR3_DUO_URDF)
    parser.add_argument("--srdf-output", type=Path, default=PRISMATIC_FR3_DUO_SRDF)
    args = parser.parse_args()
    urdf, srdf = generate_models(
        args.urdf_xacro, args.srdf_xacro, args.urdf_output, args.srdf_output
    )
    print(f"Generated URDF: {urdf}")
    print(f"Generated SRDF: {srdf}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
