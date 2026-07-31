"""Replace Isaac-exported Franka meshes with franka_description assets."""

from pathlib import Path
import re
import xml.etree.ElementTree as ET


_ARM_LINK_PATTERN = re.compile(r"^(?:left|right)_panda_link([0-7])$")
_HAND_LINK_PATTERN = re.compile(r"^(?:left|right)_panda_hand$")
_FINGER_LINK_PATTERN = re.compile(
    r"^(?:left|right)_panda_(?:leftfinger|rightfinger)$"
)


def _mesh_uri(path: Path) -> str:
    if not path.is_file():
        raise FileNotFoundError(f"Franka mesh does not exist: {path}")
    return path.resolve().as_uri()


def _set_meshes(link: ET.Element, tag: str, mesh_uri: str) -> int:
    meshes = link.findall(f"{tag}/geometry/mesh")
    if not meshes:
        raise ValueError(
            f"Expected a {tag} mesh on Franka link {link.get('name')!r}"
        )

    for mesh in meshes:
        mesh.set("filename", mesh_uri)
        # franka_description meshes use metres. Isaac's exported OBJ meshes use
        # centimetres, so their scale must not be retained.
        mesh.attrib.pop("scale", None)
    return len(meshes)


def remove_link_visual_origin(urdf_path: Path, link_name: str) -> None:
    """Remove the origin from one exported URDF link's visual element."""

    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(urdf_path, parser=parser)
    matching_links = [
        link
        for link in tree.getroot().findall("link")
        if link.get("name") == link_name
    ]
    if len(matching_links) != 1:
        raise ValueError(
            f"Expected exactly one URDF link named {link_name!r}; "
            f"found {len(matching_links)}"
        )

    visuals = matching_links[0].findall("visual")
    if len(visuals) != 1:
        raise ValueError(
            f"Expected exactly one visual on URDF link {link_name!r}; "
            f"found {len(visuals)}"
        )

    origin = visuals[0].find("origin")
    if origin is not None:
        visuals[0].remove(origin)

    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)


def set_joint_origin_xyz(
    urdf_path: Path,
    joint_name: str,
    xyz: tuple[float, float, float],
) -> None:
    """Override one exported URDF joint's XYZ origin while preserving RPY."""

    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(urdf_path, parser=parser)
    matching_joints = [
        joint
        for joint in tree.getroot().findall("joint")
        if joint.get("name") == joint_name
    ]
    if len(matching_joints) != 1:
        raise ValueError(
            f"Expected exactly one URDF joint named {joint_name!r}; "
            f"found {len(matching_joints)}"
        )

    origin = matching_joints[0].find("origin")
    if origin is None:
        raise ValueError(f"URDF joint {joint_name!r} has no origin")

    origin.set("xyz", " ".join(f"{value:g}" for value in xyz))

    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)


def use_franka_description_meshes(
    urdf_path: Path, description_dir: Path
) -> int:
    """Rewrite both arms to use canonical FR3 and white-hand mesh assets.

    The exporter-generated visual/collision origins are intentionally retained:
    they transform canonical Franka mesh coordinates into the link frames used
    by the Isaac Sim USD model.

    The white-hand package has no dedicated finger collision mesh. Its detailed
    finger DAE is therefore used for both rendering and collision checking.
    """

    arm_mesh_dir = description_dir / "meshes" / "robots" / "fr3"
    hand_mesh_dir = (
        description_dir / "meshes" / "robot_ee" / "franka_hand_white"
    )

    arm_visuals = [
        _mesh_uri(arm_mesh_dir / "visual" / f"link{index}.dae")
        for index in range(8)
    ]
    arm_collisions = [
        _mesh_uri(arm_mesh_dir / "collision" / f"link{index}.stl")
        for index in range(8)
    ]
    hand_visual = _mesh_uri(hand_mesh_dir / "visual" / "hand.dae")
    hand_collision = _mesh_uri(hand_mesh_dir / "collision" / "hand.stl")
    finger_visual = _mesh_uri(hand_mesh_dir / "visual" / "finger.dae")

    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(urdf_path, parser=parser)
    root = tree.getroot()

    rewritten = 0
    matched_links = set()
    for link in root.findall("link"):
        link_name = link.get("name", "")
        arm_match = _ARM_LINK_PATTERN.fullmatch(link_name)
        if arm_match:
            index = int(arm_match.group(1))
            rewritten += _set_meshes(link, "visual", arm_visuals[index])
            rewritten += _set_meshes(link, "collision", arm_collisions[index])
            matched_links.add(link_name)
        elif _HAND_LINK_PATTERN.fullmatch(link_name):
            rewritten += _set_meshes(link, "visual", hand_visual)
            rewritten += _set_meshes(link, "collision", hand_collision)
            matched_links.add(link_name)
        elif _FINGER_LINK_PATTERN.fullmatch(link_name):
            rewritten += _set_meshes(link, "visual", finger_visual)
            rewritten += _set_meshes(link, "collision", finger_visual)
            matched_links.add(link_name)

    expected_links = {
        *(f"{side}_panda_link{index}" for side in ("left", "right") for index in range(8)),
        *(f"{side}_panda_hand" for side in ("left", "right")),
        *(
            f"{side}_panda_{finger}"
            for side in ("left", "right")
            for finger in ("leftfinger", "rightfinger")
        ),
    }
    missing_links = sorted(expected_links - matched_links)
    if missing_links:
        raise ValueError(
            "Cannot replace Franka meshes; expected links are missing: "
            + ", ".join(missing_links)
        )

    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)
    return rewritten
