"""Expand the selected UFACTORY xArm6 model to a portable arm-only URDF.

The source Xacro and all data it consumes are kept in robot/original. This
small expander applies the default six-axis xArm6 macro arguments and parses
only the scalar YAML subset used by the vendor's kinematics/inertia/effort
files. It needs only Python's standard library and never modifies the source.
"""
from pathlib import Path
import math
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
ORIGINAL = ROOT / "robot" / "original" / "xarm_description"
DEST = ROOT / "robot" / "processed" / "xarm6.urdf"
DYNAMICS_DEST = ROOT / "robot" / "processed" / "xarm6_dynamics.urdf"


def scalar_yaml(path: Path) -> dict:
    """Parse the nested maps and numeric scalar values used in these files."""
    result: dict = {}
    stack: list[tuple[int, dict]] = [(-1, result)]
    for line in path.read_text(encoding="utf-8").splitlines():
        content = line.split("#", 1)[0].rstrip()
        if not content.strip() or ":" not in content:
            continue
        indent = len(content) - len(content.lstrip())
        key, raw = content.strip().split(":", 1)
        raw = raw.strip()
        while stack[-1][0] >= indent:
            stack.pop()
        parent = stack[-1][1]
        if not raw:
            child: dict = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            try:
                value = float(raw)
            except ValueError:
                value = raw
            parent[key] = value
    return result


def xyz(values: dict) -> str:
    return " ".join(format(values[k], ".12g") for k in ("x", "y", "z"))


def inertia_attrs(values: dict) -> dict[str, str]:
    return {k: format(values[k], ".12g") for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}


def make_link(name: str, mass: float, center: str, inertia: dict[str, str],
              visual: str, collision: str | None = None,
              material: str = "White", include_geometry: bool = True) -> ET.Element:
    link = ET.Element("link", {"name": name})
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", {"xyz": center, "rpy": "0 0 0"})
    ET.SubElement(inertial, "mass", {"value": format(mass, ".12g")})
    ET.SubElement(inertial, "inertia", inertia)
    if include_geometry:
        visual_el = ET.SubElement(link, "visual")
        ET.SubElement(visual_el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        geometry = ET.SubElement(visual_el, "geometry")
        ET.SubElement(geometry, "mesh", {"filename": f"../../robot/meshes/{visual}"})
        ET.SubElement(visual_el, "material", {"name": material})
        collision_el = ET.SubElement(link, "collision")
        ET.SubElement(collision_el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        geometry = ET.SubElement(collision_el, "geometry")
        collision = collision or visual
        ET.SubElement(geometry, "mesh", {"filename": f"../../robot/meshes/{collision}"})
    return link


def make_joint(name: str, parent: str, child: str, origin: dict,
               limits: tuple[float, float, float], revolute: bool) -> ET.Element:
    tag = "revolute" if revolute else "fixed"
    joint = ET.Element("joint", {"name": name, "type": tag})
    ET.SubElement(joint, "parent", {"link": parent})
    ET.SubElement(joint, "child", {"link": child})
    ET.SubElement(joint, "origin", {"xyz": xyz(origin), "rpy": " ".join(
        format(origin[k], ".12g") for k in ("roll", "pitch", "yaw"))})
    if revolute:
        ET.SubElement(joint, "axis", {"xyz": "0 0 1"})
        lo, hi, effort = limits
        ET.SubElement(joint, "limit", {"lower": format(lo, ".12g"),
                                        "upper": format(hi, ".12g"),
                                        "effort": format(effort, ".12g"),
                                        "velocity": "3.14"})
    return joint


def build_robot(include_geometry: bool) -> ET.Element:
    kin = scalar_yaml(ORIGINAL / "config/kinematics/default/xarm6_default_kinematics.yaml")["kinematics"]
    inertials = scalar_yaml(ORIGINAL / "config/link_inertial/xarm6_type6_HT_BR2.yaml")
    efforts = scalar_yaml(ORIGINAL / "config/xarm6/joint_limits.yaml")["joint_limits"]

    robot = ET.Element("robot", {"name": "xarm6"})
    if include_geometry:
        for material_name, rgba in (("White", "1 1 1 1"), ("Silver", "0.753 0.753 0.753 1")):
            material = ET.SubElement(robot, "material", {"name": material_name})
            ET.SubElement(material, "color", {"rgba": rgba})
    robot.append(ET.Element("link", {"name": "world"}))
    base_inertia = {"ixx": "0.00494875", "ixy": "-3.5e-06", "ixz": "1.25e-05",
                    "iyy": "0.00494174", "iyz": "1.67e-06", "izz": "0.002219"}
    robot.append(make_link("link_base", 2.7, "0 0 0.09103", base_inertia,
                           "xarm6/visual/link_base.stl", include_geometry=include_geometry))
    robot.append(make_joint("world_joint", "world", "link_base",
                            {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0},
                            (0, 0, 0), False))

    # This is the vendor macro's default, unrestricted xArm6 range. It agrees
    # with UFACTORY's xArm6 technical specification and manual.
    limits = [(-2*math.pi, 2*math.pi), (-2.059, 2.0944),
              (-3.927, 0.19198), (-2*math.pi, 2*math.pi),
              (-1.69297, math.pi), (-2*math.pi, 2*math.pi)]
    for i in range(1, 7):
        joint_key = f"joint{i}"
        link_name = f"link{i}"
        p = inertials[link_name]
        robot.append(make_link(
            link_name, p["mass"], xyz(p["origin"]), inertia_attrs(p["inertia"]),
            f"xarm6/visual/{link_name}.stl",
            "end_tool/collision/end_tool.stl" if i == 6 else None,
            "Silver" if i == 6 else "White",
            include_geometry,
        ))
        lo, hi = limits[i-1]
        robot.append(make_joint(f"joint{i}", "link_base" if i == 1 else f"link{i-1}",
                                link_name, kin[joint_key],
                                (lo, hi, efforts[joint_key]["max_effort"]), True))

    return robot


def write_robot(robot: ET.Element, destination: Path) -> None:
    ET.indent(robot, space="  ")
    destination.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(robot).write(destination, encoding="utf-8", xml_declaration=True)


def main() -> None:
    write_robot(build_robot(include_geometry=True), DEST)
    write_robot(build_robot(include_geometry=False), DYNAMICS_DEST)


if __name__ == "__main__":
    main()
