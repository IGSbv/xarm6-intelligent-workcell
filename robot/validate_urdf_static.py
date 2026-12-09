"""Dependency-free structural and rigid-inertia checks for xarm6.urdf."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
from build_xarm6_urdf import ORIGINAL, scalar_yaml


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "robot" / "processed" / "xarm6.urdf"
DYNAMICS_URDF = ROOT / "robot" / "processed" / "xarm6_dynamics.urdf"


def vec(raw: str) -> list[float]:
    values = [float(x) for x in raw.split()]
    if len(values) != 3 or not all(math.isfinite(x) for x in values):
        raise ValueError(f"not a finite three-vector: {raw}")
    return values


def eigenvalues_symmetric3(a: list[list[float]]) -> list[float]:
    """Jacobi diagonalization, sufficient for 3x3 symmetric tensors."""
    m = [row[:] for row in a]
    for _ in range(40):
        pairs = ((0, 1), (0, 2), (1, 2))
        p, q = max(pairs, key=lambda ij: abs(m[ij[0]][ij[1]]))
        if abs(m[p][q]) < 1e-15:
            break
        tau = (m[q][q] - m[p][p]) / (2.0 * m[p][q])
        t = math.copysign(1.0, tau) / (abs(tau) + math.sqrt(1.0 + tau*tau))
        c = 1.0 / math.sqrt(1.0 + t*t)
        s = t*c
        app, aqq, apq = m[p][p], m[q][q], m[p][q]
        m[p][p] = app - t*apq
        m[q][q] = aqq + t*apq
        m[p][q] = m[q][p] = 0.0
        for r in range(3):
            if r not in (p, q):
                arp, arq = m[r][p], m[r][q]
                m[r][p] = m[p][r] = c*arp - s*arq
                m[r][q] = m[q][r] = s*arp + c*arq
    return sorted(m[i][i] for i in range(3))


def main() -> None:
    tree = ET.parse(URDF)
    root = tree.getroot()
    links = {item.attrib["name"]: item for item in root.findall("link")}
    joints = root.findall("joint")
    active = [joint for joint in joints if joint.attrib["type"] == "revolute"]
    assert [joint.attrib["name"] for joint in active] == [f"joint{i}" for i in range(1, 7)]
    assert len(links) == 8 and len(active) == 6

    parent_of: dict[str, str] = {}
    for joint in joints:
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        assert parent in links and child in links
        assert child not in parent_of, f"duplicate parent for {child}"
        parent_of[child] = parent
        if joint.attrib["type"] == "revolute":
            axis = vec(joint.find("axis").attrib["xyz"])
            assert abs(sum(v*v for v in axis) - 1.0) < 1e-10
            limit = joint.find("limit").attrib
            assert float(limit["lower"]) < float(limit["upper"])
            assert float(limit["effort"]) > 0 and float(limit["velocity"]) > 0

    assert set(parent_of) == set(links) - {"world"}
    for link in links:
        node, seen = link, {link}
        while node in parent_of:
            node = parent_of[node]
            assert node not in seen, "cycle in robot joint tree"
            seen.add(node)
        assert node == "world", f"not attached to world: {link}"

    inertial_count = 0
    total_mass = 0.0
    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            assert name == "world"
            continue
        inertial_count += 1
        mass = float(inertial.find("mass").attrib["value"])
        assert math.isfinite(mass) and mass > 0, name
        total_mass += mass
        tensor = inertial.find("inertia").attrib
        xx, xy, xz = (float(tensor[k]) for k in ("ixx", "ixy", "ixz"))
        yy, yz, zz = (float(tensor[k]) for k in ("iyy", "iyz", "izz"))
        ev = eigenvalues_symmetric3([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        assert ev[0] > 0, f"inertia not positive definite for {name}: {ev}"
        assert ev[0] + ev[1] >= ev[2] - 1e-12, f"principal moments violate rigid-body triangle inequality for {name}: {ev}"

    assert inertial_count == 7
    mesh_paths = [entry.attrib["filename"] for entry in root.findall(".//mesh")]
    assert len(mesh_paths) == 14
    for relative in mesh_paths:
        assert not relative.startswith(("package://", "file://")), relative
        assert (URDF.parent / relative).is_file(), relative

    # Confirm the generated frame strings match the exact default kinematic
    # YAML values (including its 1.5708 precision), not a rounded DH rewrite.
    kinematics = scalar_yaml(ORIGINAL / "config/kinematics/default/xarm6_default_kinematics.yaml")["kinematics"]
    for i in range(1, 7):
        joint = root.find(f"joint[@name='joint{i}']")
        origin = joint.find("origin").attrib
        frame = kinematics[f"joint{i}"]
        expected_xyz = " ".join(format(frame[k], ".12g") for k in ("x", "y", "z"))
        expected_rpy = " ".join(format(frame[k], ".12g") for k in ("roll", "pitch", "yaw"))
        assert origin["xyz"] == expected_xyz and origin["rpy"] == expected_rpy
    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is not None:
            assert inertial.find("origin").attrib["rpy"] == "0 0 0"
        for geometry in (*link.findall("visual"), *link.findall("collision")):
            origin = geometry.find("origin").attrib
            assert origin["xyz"] == "0 0 0" and origin["rpy"] == "0 0 0"

    # The mesh-free dynamics URDF must preserve every link inertial and joint
    # field. Its only omissions are geometry and root material declarations.
    full_for_compare = ET.parse(URDF).getroot()
    dynamics_root = ET.parse(DYNAMICS_URDF).getroot()
    for material in list(full_for_compare.findall("material")):
        full_for_compare.remove(material)
    for link in full_for_compare.findall("link"):
        for geometry in list(link):
            if geometry.tag in {"visual", "collision"}:
                link.remove(geometry)
    def semantic(element: ET.Element) -> tuple:
        children = tuple(semantic(child) for child in element
                         if child.tag not in {"visual", "collision", "material"})
        return (element.tag, tuple(sorted(element.attrib.items())),
                (element.text or "").strip(), children)

    assert semantic(full_for_compare) == semantic(dynamics_root), \
        "mesh-free dynamics model differs in inertial or joint data"
    assert dynamics_root.findall(".//visual") == []
    assert dynamics_root.findall(".//collision") == []
    assert dynamics_root.findall(".//mesh") == []
    for link in root.findall("link"):
        for geometry in (*link.findall("visual"), *link.findall("collision")):
            origin = geometry.find("origin")
            assert origin.attrib["xyz"] == "0 0 0" and origin.attrib["rpy"] == "0 0 0"

    print(f"Static model checks passed: {len(links)} links, {len(active)} revolute joints, "
          f"{inertial_count} positive-mass links with physically valid inertia tensors, "
          f"{len(mesh_paths)} resolved mesh paths; mesh-free dynamics URDF matches all joint and "
          f"inertial data. Nominal rigid-body mass {total_mass:.5f} kg.")


if __name__ == "__main__":
    main()
