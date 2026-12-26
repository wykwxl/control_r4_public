#!/usr/bin/env python3
"""Generate the R4-1 MuJoCo model from parameter/small CAD data."""

from __future__ import annotations

import csv
import hashlib
import importlib.util
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zipfile
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


R41_DIR = Path(__file__).resolve().parent
MODELS_DIR = R41_DIR.parent
SOURCE_DIR = MODELS_DIR / "parameter" / "small" / "2-未装电源安装板"
SOURCE_XML = SOURCE_DIR / "装配体2.xml"
FULL_SOURCE_XML = MODELS_DIR / "parameter" / "small" / "1" / "装配体2.xml"
BOM_WORKBOOK = MODELS_DIR / "parameter" / "small" / "装配体2 物料明细表.XLSX"
MESH_DIR = R41_DIR / "meshes"
REFERENCE_GENERATOR = MODELS_DIR / "r4" / "generate_r4.py"
MESH_RECIPE = "gmsh-binary-stl-v1:min0.8:max5.0:curvature12"
MUJOCO_MAX_STL_FACES = 200_000
MOTOR_SHAFT_AXIS = np.array([-1.0, 0.0, 0.0])


@dataclass
class JointFrame:
    """A joint frame expressed in the CAD/world frame at q=0."""

    origin: np.ndarray
    rotation: np.ndarray


def load_reference_generator():
    spec = importlib.util.spec_from_file_location("climbrobo_r4_reference_generator", REFERENCE_GENERATOR)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load reference generator: {REFERENCE_GENERATOR}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


ref = load_reference_generator()

MESH_FILENAMES = {
    "111": "chassis_111.stl",
    "IM6014": "im6014.stl",
    "Mirror_P-LG-07": "mirror_p_lg_07.stl",
    "P-LG-01": "p_lg_01.stl",
    "P-LG-02": "p_lg_02.stl",
    "P-LG-03": "p_lg_03.stl",
    "P-LG-06": "p_lg_06.stl",
    "P-LG-07": "p_lg_07.stl",
    "P-LG-09": "p_lg_09.stl",
    "P-LG-10-x": "p_lg_10_x.stl",
    "P-LG-11-x": "p_lg_11_x.stl",
    "P-TY-05": "p_ty_05.stl",
    "P-XP-01": "p_xp_01.stl",
    "XRU 1008.step": "xru_1008.stl",
    "XX-01": "xx_01.stl",
    "XX-02": "xx_02.stl",
    "零件1": "chassis_part_1.stl",
    "零件2": "chassis_part_2.stl",
    "零件3": "chassis_part_3.stl",
}
MESH_ASSET_NAMES = {
    name: "mesh_" + filename.removesuffix(".stl")
    for name, filename in MESH_FILENAMES.items()
}

# Per-piece masses from the supplied BOM. P-BD-02 is intentionally absent:
# its BOM row says "暂时不装" and the selected source assembly omits it.
BOM_MASS_KG = {
    "111": 1.400,
    "IM6014": 0.515,
    "P-LG-01": 0.03687,
    "P-LG-02": 0.08303,
    "P-TY-05": 0.01552,
    "P-LG-06": 0.05387,
    "P-LG-07": 0.096972,
    "P-LG-09": 0.03627,
    "XRU 1008.step": 0.120,
    "P-LG-10-x": 0.03305,
    "P-LG-11-x": 0.04131,
    "P-XP-01": 0.10397,
    "XX-01": 0.145,
    "XX-02": 0.00644,
    "P-LG-03": 0.08303,
    "Mirror_P-LG-07": 0.096972,
    "零件1": 0.55287,
    "零件2": 0.27767,
    "零件3": 0.00499,
}
BOM_QUANTITY = {
    "111": 1,
    "IM6014": 16,
    "P-LG-01": 4,
    "P-LG-02": 2,
    "P-TY-05": 8,
    "P-LG-06": 4,
    "P-LG-07": 2,
    "P-LG-09": 4,
    "XRU 1008.step": 4,
    "P-LG-10-x": 4,
    "P-LG-11-x": 4,
    "P-XP-01": 4,
    "XX-01": 4,
    "XX-02": 4,
    "P-LG-03": 2,
    "Mirror_P-LG-07": 2,
    "零件1": 1,
    "零件2": 1,
    "零件3": 4,
}


@dataclass
class R41Leg:
    name: str
    source_root: str
    frames: tuple[JointFrame, JointFrame, JointFrame, JointFrame]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def workbook_rows() -> dict[str, tuple[int, float, str]]:
    ns = {"x": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
    with zipfile.ZipFile(BOM_WORKBOOK) as archive:
        shared_root = ET.fromstring(archive.read("xl/sharedStrings.xml"))
        shared = ["".join(item.itertext()) for item in shared_root.findall("x:si", ns)]
        sheet = ET.fromstring(archive.read("xl/worksheets/sheet1.xml"))

    result: dict[str, tuple[int, float, str]] = {}
    for row in sheet.findall(".//x:sheetData/x:row", ns):
        values: dict[str, str] = {}
        for cell in row.findall("x:c", ns):
            column = "".join(ch for ch in cell.attrib["r"] if ch.isalpha())
            raw = cell.findtext("x:v", namespaces=ns)
            if raw is None:
                continue
            values[column] = shared[int(raw)] if cell.attrib.get("t") == "s" else raw
        name = values.get("C")
        if name and "D" in values and "F" in values:
            try:
                quantity = int(float(values["D"]))
                mass = float(values["F"]) / 1000.0
            except ValueError:
                continue
            result[name] = (quantity, mass, values.get("H", ""))
    return result


def verify_bom(parts: dict[str, ref.Part], instances: list[ref.Instance]) -> None:
    rows = workbook_rows()
    for name, expected_mass in BOM_MASS_KG.items():
        if name not in rows:
            raise RuntimeError(f"BOM is missing {name}")
        quantity, mass, _ = rows[name]
        if quantity != BOM_QUANTITY[name] or abs(mass - expected_mass) > 1e-9:
            raise RuntimeError(
                f"BOM changed for {name}: quantity={quantity}, mass={mass}; "
                f"expected {BOM_QUANTITY[name]}, {expected_mass}"
            )
    if rows.get("P-BD-02", (0, 0.0, ""))[2] != "暂时不装":
        raise RuntimeError("BOM no longer marks P-BD-02 as 暂时不装")
    if set(parts) != set(MESH_FILENAMES):
        raise RuntimeError(
            f"Source parts differ from the R4-1 mesh map: "
            f"missing={sorted(set(MESH_FILENAMES) - set(parts))}, "
            f"extra={sorted(set(parts) - set(MESH_FILENAMES))}"
        )
    counts = {name: 0 for name in parts}
    for instance in instances:
        if instance.part_name:
            counts[instance.part_name] += 1
    if counts != BOM_QUANTITY:
        raise RuntimeError(f"Source instance counts do not match BOM: {counts}")


def gmsh_executable() -> str:
    configured = os.environ.get("GMSH")
    if configured:
        path = Path(configured)
        if path.is_file() and os.access(path, os.X_OK):
            return str(path)
        raise RuntimeError(f"GMSH is not executable: {configured}")
    found = shutil.which("gmsh")
    if found:
        return found
    raise RuntimeError(
        "gmsh is required only when STEP sources are newer than the delivered meshes; "
        "install gmsh or set GMSH=/path/to/gmsh"
    )


def binary_stl_triangles(path: Path) -> int:
    if path.stat().st_size < 84:
        raise RuntimeError(f"Invalid binary STL: {path}")
    with path.open("rb") as stream:
        stream.seek(80)
        count = struct.unpack("<I", stream.read(4))[0]
    if path.stat().st_size != 84 + 50 * count:
        raise RuntimeError(f"Unexpected STL size/triangle count: {path}")
    return count


def convert_step_meshes(parts: dict[str, ref.Part]) -> dict[str, int]:
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    recipe_path = MESH_DIR / ".mesh_recipe"
    regenerate_all = (
        not recipe_path.is_file()
        or recipe_path.read_text(encoding="utf-8").strip() != MESH_RECIPE
    )
    converter: str | None = None
    counts: dict[str, int] = {}
    for part_name, target_name in MESH_FILENAMES.items():
        if part_name not in parts:
            raise RuntimeError(f"Source XML is missing part {part_name}")
        source = SOURCE_DIR / f"{part_name}_默认_sldprt.STEP"
        target = MESH_DIR / target_name
        if not source.is_file():
            raise RuntimeError(f"Missing STEP source: {source}")
        regenerate = regenerate_all or not target.exists() or target.stat().st_mtime < source.stat().st_mtime
        if not regenerate and binary_stl_triangles(target) > MUJOCO_MAX_STL_FACES:
            regenerate = True
        if regenerate:
            converter = converter or gmsh_executable()
            with tempfile.NamedTemporaryFile(suffix=".stl", dir=MESH_DIR, delete=False) as temp:
                temporary = Path(temp.name)
            try:
                subprocess.run(
                    [
                        converter,
                        str(source),
                        "-2",
                        "-format",
                        "stl",
                        "-bin",
                        "-setnumber",
                        "Mesh.MeshSizeMin",
                        "0.8",
                        "-setnumber",
                        "Mesh.MeshSizeMax",
                        "5.0",
                        "-setnumber",
                        "Mesh.MeshSizeFromCurvature",
                        "12",
                        "-o",
                        str(temporary),
                        "-v",
                        "1",
                    ],
                    check=True,
                )
                binary_stl_triangles(temporary)
                temporary.replace(target)
            finally:
                temporary.unlink(missing_ok=True)
        counts[part_name] = binary_stl_triangles(target)
        if counts[part_name] > MUJOCO_MAX_STL_FACES:
            raise RuntimeError(
                f"Mesh {target} has {counts[part_name]} faces; MuJoCo allows at most "
                f"{MUJOCO_MAX_STL_FACES}"
            )
    recipe_path.write_text(MESH_RECIPE + "\n", encoding="utf-8")
    return counts


@lru_cache(maxsize=None)
def part_vertices(part_name: str) -> np.ndarray:
    path = MESH_DIR / MESH_FILENAMES[part_name]
    count = binary_stl_triangles(path)
    vertices = np.empty((count * 3, 3), dtype=float)
    with path.open("rb") as stream:
        stream.seek(84)
        for triangle in range(count):
            values = struct.unpack("<12fH", stream.read(50))
            vertices[3 * triangle : 3 * triangle + 3] = np.asarray(values[3:12]).reshape(3, 3)
    return vertices * 0.001


def target_mass(part: ref.Part) -> float:
    return BOM_MASS_KG[part.name]


@lru_cache(maxsize=1)
def motor_geometry_center() -> np.ndarray:
    """Return the IM6014 mesh bounding-box center in motor-local coordinates."""
    vertices = part_vertices("IM6014")
    return 0.5 * (vertices.min(axis=0) + vertices.max(axis=0))


def direct_child(instances: list[ref.Instance], prefix: tuple[str, ...], uid: str) -> ref.Instance:
    matches = [
        item
        for item in instances
        if len(item.path) == len(prefix) + 1 and item.path[: len(prefix)] == prefix and item.uid == uid
    ]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one child {prefix + (uid,)}, found {len(matches)}")
    return matches[0]


def descendants(instances: list[ref.Instance], prefix: tuple[str, ...]) -> list[ref.Instance]:
    return [
        item
        for item in instances
        if item.part_name and item.path[: len(prefix)] == prefix
    ]


def motor_joint_frame(
    motor: ref.Instance,
    preferred_axis: np.ndarray,
    x_reference: np.ndarray,
) -> JointFrame:
    """Build a right-handed frame whose local +Z is the motor shaft axis."""
    motor_rotation = motor.transform[:3, :3]
    origin = motor_rotation @ motor_geometry_center() + motor.transform[:3, 3]
    z_axis = motor_rotation @ MOTOR_SHAFT_AXIS
    z_axis /= np.linalg.norm(z_axis)
    # A shaft line has no intrinsic sign. Preserve the established controller
    # convention (+Z for J1/J3, +X for J2/J4) when choosing local +Z.
    if np.dot(z_axis, preferred_axis) < 0.0:
        z_axis *= -1.0
    # Match the V2-R1-3 motor-frame convention.  Vertical J1/J3 frames use
    # world +X as their transverse reference; horizontal J2/J4 frames use
    # world +Y.  Projection preserves small real CAD mounting-angle errors.
    x_axis = x_reference.copy()
    x_axis -= np.dot(x_axis, z_axis) * z_axis
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    rotation = np.column_stack((x_axis, y_axis, z_axis))
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9):
        raise RuntimeError(f"Invalid joint frame for motor {'/'.join(motor.path)}")
    if np.linalg.det(rotation) < 1.0 - 1e-9:
        raise RuntimeError(f"Left-handed joint frame for motor {'/'.join(motor.path)}")
    return JointFrame(origin=origin, rotation=rotation)


def relative_pose(parent: JointFrame, child: JointFrame) -> tuple[np.ndarray, np.ndarray]:
    rotation = parent.rotation.T @ child.rotation
    position = parent.rotation.T @ (child.origin - parent.origin)
    return position, rotation


def make_groups(parts: dict[str, ref.Part], instances: list[ref.Instance]):
    specifications = [
        ("front_left", "Leg_L-2", True),
        ("front_right", "Leg_R-3", False),
        ("rear_left", "Leg_L-3", True),
        ("rear_right", "Leg_R-1", False),
    ]
    legs: list[R41Leg] = []
    groups: dict[str, list[ref.Instance]] = {
        "base": [item for item in instances if item.part_name and len(item.path) == 1]
    }
    foot_parts = {"P-LG-10-x", "P-LG-11-x", "P-XP-01", "XX-01", "XX-02"}

    for name, root_uid, mirrored in specifications:
        prefix = (root_uid,)
        root_matches = [item for item in instances if item.path == prefix]
        if len(root_matches) != 1:
            raise RuntimeError(f"Expected one leg assembly {root_uid}")
        j1_assembly = direct_child(instances, prefix, "A-J1-1")
        j2_uid = "A-J2-MIR-1" if mirrored else "A-J2-1"
        distal_uid = "A-J3-J4-mir-1" if mirrored else "A-J3-J4-1"
        j2_assembly = direct_child(instances, prefix, j2_uid)
        distal_assembly = direct_child(instances, prefix, distal_uid)
        link2_part = direct_child(instances, prefix, "P-LG-06-1")

        # Use each physical motor's mesh center and shaft direction, not an
        # assembly-level inferred point. In particular J2 and J3 are separate
        # motors and therefore have separate joint origins and frames.
        motors = (
            direct_child(instances, j1_assembly.path, "IM6014-1"),
            direct_child(instances, j2_assembly.path, "IM6014-1"),
            direct_child(instances, distal_assembly.path, "IM6014-3" if mirrored else "IM6014-1"),
            direct_child(instances, distal_assembly.path, "IM6014-4" if mirrored else "IM6014-2"),
        )
        preferred_axes = (
            np.array([0.0, 0.0, 1.0]),
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
            np.array([1.0, 0.0, 0.0]),
        )
        x_references = (
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
        )
        frames = tuple(
            motor_joint_frame(motor, preferred_axis, x_reference)
            for motor, preferred_axis, x_reference in zip(
                motors, preferred_axes, x_references
            )
        )
        if np.linalg.norm(frames[2].origin - frames[1].origin) < 0.01:
            raise RuntimeError(f"{name} J2 and J3 motor axes unexpectedly overlap")
        leg = R41Leg(
            name=name,
            source_root=root_uid,
            frames=frames,
        )
        legs.append(leg)

        groups["base"] += descendants(instances, j1_assembly.path)
        groups[f"{name}_link1"] = descendants(instances, j2_assembly.path)
        groups[f"{name}_link2"] = [link2_part]
        distal = descendants(instances, distal_assembly.path)
        groups[f"{name}_link3"] = [item for item in distal if item.part_name not in foot_parts]
        groups[f"{name}_link4"] = [item for item in distal if item.part_name in foot_parts]

    assigned = [item.path for group in groups.values() for item in group]
    source_parts = [item.path for item in instances if item.part_name]
    if len(assigned) != len(set(assigned)) or set(assigned) != set(source_parts):
        missing = sorted(set(source_parts) - set(assigned))
        duplicate_count = len(assigned) - len(set(assigned))
        raise RuntimeError(f"CAD body grouping mismatch; missing={missing}, duplicates={duplicate_count}")
    return legs, groups


def aggregate_inertia_in_frame(
    components: list[ref.Instance],
    parts: dict[str, ref.Part],
    frame: JointFrame,
) -> tuple[float, np.ndarray, np.ndarray]:
    entries = []
    for component in components:
        part = parts[component.part_name]
        mass = target_mass(part)
        component_rotation = component.transform[:3, :3]
        center_world = component_rotation @ part.center + component.transform[:3, 3]
        center = frame.rotation.T @ (center_world - frame.origin)
        inertia_world = component_rotation @ (part.inertia * (mass / part.source_mass)) @ component_rotation.T
        inertia = frame.rotation.T @ inertia_world @ frame.rotation
        entries.append((mass, center, inertia))
    mass = sum(entry[0] for entry in entries)
    center = sum(entry[0] * entry[1] for entry in entries) / mass
    inertia = np.zeros((3, 3))
    for component_mass, component_center, component_inertia in entries:
        offset = component_center - center
        inertia += component_inertia + component_mass * (
            np.dot(offset, offset) * np.eye(3) - np.outer(offset, offset)
        )
    eigenvalues = np.linalg.eigvalsh(inertia)
    if eigenvalues[0] <= 0.0 or eigenvalues[0] + eigenvalues[1] < eigenvalues[2] - 1e-9:
        raise RuntimeError(f"Invalid aggregate inertia eigenvalues: {eigenvalues}")
    return mass, center, inertia


def inertial_element_in_frame(
    body: ET.Element,
    components: list[ref.Instance],
    parts: dict[str, ref.Part],
    frame: JointFrame,
) -> float:
    mass, center, inertia = aggregate_inertia_in_frame(components, parts, frame)
    ET.SubElement(
        body,
        "inertial",
        pos=ref.fmt_vec(center),
        mass=ref.fmt(mass),
        fullinertia=ref.fmt_vec(
            [inertia[0, 0], inertia[1, 1], inertia[2, 2], inertia[0, 1], inertia[0, 2], inertia[1, 2]]
        ),
    )
    return mass


def add_visuals_in_frame(
    body: ET.Element,
    components: list[ref.Instance],
    parts: dict[str, ref.Part],
    frame: JointFrame,
    prefix: str,
) -> None:
    counts: dict[str, int] = {}
    for component in sorted(components, key=lambda item: item.path):
        part = parts[component.part_name]
        counts[part.name] = counts.get(part.name, 0) + 1
        safe_part = re.sub(r"[^a-z0-9]+", "_", part.name.lower()).strip("_")
        local_position = frame.rotation.T @ (component.transform[:3, 3] - frame.origin)
        local_rotation = frame.rotation.T @ component.transform[:3, :3]
        ET.SubElement(
            body,
            "geom",
            name=f"cad_{prefix}_{safe_part}_{counts[part.name]}",
            type="mesh",
            mesh=MESH_ASSET_NAMES[part.name],
            pos=ref.fmt_vec(local_position),
            quat=ref.fmt_vec(ref.rotation_quaternion(local_rotation)),
            rgba=ref.fmt_vec(part.rgba),
            contype="0",
            conaffinity="0",
            group="2",
            mass="0",
        )


def add_child_body(
    parent: ET.Element,
    name: str,
    frame: JointFrame,
    parent_frame: JointFrame | None,
) -> ET.Element:
    if parent_frame is None:
        position = frame.origin
        rotation = frame.rotation
    else:
        position, rotation = relative_pose(parent_frame, frame)
    return ET.SubElement(
        parent,
        "body",
        name=name,
        pos=ref.fmt_vec(position),
        quat=ref.fmt_vec(ref.rotation_quaternion(rotation)),
    )


def local_point(frame: JointFrame, point: np.ndarray) -> np.ndarray:
    return frame.rotation.T @ (point - frame.origin)


def add_frame_site(
    parent: ET.Element,
    name: str,
    position: np.ndarray,
    rotation: np.ndarray,
) -> None:
    """Expose a joint frame exactly as V2-R1-3 does: relative pos + quat."""
    ET.SubElement(
        parent,
        "site",
        name=name,
        type="sphere",
        size="0.004",
        pos=ref.fmt_vec(position),
        quat=ref.fmt_vec(ref.rotation_quaternion(rotation)),
        rgba="0.2 0.8 1 0.65",
    )


def add_leg(base: ET.Element, leg: R41Leg, groups, parts) -> tuple[float, np.ndarray]:
    j1, j2, j3, j4 = leg.frames
    add_frame_site(base, f"{leg.name}_j1_frame", j1.origin, j1.rotation)
    link1 = add_child_body(base, f"{leg.name}_link_1", j1, None)
    ET.SubElement(
        link1,
        "joint",
        name=f"{leg.name}_j1",
        type="hinge",
        pos="0 0 0",
        axis="0 0 1",
        range="-90 90",
    )
    mass = inertial_element_in_frame(link1, groups[f"{leg.name}_link1"], parts, j1)
    add_visuals_in_frame(link1, groups[f"{leg.name}_link1"], parts, j1, f"{leg.name}_link1")
    j2_in_j1, r2_in_j1 = relative_pose(j1, j2)
    ref.add_proxy_capsule(link1, f"proxy_{leg.name}_link_1", j2_in_j1, 0.035)
    add_frame_site(link1, f"{leg.name}_j2_frame", j2_in_j1, r2_in_j1)

    link2 = add_child_body(link1, f"{leg.name}_link_2", j2, j1)
    ET.SubElement(
        link2,
        "joint",
        name=f"{leg.name}_j2",
        type="hinge",
        pos="0 0 0",
        axis="0 0 1",
        range="-70 70",
    )
    mass += inertial_element_in_frame(link2, groups[f"{leg.name}_link2"], parts, j2)
    add_visuals_in_frame(link2, groups[f"{leg.name}_link2"], parts, j2, f"{leg.name}_link2")
    j3_in_j2, r3_in_j2 = relative_pose(j2, j3)
    ref.add_proxy_capsule(link2, f"proxy_{leg.name}_link_2", j3_in_j2, 0.035)
    add_frame_site(link2, f"{leg.name}_j3_frame", j3_in_j2, r3_in_j2)

    link3 = add_child_body(link2, f"{leg.name}_link_3", j3, j2)
    ET.SubElement(
        link3,
        "joint",
        name=f"{leg.name}_j3",
        type="hinge",
        pos="0 0 0",
        axis="0 0 1",
        range="-90 90",
    )
    mass += inertial_element_in_frame(link3, groups[f"{leg.name}_link3"], parts, j3)
    add_visuals_in_frame(link3, groups[f"{leg.name}_link3"], parts, j3, f"{leg.name}_link3")
    j4_in_j3, r4_in_j3 = relative_pose(j3, j4)
    ref.add_proxy_capsule(link3, f"proxy_{leg.name}_link_3", j4_in_j3, 0.035)
    add_frame_site(link3, f"{leg.name}_j4_frame", j4_in_j3, r4_in_j3)

    foot = add_child_body(link3, f"{leg.name}_foot", j4, j3)
    ET.SubElement(
        foot,
        "joint",
        name=f"{leg.name}_j4",
        type="hinge",
        pos="0 0 0",
        axis="0 0 1",
        range="-90 90",
    )
    mass += inertial_element_in_frame(foot, groups[f"{leg.name}_link4"], parts, j4)
    add_visuals_in_frame(foot, groups[f"{leg.name}_link4"], parts, j4, f"{leg.name}_foot")

    minimum, maximum = ref.foot_bounds(groups[f"{leg.name}_link4"])
    center = 0.5 * (minimum + maximum)
    half_size = 0.5 * (maximum - minimum)
    contact_half_size = np.array([
        max(0.002, half_size[0] - 0.003),
        max(0.002, half_size[1] - 0.003),
        max(0.002, half_size[2]),
    ])
    local_center = local_point(j4, center)
    ref.add_proxy_capsule(foot, f"proxy_{leg.name}_foot", local_center, 0.026)
    ET.SubElement(
        foot,
        "geom",
        name=f"{leg.name}_sole_contact",
        type="box",
        pos=ref.fmt_vec(local_center),
        quat=ref.fmt_vec(ref.rotation_quaternion(j4.rotation.T)),
        size=ref.fmt_vec(contact_half_size),
        rgba="0 0 0 0",
        contype="1",
        conaffinity="1",
        friction="0.9 0.02 0.002",
        mass="0",
    )
    sole = local_point(j4, np.array([center[0], center[1], minimum[2]]))
    color = "0.1 0.65 1" if "left" in leg.name else "1 0.45 0.1"
    ET.SubElement(foot, "site", name=f"{leg.name}_sole", type="sphere", size="0.008", pos=ref.fmt_vec(sole), rgba=f"{color} 1")
    ET.SubElement(foot, "site", name=f"{leg.name}_tcp", type="box", size="0.012 0.012 0.002", pos=ref.fmt_vec(sole), rgba=f"{color} 0.35")
    return mass, minimum


def component_bounds(components: list[ref.Instance]) -> tuple[np.ndarray, np.ndarray]:
    minima = []
    maxima = []
    for component in components:
        vertices = part_vertices(component.part_name)
        world = vertices @ component.transform[:3, :3].T + component.transform[:3, 3]
        minima.append(world.min(axis=0))
        maxima.append(world.max(axis=0))
    return np.min(minima, axis=0), np.max(maxima, axis=0)


def postprocess_model(tree: ET.ElementTree, torque_limit: int, legs: list[R41Leg], groups) -> float:
    root = tree.getroot()
    root.attrib["model"] = f"climbrobo R4-1 small quadruped torque-{torque_limit}"
    for child in root:
        if child.tag is ET.Comment:
            child.text = (
                " R4-1: 16-actuator MJCF generated from parameter/small/"
                "2-未装电源安装板/装配体2.xml and its BOM. "
                "P-BD-02 is excluded because the BOM marks it 暂时不装. "
            )
            break

    foot_bounds = {
        leg.name: ref.foot_bounds(groups[f"{leg.name}_link4"])
        for leg in legs
    }
    base_lift = -min(bounds[0][2] for bounds in foot_bounds.values())
    base = root.find("./worldbody/body[@name='base']")
    if base is None:
        raise RuntimeError("Generated model is missing base")
    base.attrib["pos"] = f"0 0 {ref.fmt(base_lift)}"
    for leg in legs:
        anchor = root.find(f"./worldbody/body[@name='{leg.name}_suction_anchor']")
        minimum, maximum = foot_bounds[leg.name]
        center = 0.5 * (minimum + maximum)
        anchor.attrib["pos"] = ref.fmt_vec(center + np.array([0.0, 0.0, base_lift]))

    base_min, base_max = component_bounds(groups["base"])
    center = 0.5 * (base_min + base_max)
    half = np.maximum(0.01, 0.5 * (base_max - base_min) - np.array([0.008, 0.008, 0.004]))
    proxy = root.find(".//geom[@name='proxy_base']")
    proxy.attrib["pos"] = ref.fmt_vec(center)
    proxy.attrib["size"] = ref.fmt_vec(half)

    # The new CAD names left legs with the mirrored distal assembly, opposite
    # to the archived R4 source convention used by the reference generator.
    for leg in legs:
        bracket = "mirror_p_lg_07" if "left" in leg.name else "p_lg_07"
        pair = root.find(f"./contact/pair[@name='{leg.name}_disk_bracket']")
        if pair is None:
            raise RuntimeError(f"Generated model is missing {leg.name} bracket contact pair")
        pair.attrib["geom1"] = f"cad_{leg.name}_link3_{bracket}_1"

    key = root.find("./keyframe/key[@name='home']")
    qpos = key.attrib["qpos"].split()
    qpos[2] = ref.fmt(base_lift)
    key.attrib["qpos"] = " ".join(qpos)
    statistic = root.find("statistic")
    statistic.attrib.update(center=f"0 0 {ref.fmt(base_lift * 0.6)}", extent="0.85")
    custom = root.find("custom")
    ET.SubElement(custom, "numeric", name="r4_1_model_revision", data="4")
    ET.SubElement(custom, "numeric", name="r4_1_power_mount_installed", data="0")
    return base_lift


def write_mass_mapping(parts: dict[str, ref.Part]) -> None:
    target = R41_DIR / "component_mass_mapping.csv"
    with target.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["component", "quantity", "r4_1_mass_each_kg", "cad_export_mass_each_kg", "source", "note"])
        for name in sorted(parts):
            writer.writerow([
                name,
                BOM_QUANTITY[name],
                ref.fmt(BOM_MASS_KG[name]),
                ref.fmt(parts[name].source_mass),
                "装配体2 物料明细表.XLSX",
                "BOM per-piece mass; inertia scaled from CAD mass properties",
            ])


def write_source_manifest(
    mesh_counts: dict[str, int],
    base_lift: float,
    total_mass: float,
    legs: list[R41Leg],
) -> None:
    motor_center = motor_geometry_center()
    j2_j3_separation = {
        leg.name: float(np.linalg.norm(leg.frames[2].origin - leg.frames[1].origin))
        for leg in legs
    }
    data = {
        "model": "r4-1",
        "default_source_variant": "parameter/small/2-未装电源安装板",
        "source_xml": str(SOURCE_XML.relative_to(MODELS_DIR)),
        "source_xml_sha256": sha256(SOURCE_XML),
        "optional_full_assembly_xml": str(FULL_SOURCE_XML.relative_to(MODELS_DIR)),
        "optional_full_assembly_xml_sha256": sha256(FULL_SOURCE_XML),
        "bom": str(BOM_WORKBOOK.relative_to(MODELS_DIR)),
        "bom_sha256": sha256(BOM_WORKBOOK),
        "excluded_component": "P-BD-02",
        "exclusion_reason": "BOM note: 暂时不装",
        "geometry_authority": "STEP files; BOM envelope dimensions are informational only",
        "known_bom_envelope_differences_mm": {
            "P-LG-02": {"bom_sorted": [52.0, 70.0, 176.5], "step_sorted": [35.0, 52.0, 176.5]},
            "P-LG-03": {"bom_sorted": [52.0, 70.0, 176.5], "step_sorted": [35.0, 52.0, 176.5]},
            "P-LG-07": {"bom_sorted": [81.0, 81.0, 185.0], "step_sorted": [81.0, 81.0, 150.0]},
            "零件2": {"bom_sorted": [4.5, 411.7, 475.0], "step_sorted": [4.5, 398.043915, 474.989151]},
        },
        "component_mass_kg": total_mass,
        "base_lift_m": base_lift,
        "joint_frame_convention": {
            "origin": "each joint origin is the corresponding IM6014 mesh axis-aligned bounding-box center",
            "im6014_geometry_center_motor_local_m": [float(value) for value in motor_center],
            "rotation_axis": "every hinge rotates about its joint-frame local +Z axis",
            "shaft_line": "IM6014 motor-local -X; sign selected for the established R4 logical joint convention",
            "transverse_axes": "V2-R1-3 convention: J1/J3 local +X follows projected world +X; J2/J4 local +X follows projected world +Y",
            "frame_sites": "each *_jN_frame site has the same relative pos and quat as its child joint body",
            "j2_j3_origins": "independent motor shafts; never colocated",
        },
        "j2_j3_axis_origin_separation_m": j2_j3_separation,
        "mesh_recipe": MESH_RECIPE,
        "delivered_mesh_converter": "Gmsh 4.13.1",
        "mesh_triangle_counts": mesh_counts,
    }
    (R41_DIR / "source_manifest.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def main() -> None:
    ref.SOURCE_XML = SOURCE_XML
    ref.R4_DIR = R41_DIR
    ref.MESH_DIR = MESH_DIR
    ref.MESH_FILENAMES = MESH_FILENAMES
    ref.MESH_ASSET_NAMES = MESH_ASSET_NAMES
    ref.target_mass = target_mass
    ref.part_vertices = part_vertices
    ref.add_leg = add_leg

    parts, instances = ref.parse_source()
    verify_bom(parts, instances)
    mesh_counts = convert_step_meshes(parts)
    legs, groups = make_groups(parts, instances)
    write_mass_mapping(parts)

    masses = []
    lifts = []
    for torque_limit in (10, 15, 20):
        tree, total_mass = ref.build_model(torque_limit, parts, legs, groups)
        base_lift = postprocess_model(tree, torque_limit, legs, groups)
        ET.indent(tree, space="  ")
        target = R41_DIR / f"climb_robot_r4_1_torque{torque_limit}.xml"
        tree.write(target, encoding="utf-8", xml_declaration=True)
        masses.append(total_mass)
        lifts.append(base_lift)
        print(
            f"generated {target.name}: component_mass={total_mass:.6f} kg "
            f"base_lift={base_lift:.6f} m"
        )
    if max(masses) - min(masses) > 1e-12 or max(lifts) - min(lifts) > 1e-12:
        raise RuntimeError("Torque variants produced inconsistent model properties")
    expected_mass = sum(BOM_QUANTITY[name] * mass for name, mass in BOM_MASS_KG.items())
    if abs(masses[0] - expected_mass) > 1e-9:
        raise RuntimeError(f"Generated mass {masses[0]} does not match BOM total {expected_mass}")
    write_source_manifest(mesh_counts, lifts[0], masses[0], legs)


if __name__ == "__main__":
    main()
