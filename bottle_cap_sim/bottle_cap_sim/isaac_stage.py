"""Isaac Sim stage helpers for the bottle-cap task.

The imports in this module are intentionally delayed. Import it from the Isaac
Sim Python environment after ``SimulationApp`` has started.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any
import math
import struct
import xml.etree.ElementTree as ET

import numpy as np

from .action_mapping import L25SynergyActionMapper
from .urdf import load_l25_hand_joints


WATER_BOTTLE_570ML_TOTAL_HEIGHT_M = 0.234
WATER_BOTTLE_570ML_BODY_HEIGHT_M = 0.218
WATER_BOTTLE_570ML_BODY_RADIUS_M = 0.0315
WATER_BOTTLE_570ML_CAP_HEIGHT_M = 0.016
WATER_BOTTLE_570ML_CAP_RADIUS_M = 0.0155
WATER_BOTTLE_570ML_NECK_RADIUS_M = 0.0145


def import_workstation_urdf(urdf_path: Path, *, fix_base: bool = True) -> str:
    """Import the AR5 + L25 workstation URDF and return the articulation path."""

    import omni.kit.app
    import omni.kit.commands

    manager = omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)

    try:
        from isaacsim.asset.importer.urdf import _urdf
    except Exception:
        from omni.importer.urdf import _urdf

    status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not status:
        raise RuntimeError("URDFCreateImportConfig failed")

    import_config.merge_fixed_joints = False
    import_config.fix_base = fix_base
    import_config.import_inertia_tensor = True
    import_config.distance_scale = 1.0
    import_config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    import_config.default_drive_strength = 1000.0
    import_config.default_position_drive_damping = 50.0
    if hasattr(import_config, "parse_mimic"):
        import_config.parse_mimic = True

    status, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(urdf_path),
        import_config=import_config,
        get_articulation_root=True,
    )
    if not status:
        raise RuntimeError(f"URDFParseAndImportFile failed for {urdf_path}")
    return str(prim_path)


def create_bottle_cap_scene(
    *,
    bottle_path: str = "/World/Bottle/body",
    cap_path: str = "/World/Bottle/cap",
    joint_path: str = "/World/Bottle/cap_joint",
    position: tuple[float, float, float] = (0.62, 0.0, 0.82),
) -> dict[str, str]:
    """Create a 1:1-ish unbranded 570 ml water bottle and revolute cap."""

    from pxr import Gf, Sdf, UsdGeom, UsdPhysics
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    UsdGeom.Xform.Define(stage, "/World/Bottle")

    body_height = WATER_BOTTLE_570ML_BODY_HEIGHT_M
    cap_height = WATER_BOTTLE_570ML_CAP_HEIGHT_M
    body_radius = WATER_BOTTLE_570ML_BODY_RADIUS_M
    cap_radius = WATER_BOTTLE_570ML_CAP_RADIUS_M
    neck_radius = WATER_BOTTLE_570ML_NECK_RADIUS_M
    body_center_z = position[2] - body_height * 0.5

    body = UsdGeom.Xform.Define(stage, bottle_path)
    body.AddTranslateOp().Set(Gf.Vec3d(position[0], position[1], body_center_z))
    bottle_body = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    if hasattr(bottle_body, "CreateKinematicEnabledAttr"):
        bottle_body.CreateKinematicEnabledAttr(True)

    def add_body_cylinder(
        name: str,
        *,
        radius: float,
        height: float,
        local_z: float,
        color: tuple[float, float, float],
        collision: bool = False,
        visible: bool = True,
    ) -> UsdGeom.Cylinder:
        cylinder = UsdGeom.Cylinder.Define(stage, f"{bottle_path}/{name}")
        cylinder.CreateRadiusAttr(radius)
        cylinder.CreateHeightAttr(height)
        cylinder.CreateAxisAttr("Z")
        cylinder.CreateDisplayColorAttr([color])
        cylinder.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, local_z))
        if not visible:
            UsdGeom.Imageable(cylinder.GetPrim()).MakeInvisible()
        if collision:
            UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
        return cylinder

    def add_lathe_mesh(
        path: str,
        *,
        profile: list[tuple[float, float]],
        segments: int,
        color: tuple[float, float, float],
    ) -> UsdGeom.Mesh:
        points = []
        for z, radius in profile:
            for segment in range(segments):
                theta = 2.0 * math.pi * segment / segments
                points.append(Gf.Vec3f(radius * math.cos(theta), radius * math.sin(theta), z))

        face_counts = []
        face_indices = []
        for row in range(len(profile) - 1):
            row_start = row * segments
            next_row_start = (row + 1) * segments
            for segment in range(segments):
                next_segment = (segment + 1) % segments
                face_counts.append(4)
                face_indices.extend(
                    [
                        row_start + segment,
                        row_start + next_segment,
                        next_row_start + next_segment,
                        next_row_start + segment,
                    ]
                )

        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr(face_counts)
        mesh.CreateFaceVertexIndicesAttr(face_indices)
        mesh.CreateDisplayColorAttr([color])
        return mesh

    def add_local_box(
        path: str,
        *,
        size: tuple[float, float, float],
        local_position: tuple[float, float, float],
        yaw_degrees: float,
        color: tuple[float, float, float],
    ) -> UsdGeom.Cube:
        box = UsdGeom.Cube.Define(stage, path)
        box.CreateSizeAttr(1.0)
        box.CreateDisplayColorAttr([color])
        xform = UsdGeom.Xformable(box.GetPrim())
        xform.AddTranslateOp().Set(Gf.Vec3d(*local_position))
        xform.AddRotateZOp().Set(yaw_degrees)
        xform.AddScaleOp().Set(Gf.Vec3f(*size))
        return box

    add_body_cylinder(
        "collision",
        radius=body_radius,
        height=body_height,
        local_z=0.0,
        color=(0.45, 0.68, 0.92),
        collision=True,
        visible=False,
    )

    add_lathe_mesh(
        f"{bottle_path}/clear_profiled_shell",
        profile=[
            (-0.109, 0.020),
            (-0.104, 0.030),
            (-0.092, 0.0315),
            (-0.075, 0.0300),
            (-0.060, 0.0315),
            (-0.020, 0.0315),
            (0.020, 0.0310),
            (0.055, 0.0300),
            (0.070, 0.0280),
            (0.083, 0.0230),
            (0.094, 0.0175),
            (0.109, neck_radius),
        ],
        segments=48,
        color=(0.58, 0.82, 0.98),
    )
    for local_z, radius in (
        (-0.089, body_radius * 1.01),
        (-0.071, body_radius * 1.00),
        (0.046, body_radius * 1.00),
        (0.060, body_radius * 0.96),
    ):
        add_body_cylinder(
            f"subtle_mold_line_{int((local_z + 0.12) * 1000):03d}",
            radius=radius,
            height=0.003,
            local_z=local_z,
            color=(0.45, 0.70, 0.90),
        )

    for i, local_z in enumerate((0.096, 0.102)):
        add_body_cylinder(
            f"neck_thread_{i}",
            radius=neck_radius * 1.12,
            height=0.0025,
            local_z=local_z,
            color=(0.72, 0.90, 1.0),
        )
    cap = UsdGeom.Cylinder.Define(stage, cap_path)
    cap.CreateRadiusAttr(cap_radius)
    cap.CreateHeightAttr(cap_height)
    cap.CreateAxisAttr("Z")
    cap.CreateDisplayColorAttr([(0.02, 0.16, 0.62)])
    cap.AddTranslateOp().Set(Gf.Vec3d(position[0], position[1], position[2] + cap_height * 0.5))
    UsdPhysics.CollisionAPI.Apply(cap.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cap.GetPrim())
    mass_api = UsdPhysics.MassAPI.Apply(cap.GetPrim())
    mass_api.CreateMassAttr(0.005)

    for index in range(36):
        theta = 2.0 * math.pi * index / 36
        radius = cap_radius * 1.045
        add_local_box(
            f"{cap_path}/knurl_{index:02d}",
            size=(0.0015, 0.0038, cap_height * 0.42),
            local_position=(radius * math.cos(theta), radius * math.sin(theta), 0.0),
            yaw_degrees=math.degrees(theta),
            color=(0.015, 0.11, 0.45),
        )
    for local_z, name in ((-cap_height * 0.34, "lower_cap_ring"), (cap_height * 0.30, "upper_cap_ring")):
        ring = UsdGeom.Cylinder.Define(stage, f"{cap_path}/{name}")
        ring.CreateRadiusAttr(cap_radius * 1.02)
        ring.CreateHeightAttr(0.002)
        ring.CreateAxisAttr("Z")
        ring.CreateDisplayColorAttr([(0.015, 0.11, 0.45)])
        ring.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, local_z))

    joint = UsdPhysics.RevoluteJoint.Define(stage, joint_path)
    joint.CreateAxisAttr("Z")
    joint.CreateBody0Rel().SetTargets([Sdf.Path(bottle_path)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(cap_path)])
    joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, body_height * 0.5))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, -cap_height * 0.5))

    return {"bottle_path": bottle_path, "cap_path": cap_path, "joint_path": joint_path}


def create_default_lights() -> None:
    """Add deterministic stage lighting for the lightweight PXR viewport."""

    from pxr import Gf, UsdGeom, UsdLux
    import omni.usd

    stage = omni.usd.get_context().get_stage()

    key = UsdLux.DistantLight.Define(stage, "/World/Lights/Key")
    key.CreateIntensityAttr(2200.0)
    key.CreateAngleAttr(4.0)
    key.CreateColorAttr(Gf.Vec3f(1.0, 0.92, 0.82))
    UsdGeom.Xformable(key.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-35.0, 25.0, -25.0))

    fill = UsdLux.DistantLight.Define(stage, "/World/Lights/Fill")
    fill.CreateIntensityAttr(900.0)
    fill.CreateAngleAttr(6.0)
    fill.CreateColorAttr(Gf.Vec3f(0.65, 0.78, 1.0))
    UsdGeom.Xformable(fill.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(25.0, -40.0, 145.0))


def find_prim_path_by_name(stage: Any, name: str) -> str:
    """Find the first prim with a given leaf name."""

    for prim in stage.Traverse():
        if prim.GetName() == name:
            return str(prim.GetPath())
    raise RuntimeError(f"Could not find prim named {name!r}")


def get_prim_world_transform(stage: Any, prim_path: str) -> Any:
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise RuntimeError(f"Invalid prim path: {prim_path}")
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)


def get_prim_world_position(stage: Any, prim_path: str) -> tuple[float, float, float]:
    transform = get_prim_world_transform(stage, prim_path)
    pos = transform.ExtractTranslation()
    return float(pos[0]), float(pos[1]), float(pos[2])


def _resolve_link_visual_mesh_path(urdf_path: Path, link_name: str) -> Path:
    root = ET.parse(urdf_path).getroot()
    for link in root.findall("link"):
        if link.attrib.get("name") != link_name:
            continue
        mesh = link.find("./visual/geometry/mesh")
        if mesh is None:
            mesh = link.find("./collision/geometry/mesh")
        if mesh is None:
            raise RuntimeError(f"Link {link_name!r} has no visual or collision mesh")
        filename = mesh.attrib.get("filename")
        if not filename:
            raise RuntimeError(f"Link {link_name!r} mesh has no filename")
        if filename.startswith("package://"):
            filename = filename.removeprefix("package://")
            filename = filename.split("/", 1)[1] if "/" in filename else filename
        path = Path(filename)
        if not path.is_absolute():
            path = urdf_path.parent / path
        return path.resolve()
    raise RuntimeError(f"Could not find link {link_name!r} in {urdf_path}")


def _stl_local_bounds(stl_path: Path) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    data = stl_path.read_bytes()
    minimum = [float("inf"), float("inf"), float("inf")]
    maximum = [float("-inf"), float("-inf"), float("-inf")]

    def add_vertex(x: float, y: float, z: float) -> None:
        for axis, value in enumerate((x, y, z)):
            minimum[axis] = min(minimum[axis], value)
            maximum[axis] = max(maximum[axis], value)

    if len(data) >= 84:
        triangle_count = struct.unpack_from("<I", data, 80)[0]
        expected_size = 84 + triangle_count * 50
        if expected_size == len(data):
            offset = 84
            for _ in range(triangle_count):
                values = struct.unpack_from("<12f", data, offset)
                add_vertex(values[3], values[4], values[5])
                add_vertex(values[6], values[7], values[8])
                add_vertex(values[9], values[10], values[11])
                offset += 50
            return tuple(minimum), tuple(maximum)

    for line in data.decode("utf-8", errors="ignore").splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            add_vertex(float(parts[1]), float(parts[2]), float(parts[3]))

    if not all(math.isfinite(value) for value in minimum + maximum):
        raise RuntimeError(f"Could not parse STL vertices from {stl_path}")
    return tuple(minimum), tuple(maximum)


def _stl_tabletop_z(stl_path: Path) -> tuple[float, float]:
    data = stl_path.read_bytes()
    if len(data) < 84:
        raise RuntimeError(f"STL file is too small: {stl_path}")
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    if 84 + triangle_count * 50 != len(data):
        raise RuntimeError(f"Tabletop detection only supports binary STL files: {stl_path}")

    areas_by_z: dict[float, float] = {}
    offset = 84
    for _ in range(triangle_count):
        values = struct.unpack_from("<12f", data, offset)
        offset += 50
        v0 = values[3:6]
        v1 = values[6:9]
        v2 = values[9:12]
        edge_a = tuple(v1[axis] - v0[axis] for axis in range(3))
        edge_b = tuple(v2[axis] - v0[axis] for axis in range(3))
        normal = (
            edge_a[1] * edge_b[2] - edge_a[2] * edge_b[1],
            edge_a[2] * edge_b[0] - edge_a[0] * edge_b[2],
            edge_a[0] * edge_b[1] - edge_a[1] * edge_b[0],
        )
        double_area = math.sqrt(sum(component * component for component in normal))
        if double_area <= 1e-10:
            continue
        if abs(normal[2]) / double_area < 0.98:
            continue
        z = round(float((v0[2] + v1[2] + v2[2]) / 3.0), 3)
        areas_by_z[z] = areas_by_z.get(z, 0.0) + 0.5 * double_area

    if not areas_by_z:
        raise RuntimeError(f"Could not find horizontal tabletop faces in {stl_path}")

    max_area = max(areas_by_z.values())
    dominant_surfaces = [
        (z, area)
        for z, area in areas_by_z.items()
        if z > 0.25 and area >= 0.5 * max_area
    ]
    if not dominant_surfaces:
        dominant_surfaces = sorted(areas_by_z.items(), key=lambda item: item[1], reverse=True)[:1]
    return max(dominant_surfaces, key=lambda item: item[0])


def _transform_bounds(
    transform: Any,
    minimum: tuple[float, float, float],
    maximum: tuple[float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    from pxr import Gf

    points = []
    for x in (minimum[0], maximum[0]):
        for y in (minimum[1], maximum[1]):
            for z in (minimum[2], maximum[2]):
                points.append(transform.Transform(Gf.Vec3d(x, y, z)))
    world_min = tuple(float(min(point[axis] for point in points)) for axis in range(3))
    world_max = tuple(float(max(point[axis] for point in points)) for axis in range(3))
    return world_min, world_max


def compute_bottle_position_on_table(
    stage: Any,
    *,
    urdf_path: Path,
    table_link_name: str = "workstation_link",
    bottle_height: float = WATER_BOTTLE_570ML_BODY_HEIGHT_M,
) -> tuple[tuple[float, float, float], dict[str, Any]]:
    """Place the bottle upright at the center of the workstation top."""

    table_path = find_prim_path_by_name(stage, table_link_name)
    mesh_path = _resolve_link_visual_mesh_path(urdf_path, table_link_name)
    local_minimum, local_maximum = _stl_local_bounds(mesh_path)
    local_tabletop_z, tabletop_area = _stl_tabletop_z(mesh_path)
    minimum, maximum = _transform_bounds(
        get_prim_world_transform(stage, table_path),
        local_minimum,
        local_maximum,
    )
    tabletop_minimum, tabletop_maximum = _transform_bounds(
        get_prim_world_transform(stage, table_path),
        (local_minimum[0], local_minimum[1], local_tabletop_z),
        (local_maximum[0], local_maximum[1], local_tabletop_z),
    )
    table_center = (
        0.5 * float(minimum[0] + maximum[0]),
        0.5 * float(minimum[1] + maximum[1]),
    )
    table_top_z = 0.5 * float(tabletop_minimum[2] + tabletop_maximum[2])
    bottle_position = (
        table_center[0],
        table_center[1],
        table_top_z + bottle_height,
    )
    return bottle_position, {
        "mode": "table",
        "table_path": table_path,
        "mesh_path": str(mesh_path),
        "table_center": table_center,
        "table_top_z": table_top_z,
        "local_tabletop_z": local_tabletop_z,
        "tabletop_area": tabletop_area,
        "table_bounds_min": minimum,
        "table_bounds_max": maximum,
    }


def compute_bottle_position_near_left_palm(
    stage: Any,
    *,
    hand_link_name: str = "lh_hand_base_link",
    palm_local_offset: tuple[float, float, float] = (0.0, 0.0, 0.105),
) -> tuple[tuple[float, float, float], dict[str, Any]]:
    """Return a world-vertical bottle reference position near the left palm."""

    from pxr import Gf

    hand_path = find_prim_path_by_name(stage, hand_link_name)
    hand_tf = get_prim_world_transform(stage, hand_path)
    hand_pos = hand_tf.ExtractTranslation()
    target_cap_center = hand_tf.Transform(Gf.Vec3d(*palm_local_offset))
    bottle_position = (
        float(target_cap_center[0]),
        float(target_cap_center[1]),
        float(target_cap_center[2] - WATER_BOTTLE_570ML_CAP_HEIGHT_M * 0.5),
    )
    details = {
        "mode": "hand",
        "hand_path": hand_path,
        "hand_position": (float(hand_pos[0]), float(hand_pos[1]), float(hand_pos[2])),
        "target_cap_center": (
            float(target_cap_center[0]),
            float(target_cap_center[1]),
            float(target_cap_center[2]),
        ),
        "palm_local_offset": palm_local_offset,
    }
    return bottle_position, details


def yaw_from_world_transform(transform: Any) -> float:
    """Approximate world-Z yaw from a USD transform matrix."""

    return float(math.atan2(transform[1][0], transform[0][0]))


def set_prim_world_translation(stage: Any, prim_path: str, position: tuple[float, float, float]) -> None:
    """Set the first translate op on a world-authored prim."""

    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise RuntimeError(f"Invalid prim path: {prim_path}")
    xformable = UsdGeom.Xformable(prim)
    translate_op = None
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
            break
    if translate_op is None:
        translate_op = xformable.AddTranslateOp()
    translate_op.Set(Gf.Vec3d(*position))


def get_core_api() -> tuple[type[Any], type[Any], type[Any]]:
    """Return World, Articulation, and ArticulationAction classes."""

    try:
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation as Articulation
        from isaacsim.core.utils.types import ArticulationAction

        return World, Articulation, ArticulationAction
    except Exception:
        from omni.isaac.core import World
        from omni.isaac.core.articulations import Articulation
        from omni.isaac.core.utils.types import ArticulationAction

        return World, Articulation, ArticulationAction


def resolve_joint_indices(articulation: Any, joint_names: tuple[str, ...]) -> list[int]:
    """Resolve joint names to articulation DOF indices across Isaac versions."""

    indices: list[int] = []
    if hasattr(articulation, "get_dof_index"):
        for name in joint_names:
            indices.append(int(articulation.get_dof_index(name)))
        return indices

    dof_names = getattr(articulation, "dof_names", None)
    if dof_names is None and hasattr(articulation, "get_dof_names"):
        dof_names = articulation.get_dof_names()
    if dof_names is None:
        raise RuntimeError("Cannot resolve DOF names on this Isaac Articulation object")
    return [list(dof_names).index(name) for name in joint_names]


def apply_joint_targets(
    articulation: Any,
    articulation_action_cls: type[Any],
    joint_names: tuple[str, ...],
    targets: dict[str, float],
) -> None:
    indices = resolve_joint_indices(articulation, joint_names)
    positions = np.array([targets[name] for name in joint_names], dtype=np.float32)
    action = articulation_action_cls(joint_positions=positions, joint_indices=np.array(indices))
    articulation.get_articulation_controller().apply_action(action)


def build_scripted_close_twist_action() -> np.ndarray:
    """A deterministic grasp-and-twist action for the first Isaac smoke test."""

    return np.array([0.8, 0.7, 0.9, 0.9, 0.8, 0.7, 0.5, 1.0], dtype=np.float32)


def build_left_hand_mapper(urdf_path: Path) -> L25SynergyActionMapper:
    return L25SynergyActionMapper.from_joints(load_l25_hand_joints(urdf_path, side="left"))
