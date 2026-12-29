#!/usr/bin/env python3
"""변전소 설비 목록(registry), 저장소 안 자원, 정적 배치를 검사한다."""

import argparse
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import combinations, product
import json
from math import cos, dist, isclose, sin
import os
from pathlib import Path
import re
import struct
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from generate_substation import REGISTRY, ROBOT, ROUTES, phase_offsets, terminals
from prepare_assets import read_glb, source_metrics
from substation_drive import CONTROLLERS, drive_world
from substation_sdf import SIM, VERSION, model_name

COUNTS = {"TR": 2, "CB": 4, "DS": 6, "CT": 4, "CVT": 2, "LA": 4, "ES": 4}
BANKS = {"CT", "CVT", "LA", "ES"}
BAY_X = {"LB01": -36, "TB01": -12, "TB02": 12, "LB02": 36}
EPS = 1e-5
ROBOT_MANIFEST = SIM / "assets" / "rbvogui_manifest.yaml"
COLLADA = "{http://www.collada.org/2005/11/COLLADASchema}"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def numbers(node, tag):
    return tuple(float(value) for value in node.findtext(tag, "").split())


def pose(node):
    return numbers(node, "pose") or (0, 0, 0, 0, 0, 0)


def transform(bounds, shape_pose):
    x, y, z, roll, pitch, yaw = shape_pose
    corners = []
    for dx, dy, dz in product(*zip(*bounds)):
        dy, dz = cos(roll)*dy - sin(roll)*dz, sin(roll)*dy + cos(roll)*dz
        dx, dz = cos(pitch)*dx + sin(pitch)*dz, -sin(pitch)*dx + cos(pitch)*dz
        corners.append((x + cos(yaw)*dx - sin(yaw)*dy, y + sin(yaw)*dx + cos(yaw)*dy, z + dz))
    return tuple(tuple(extreme(point[axis] for point in corners) for axis in range(3))
                 for extreme in (min, max))


def shape_bounds(shape):
    box = shape.find("geometry/box")
    if box is not None:
        half = tuple(edge/2 for edge in numbers(box, "size"))
    else:
        cylinder = shape.find("geometry/cylinder")
        require(cylinder is not None, f"{shape.get('name')}: unexpected procedural shape")
        radius = float(cylinder.findtext("radius"))
        half = (radius, radius, float(cylinder.findtext("length"))/2)
    require(all(value > 0 for value in half), f"{shape.get('name')}: nonpositive dimensions")
    return transform((tuple(-value for value in half), half), pose(shape))


def overlaps(first, second, axes):
    return all(min(first[1][i], second[1][i]) - max(first[0][i], second[0][i]) > EPS for i in axes)


def validate_assets():
    manifest = json.loads((SIM / "assets/asset_manifest.yaml").read_text())
    require(set(manifest) == set(COUNTS) | {"GANTRY", "BUS_POST"}, "Asset types do not match scope")
    for kind, asset in manifest.items():
        raw = SIM / asset["source_path"]
        mesh = SIM / asset["runtime_mesh_path"]
        raw_payload = raw.read_bytes()
        mesh_payload = mesh.read_bytes()
        require(asset["license"] == "CC0-1.0" and not asset["placeholder"], f"{kind}: asset origin mismatch")
        require(sha256(raw_payload).hexdigest() == asset["source_sha256"], f"{raw}: invalid SHA-256")
        require(sha256(mesh_payload).hexdigest() == asset["runtime_sha256"], f"{mesh}: invalid SHA-256")
        runtime_doc, _ = read_glb(mesh_payload)
        require(len(runtime_doc["materials"]) == asset["materials"] > 1
                and all("baseColorFactor" in material["pbrMetallicRoughness"]
                        for material in runtime_doc["materials"]), f"{kind}: missing baked finishes")
        bounds, triangles = source_metrics(read_glb(raw_payload)[0])
        require(bounds == asset["source_bounds_z_up_m"] and triangles == asset["triangles"],
                f"{kind}: invalid asset metrics")
        folder = SIM / "models" / model_name(kind)
        model_config = ET.parse(folder / "model.config").getroot()
        require(model_config.findtext("sdf") == "model.sdf", f"{kind}: invalid model.config")
        root = ET.parse(folder / "model.sdf").getroot()
        require(root.get("version") == VERSION and root.findtext("model/static") == "true",
                f"{kind}: invalid SDF version or nonstatic model")
        expected_uri = "model://" + mesh.relative_to(SIM / "models").as_posix()
        require(root.findtext(".//visual/geometry/mesh/uri") == expected_uri, f"{kind}: invalid mesh reference")
        collisions = root.findall(".//collision")
        require(collisions and all(collision.find("geometry/box") is not None for collision in collisions),
                f"{kind}: expected simple collision boxes")
        for collision in collisions:
            bounds = shape_bounds(collision)
            visual_bounds = asset["runtime_bounds_z_up_m"]
            require(all(a >= b-EPS and c <= d+EPS for a, b, c, d in
                        zip(bounds[0], visual_bounds[0], bounds[1], visual_bounds[1])),
                    f"{kind}: collision exceeds the visual envelope")
    return manifest


def mesh_bounds(path):
    """STL이나 DAE 메시의 경계 상자를 m 단위로 구한다."""
    payload = path.read_bytes()
    if path.suffix == ".stl":
        count, = struct.unpack_from("<I", payload, 80)
        require(count and len(payload) == 84 + 50*count, f"{path.name}: invalid binary STL")
        points = [facet[i:i+3] for facet in struct.iter_unpack("<12fH", payload[84:]) for i in (3, 6, 9)]
        return tuple(tuple(extreme(point[axis] for point in points) for axis in range(3)) for extreme in (min, max))
    root = ET.fromstring(payload)
    require(root.find(f"{COLLADA}asset/{COLLADA}unit").get("meter") == "1"
            and root.findtext(f"{COLLADA}asset/{COLLADA}up_axis") == "Z_UP", f"{path.name}: unexpected unit or axis")
    sources = {}
    for mesh in root.iter(f"{COLLADA}mesh"):
        source_id = mesh.find(f"{COLLADA}vertices/{COLLADA}input[@semantic='POSITION']").get("source")[1:]
        source = mesh.find(f"{COLLADA}source[@id='{source_id}']/{COLLADA}float_array")
        values = [float(value) for value in source.text.split()]
        sources[source_id] = [(min(values[axis::3]), max(values[axis::3])) for axis in range(3)]
    geometries = {node.get("id"): sources[node.find(f"{COLLADA}mesh/{COLLADA}vertices/{COLLADA}input").get("source")[1:]]
                  for node in root.iter(f"{COLLADA}geometry")}
    corners = []
    for node in root.iter(f"{COLLADA}node"):
        for instance in node.findall(f"{COLLADA}instance_geometry"):
            matrix = [float(value) for value in node.findtext(f"{COLLADA}matrix").split()]
            for corner in product(*geometries[instance.get("url")[1:]]):
                corners.append([sum(a*b for a, b in zip(matrix[4*row:4*row+3], corner)) + matrix[4*row+3]
                                for row in range(3)])
    require(corners, f"{path.name}: no mesh instance")
    return tuple(tuple(extreme(corner[axis] for corner in corners) for axis in range(3)) for extreme in (min, max))


def validate_robot():
    """로봇 모델이 공식 변환 결과 그대로인지 보고, 모델 좌표의 형상별 경계 상자를 돌려준다."""
    robot = json.loads(ROBOT.read_text())
    manifest = json.loads(ROBOT_MANIFEST.read_text())
    folder = SIM / "models" / manifest["model"]
    require(robot["model"] == manifest["model"], "Robot model differs from the manifest")
    require(all(re.fullmatch(r"[0-9a-f]{40}", source["commit"]) and source["license_file"] in manifest["files"]
                for source in manifest["sources"].values()), "Robot source commit or license is missing")
    present = {path.relative_to(folder).as_posix() for path in folder.rglob("*") if path.is_file()}
    require(present == set(manifest["files"]) | {"model.sdf", "model.config", "rbvogui.urdf"}, "Robot file list mismatch")
    for name, record in manifest["files"].items():
        require(sha256((folder / name).read_bytes()).hexdigest() == record["sha256"], f"{name}: invalid SHA-256")
    for name, record in manifest["modified_files"].items():
        text = (folder / name).read_text()
        require(re.fullmatch(r"[0-9a-f]{64}", record["original_sha256"]) is not None
                and record["original_sha256"] != manifest["files"][name]["sha256"]
                and "MODIFIED from the original" in text[:500], f"{name}: modification notice is missing")
        require(sum(map(int, re.findall(r'<triangles [^>]*count="(\d+)"', text))) == record["triangles_after"]
                < record["triangles_before"], f"{name}: triangle count differs from the manifest")
    model_payload = (folder / "model.sdf").read_bytes()
    require(sha256(model_payload).hexdigest() == manifest["model_sdf_sha256"], "Robot model.sdf: invalid SHA-256")
    urdf_payload = (folder / "rbvogui.urdf").read_bytes()
    require(sha256(urdf_payload).hexdigest() == manifest["urdf_sha256"], "Robot URDF: invalid SHA-256")
    driven = {joint.get("name") for joint in ET.fromstring(urdf_payload).findall("ros2_control/joint")}
    require(driven == set(manifest["joints"]), "Robot URDF: driven joints differ from the model")
    require(ET.parse(folder / "model.config").getroot().findtext("sdf") == "model.sdf", "Robot: invalid model.config")

    model = ET.fromstring(model_payload).find("model")
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.findtext("child"): joint for joint in model.findall("joint")}
    require(list(links) == manifest["links"] and model.find("static") is None, "Robot links changed or fixed in the model")
    require({joint.get("name"): joint.get("type") for joint in joints.values()} == manifest["joints"], "Robot joints changed")
    mass = sum(float(value.text) for value in model.findall("link/inertial/mass"))
    require(isclose(mass, manifest["mass_kg"], abs_tol=EPS), "Robot mass changed")

    def link_origin(name):
        if name not in joints:
            return 0, 0, 0
        joint = joints[name]
        x, y, z, *rotation = pose(joint)
        require(not any(rotation) and not any(pose(links[name])), f"{name}: rotated joint frame is not supported")
        require(joint.find("pose").get("relative_to") == joint.findtext("parent"), f"{name}: unexpected joint frame")
        return tuple(a+b for a, b in zip(link_origin(joint.findtext("parent")), (x, y, z)))

    cache = {}
    shapes = []
    for name, link in links.items():
        origin = link_origin(name)
        for shape in [*link.findall("visual"), *link.findall("collision")]:
            mesh = shape.find("geometry/mesh")
            radius = shape.findtext("geometry/sphere/radius")
            if mesh is not None:
                prefix = f"model://{manifest['model']}/"
                uri = mesh.findtext("uri")
                require(uri.startswith(prefix) and uri.removeprefix(prefix) in manifest["files"],
                        f"Robot: mesh outside the package {uri}")
                if uri not in cache:
                    cache[uri] = mesh_bounds(folder / uri.removeprefix(prefix))
                scale = numbers(mesh, "scale")
                bounds = transform([[a*b for a, b in zip(corner, scale)] for corner in cache[uri]], pose(shape))
            elif radius is not None:
                bounds = transform(((-float(radius),)*3, (float(radius),)*3), (*pose(shape)[:3], 0, 0, 0))
            else:
                bounds = shape_bounds(shape)
            shapes.append((name, shape.tag, tuple(tuple(a+b for a, b in zip(corner, origin)) for corner in bounds)))
    return robot, shapes


def check_robot(robot, shapes, placed, registry, instances, static):
    require(set(placed) == {robot["id"]}, "World must contain exactly one patrol robot")
    model, actual_pose, fixed = placed[robot["id"]]
    robot_pose = (*robot["xyz_m"], 0, 0, robot["yaw_rad"])
    require(model == robot["model"] and fixed == robot["static"]
            and all(isclose(a, b, abs_tol=EPS) for a, b in zip(actual_pose, robot_pose)), "Robot differs from its config")
    boxes = [(name, tag, transform(bounds, robot_pose)) for name, tag, bounds in shapes]
    envelope = tuple(tuple(extreme(box[side][axis] for _, _, box in boxes) for axis in range(3))
                     for side, extreme in enumerate((min, max)))
    road = registry["patrol_road"]
    for axis, key in enumerate(("x_limits_m", "y_limits_m")):
        require(road[key][0] <= envelope[0][axis] and envelope[1][axis] <= road[key][1], "Robot is not on the patrol road")
    wheels = [name for name, _, _ in shapes if name.endswith("_wheel") and not name.endswith("_base_wheel")]
    require(len(set(wheels)) == 4, "Robot must have four wheels")
    for name, tag, box in boxes:
        if name in wheels and tag == "collision":
            require(abs(box[0][2]) < 1e-3, f"{name}: wheel does not touch the ground")
    require(envelope[0][2] > -5e-3, "Robot penetrates the ground")

    obstacles = [(name, transform(asset["runtime_bounds_z_up_m"], instance_pose))
                 for name, (asset, instance_pose) in instances.items()]
    for model_node in static:
        # 바닥 표시와 도로 면은 로봇이 밟고 서는 면이라 충돌 형상만 비교한다.
        for collision in model_node.findall(".//collision"):
            obstacles.append((model_node.get("name"), transform(shape_bounds(collision), pose(model_node))))
    nearest = (float("inf"), None)
    for name, box in obstacles:
        require(not overlaps(envelope, box, (0, 1, 2)) or box[1][2] <= EPS, f"Robot overlaps {name}")
        if box[1][2] > EPS:
            gap = dist((0, 0), [max(0, box[0][i]-envelope[1][i], envelope[0][i]-box[1][i]) for i in (0, 1)])
            nearest = min(nearest, (gap, name))
    return envelope, nearest


def check_drive_setup(robot):
    """조종용 월드에 구동 로봇이 한 대뿐이고, 제어기 설정이 모델과 맞는지 본다."""
    manifest = json.loads(ROBOT_MANIFEST.read_text())
    with TemporaryDirectory() as temporary:
        path = Path(temporary) / "drive.sdf"
        drive_world(SIM / "worlds" / "substation.sdf", path)
        world = ET.parse(path).find("world")
    uri = f"model://{manifest['model']}"
    driven = [node for node in world.findall("include") if node.findtext("uri") == uri]
    require(len(driven) == 1 and driven[0].findtext("name") == robot["id"]
            and driven[0].findtext("static") == "false" and len(driven[0].findall("plugin")) == 1,
            "Drive world must contain one driven robot")
    settings = CONTROLLERS.read_text()
    require(set(re.findall(r"joint_name: (\S+)", settings)) == set(manifest["joints"]),
            "Controller joints differ from the model")
    model = ET.parse(SIM / "models" / manifest["model"] / "model.sdf").find("model")
    x, y, *_ = pose(model.find("joint[@name='front_left_steering_joint']"))
    radius = float(model.findtext("link[@name='front_left_wheel']/collision/geometry/sphere/radius"))
    for key, value in (("wheel_radius", radius), ("wheel_base", 2*x), ("track_width", 2*y)):
        found = re.findall(rf"^ *{key}: ([0-9.]+)$", settings, re.MULTILINE)
        require(len(found) == 1 and isclose(float(found[0]), value, abs_tol=EPS), f"Controller {key} differs from the model")
    keys = [node for node in world.findall("gui/plugin") if node.get("filename") == "KeyPublisher"]
    require(len(keys) == 1, "Drive world must publish window keys once")
    teleop = json.loads((SIM / "config" / "teleop.yaml").read_text())
    limits = {axis: float(value) for axis, value in
              re.findall(r"^ {10}([xyz]):\n(?: *#.*\n)* *velocity: \{min: -[0-9.]+, max: ([0-9.]+)\}", settings, re.MULTILINE)}
    wheels = [float(value) for value in re.findall(r"traction:\n.*\n.*\n *velocity: \{min: -[0-9.]+, max: ([0-9.]+)\}", settings)]
    require(set(limits) == set("xyz") and len(wheels) == 4, "Controller speed limits not found")
    for key, limit in (("forward_mps", min(limits["x"], min(wheels)*radius)),
                       ("sideways_mps", min(limits["y"], min(wheels)*radius)), ("turn_radps", limits["z"])):
        require(0 < teleop[key] <= limit, f"Teleop {key} exceeds the controller limit")
    # 0이면 반대쪽 옆 이동이 막히고, 0.01 이상이면 바퀴가 반 바퀴 돌아 출발이 늦는다(실측).
    require(0 < teleop["sideways_forward_bias_mps"] <= 0.001, "Teleop sideways_forward_bias_mps is out of the tested range")


def parse_world(name, assets):
    root = ET.parse(SIM / "worlds" / f"{name}.sdf").getroot()
    world = root.find("world")
    require(root.get("version") == VERSION and world.get("name") == name, f"{name}: incorrect SDF world")
    require(world.findtext("scene/shadows") == "false" and world.findtext("light/cast_shadows") == "false",
            f"{name}: shadows must start disabled")
    models = {asset["model"]: asset for asset in assets.values()}
    instances = {}
    robots = {}
    robot_uri = f"model://{json.loads(ROBOT_MANIFEST.read_text())['model']}"
    for node in world.findall("include"):
        model_uri = node.findtext("uri")
        if model_uri == robot_uri:
            require(node.findtext("name") not in robots, "Duplicate robot ID")
            robots[node.findtext("name")] = (model_uri[8:], pose(node), node.findtext("static") == "true")
            continue
        require(model_uri.startswith("model://") and model_uri[8:] in models, f"Unknown URI {model_uri}")
        item_id = node.findtext("name")
        require(item_id and item_id not in instances, f"Duplicate include ID {item_id}")
        instances[item_id] = (models[model_uri[8:]], pose(node))
    static = world.findall("model")
    for tag in (".//visual/geometry/mesh/uri", ".//visual/material/pbr/metal/albedo_map"):
        for ref in world.findall(tag):
            uri = ref.text
            require(uri.startswith("model://substation_surfaces/")
                    and (SIM / "models" / uri[8:]).is_file(), f"{name}: missing local surface resource {uri}")
    names = [model.get("name") for model in static]
    require(len(set(names)) == len(names) and not set(instances) & set(names)
            and not set(robots) & {*instances, *names}, "Duplicate world entity")
    require(all(model.findtext("static") == "true" for model in static), f"{name}: nonstatic geometry")
    return instances, static, robots


def registry_instances(registry, assets):
    entries = registry["equipment"]
    counts = Counter(item["type"] for item in entries)
    require(counts == COUNTS, f"Wrong functional-unit counts: {counts}")
    by_id = {item["id"]: item for item in entries}
    require(len(by_id) == len(entries), "Duplicate functional ID")
    require({bay["id"]: bay["center_x_m"] for bay in registry["bays"]} == BAY_X, "Bay layout mismatch")
    require(registry["phases"] == ["A", "B", "C"], "Unexpected phase labels")
    require(registry["site_bounds_xy_m"] == [[-50, 50], [-40, 40]], "Wrong site dimensions")
    require(registry["patrol_road"]["y_limits_m"] == [-4, 4], "Wrong patrol road width")
    require(registry["ais_bus"]["voltage_kv"] == 154 and len(registry["ais_bus"]["phase_y_m"]) == 3,
            "Wrong 154 kV common bus")
    indoor = registry["indoor_switchgear"]
    require(indoor["voltage_kv"] == 22.9 and indoor["bus_tie"]["normal_state"] == "open",
            "Wrong secondary nominal voltage or tie state")
    require(indoor["bus_tie"]["between"] == [section["id"] for section in indoor["sections"]],
            "Bus tie must connect the two indoor sections")
    require([section["incomer"] for section in indoor["sections"]] == ["TR01", "TR02"]
            and {feeder for section in indoor["sections"] for feeder in section["feeders"]}
            == {"F01", "F02", "F03", "F04"}, "Incorrect 22.9 kV sections")

    associated = []
    for bay in registry["bays"]:
        series = [by_id[item] for item in bay["series_north_to_south"]]
        line = bay.get("incoming")
        expected = ["DS", "CT", "CB", "DS"] if line else ["DS", "CB", "CT", "TR"]
        require([item["type"] for item in series] == expected, f"{bay['id']}: invalid series")
        require(all(item["xyz_m"][0] == bay["center_x_m"] for item in series), f"{bay['id']}: displaced center")
        require(all(a["xyz_m"][1] > b["xyz_m"][1] for a, b in zip(series, series[1:])),
                f"{bay['id']}: wrong north-south sequence")
        if line:
            ct_id = series[1]["id"]
            require(set(bay["branches"]) == {line, f"{ct_id}_south"}, f"{line}: wrong branch nodes")
            require({by_id[item]["type"] for item in bay["branches"][line]} == {"LA", "CVT"},
                    f"{line}: expected shunt arrester and CVT")
            require([by_id[item]["type"] for item in bay["branches"][f"{ct_id}_south"]] == ["ES"],
                    f"{line}: expected earthing branch")
        else:
            tr = series[-1]
            require(tr["id"] == bay["transformer"] and tr["voltage_kv"] == [154, 22.9] and tr["rated_mva"] == 45,
                    f"{tr['id']}: wrong transformer mapping or rating")
            branch, = bay["branches"].items()
            require(branch[0] == f"{series[2]['id']}_south"
                    and {by_id[item]["type"] for item in branch[1]} == {"LA", "ES"},
                    f"{tr['id']}: wrong shunt branches")
        items = series + [by_id[target] for targets in bay["branches"].values() for target in targets]
        require(all(item["bay"] == bay["id"] for item in items), f"{bay['id']}: invalid equipment ownership")
        associated.extend(item["id"] for item in items)
    require(Counter(associated) == Counter(by_id.keys()), "Equipment must be used exactly once in the bay registry")

    expected_instances = {}
    for item in entries:
        item_id = item["id"]
        kind = item["type"]
        require(item_id.startswith(kind), f"{item_id}: ID and equipment type differ")
        if kind in {"CB", "DS", "ES"}:
            require(item["normal_state"] == ("open" if kind == "ES" else "closed"), f"{item_id}: invalid state")
        x, y, z = item["xyz_m"]
        if kind in BANKS:
            for phase, dx in zip(registry["phases"], phase_offsets(item["phase_pitch_m"])):
                expected_instances[f"{item_id}_{phase}"] = (assets[kind], (x+dx, y, z, 0, 0, 0))
        else:
            expected_instances[item_id] = (assets[kind], (x, y, z, 0, 0, item.get("yaw_rad", 0)))
    return expected_instances


def check_layout(registry, instances, expected, static):
    road = registry["patrol_road"]
    site_x, site_y = registry["site_bounds_xy_m"]
    road_box = ((*[road[key][0] for key in ("x_limits_m", "y_limits_m")], 0),
                (*[road[key][1] for key in ("x_limits_m", "y_limits_m")], road["overhead_visual_min_z_m"]))
    expected_extras = {f"LINE{i:02d}_gantry" for i in (1, 2)}
    expected_extras |= {f"bus_support_{phase}_{index}_insulator"
                        for phase in registry["phases"] for index in range(5)}
    expected_extras |= {f"TB{i:02d}_crossing_insulator_{phase}"
                        for i in (1, 2) for phase in registry["phases"]}
    expected_extras |= {f"TB{i:02d}_crossing_insulator_{phase}_north"
                        for i in (1, 2) for phase in registry["phases"]}
    require(set(instances) == set(expected) | expected_extras, "World model instance list differs from registry")
    for name, (asset, actual_pose) in instances.items():
        if name in expected:
            wanted_asset, wanted_pose = expected[name]
            require(asset == wanted_asset and all(isclose(a, b, abs_tol=EPS) for a, b in zip(actual_pose, wanted_pose)),
                    f"{name}: equipment pose or asset mismatch")
        bbox = transform(asset["runtime_bounds_z_up_m"], actual_pose)
        require(bbox[0][2] >= -EPS, f"{name}: mesh penetrates terrain")
        for axis, (lower, upper) in enumerate((site_x, site_y)):
            require(bbox[0][axis] >= lower-EPS and bbox[1][axis] <= upper+EPS,
                    f"{name}: visual extends outside site")
        require(not overlaps(bbox, road_box, (0, 1, 2)), f"{name}: visual obstructs patrol road")

    boxes = {name: transform(asset["runtime_bounds_z_up_m"], instance_pose)
             for name, (asset, instance_pose) in instances.items()}
    for (first, box_a), (second, box_b) in combinations(boxes.items(), 2):
        require(not overlaps(box_a, box_b, (0, 1, 2)), f"Visual AABBs overlap: {first}/{second}")
    structure_collisions = []
    for model in static:
        label = model.get("name")
        for collision in model.findall(".//collision"):
            bbox = transform(shape_bounds(collision), pose(model))
            if label == "site":
                require(abs(bbox[1][2]) < EPS, "Site collision top must be at ground zero")
                continue
            collision_label = f"{label}/{collision.get('name')}"
            require(bbox[0][2] >= -EPS, f"{collision_label}: penetrates terrain")
            require(not overlaps(bbox, road_box, (0, 1, 2)), f"{collision_label}: obstructs patrol road")
            structure_collisions.append((collision_label, bbox))

    mesh_collisions = []
    for name, (asset, instance_pose) in instances.items():
        model_path = SIM / "models" / asset["model"] / "model.sdf"
        for collision in ET.parse(model_path).findall(".//collision"):
            bbox = transform(shape_bounds(collision), instance_pose)
            mesh_collisions.append((name, bbox))
            for label, structure_bbox in structure_collisions:
                require(not overlaps(bbox, structure_bbox, (0, 1, 2)), f"{name}/{label}: collision overlap")
            if bbox[0][2] > EPS:
                require(any(abs(bbox[0][2]-structure_bbox[1][2]) < EPS and overlaps(bbox, structure_bbox, (0, 1))
                            for _, structure_bbox in structure_collisions), f"{name}: raised model lacks a support")

    check_patrol_routes(registry, [*structure_collisions, *mesh_collisions])
    grounded = [(name, box) for name, box in mesh_collisions if name.endswith("_gantry")]
    return check_conductors(registry, static, road_box, [*structure_collisions, *grounded])


def check_patrol_routes(registry, collisions):
    routes = json.loads(ROUTES.read_text())["routes"]
    require({route["id"] for route in routes} == {"LB01", "LB02", "TR01", "TR02"}, "Missing patrol access")
    road = registry["patrol_road"]
    for route in routes:
        x0, x1 = route["x_m"]
        y0, y1 = route["y_m"]
        x, y = route["inspection_xy_m"]
        require(x0 < x < x1 and y0 < y < y1 and x1-x0 >= 1.9-EPS, f"{route['id']}: invalid stop or width")
        require(y0 == road["y_limits_m"][1] or y1 == road["y_limits_m"][0],
                f"{route['id']}: route does not meet the patrol road")
        require(road["x_limits_m"][0] <= x0 < x1 <= road["x_limits_m"][1],
                f"{route['id']}: access falls outside the central road width in X")
        corridor = ((x0, y0, 0), (x1, y1, 2))
        for name, box in collisions:
            require(not overlaps(corridor, box, (0, 1, 2)), f"{route['id']}: access overlaps {name}")


def catalog_parts(asset):
    document, _ = read_glb((SIM / asset["source_path"]).read_bytes())
    parts = {}
    for node in document["nodes"]:
        if "mesh" not in node:
            continue
        positions = [document["accessors"][p["attributes"]["POSITION"]]
                     for p in document["meshes"][node["mesh"]]["primitives"]]
        parts[node["name"]] = [[extreme(p[key][i] for p in positions)/1000 for i in range(3)]
                               for key, extreme in (("min", min), ("max", max))]
    return parts


def check_terminal_meshes(registry, assets):
    parts = {kind: catalog_parts(asset) for kind, asset in assets.items()}
    checked = 0
    for item in registry["equipment"]:
        kind = item["type"]
        for i in range(3):
            if kind == "DS":
                names = (f"phase-{i+1}-terminal-palm-1", f"phase-{i+1}-terminal-palm--1")
            elif kind == "CB":
                names = (f"pole-{i+1}-upper-pad-palm", f"pole-{i+1}-lower-pad-palm")
            elif kind == "TR":
                names = (f"hv-bushing-{3-i}-pad",)
            elif kind == "CT":
                # 단순화한 CT는 따로 생성한 1차 도체(primary bar)를 쓴다.
                continue
            else:
                names = ({"ES": "phase-1-insulator-1", "CVT": "divider-section-4", "LA": "top-terminal"}[kind],)
            x, y, z = item["xyz_m"]
            yaw = item.get("yaw_rad", 0)
            if kind in BANKS:
                x += phase_offsets(item["phase_pitch_m"])[i]
            for name, point in zip(names, terminals(item, i), strict=True):
                bounds = transform(parts[kind][name], (x, y, z, 0, 0, yaw))
                require(all(a-EPS <= c <= b+EPS for a, b, c in zip(*bounds, point)),
                        f"{item['id']}/{name}: lead misses catalog contact envelope")
                checked += 1
            if kind == "TR":
                lv_bounds = transform(parts[kind][f"lv-bushing-{3-i}-pad"], (x, y, z, 0, 0, yaw))
                require(all(a-EPS <= c <= b+EPS
                            for a, b, c in zip(*lv_bounds, (x+i-1, y-0.45, z+5.60))),
                        f"{item['id']}: LV lead misses catalog pad")
                checked += 1
    return checked


def segment_intersects_box(first, last, box, radius):
    enter, leave = 0.0, 1.0
    for a, b, lower, upper in zip(first, last, *box):
        lower, upper = lower-radius, upper+radius
        delta = b-a
        if abs(delta) < EPS:
            if not lower <= a <= upper:
                return False
            continue
        near, far = sorted(((lower-a)/delta, (upper-a)/delta))
        enter, leave = max(enter, near), min(leave, far)
        if enter > leave:
            return False
    return True


def vector_difference(a, b):
    return tuple(x-y for x, y in zip(a, b))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def segment_distance(first, last, other_first, other_last):
    """길이가 있는 두 3차원 중심선 사이의 거리."""
    along = vector_difference(last, first)
    across = vector_difference(other_last, other_first)
    between = vector_difference(first, other_first)
    a, b, c = dot(along, along), dot(along, across), dot(across, across)
    h, k = dot(along, between), dot(across, between)
    determinant = a*c - b*b
    t = max(0, min(1, (b*k-c*h)/determinant)) if determinant > 1e-12 else 0
    u = (b*t+k)/c
    if not 0 <= u <= 1:
        u = max(0, min(1, u))
        t = max(0, min(1, (b*u-h)/a))
    closest = tuple(value + t*delta for value, delta in zip(first, along))
    other_closest = tuple(value + u*delta for value, delta in zip(other_first, across))
    return dist(closest, other_closest)


def check_conductors(registry, static, road_box, grounded):
    conductors = {model.get("name"): model for model in static if model.get("name").endswith("_conductors")}
    require(set(conductors) == {f"{bay['id']}_conductors" for bay in registry["bays"]}, "Missing bay conductors")
    bus, = [model for model in static if model.get("name") == registry["ais_bus"]["id"]]
    lowest = float("inf")
    segments = []
    bay_endpoints = defaultdict(list)
    chains = defaultdict(list)
    for model in [bus, *conductors.values()]:
        require(not model.findall(".//collision"), f"{model.get('name')}: conductors are visual only")
        for visual in model.findall(".//visual"):
            label = f"{model.get('name')}/{visual.get('name')}"
            phase = visual.get("name")[0]
            require(phase in registry["phases"], f"{label}: invalid phase")
            radius, length = (float(visual.findtext(f"geometry/cylinder/{tag}")) for tag in ("radius", "length"))
            require(radius > 0 and length > 0, f"{label}: nonpositive diameter or length")
            x, y, z, _, pitch, yaw = pose(visual)
            dx = sin(pitch)*cos(yaw)*length/2
            dy = sin(pitch)*sin(yaw)*length/2
            dz = cos(pitch)*length/2
            first, last = (x-dx, y-dy, z-dz), (x+dx, y+dy, z+dz)
            segments.append((phase, label, radius, first, last))
            bay_endpoints[model.get("name"), phase].extend((first, last))
            group, index = label.rsplit("_", 1)
            chains[group].append((int(index), first, last))
            for structure, bounds in grounded:
                require(not segment_intersects_box(first, last, bounds, radius),
                        f"{label}: conductor penetrates {structure}")
            # 머리 위를 지나는 도체 선분을 길이 방향으로 투영해 도로 폭 안만 남긴다.
            if max(y-dy, y+dy)+radius < road_box[0][1] or min(y-dy, y+dy)-radius > road_box[1][1]:
                continue
            if abs(dy) < EPS:
                road_min_z = z-abs(dz)-radius
            else:
                times = sorted((edge-y)/dy for edge in (road_box[0][1]-radius, road_box[1][1]+radius))
                road_min_z = min(z+max(-1, times[0])*dz, z+min(1, times[1])*dz)-radius
            lowest = min(lowest, road_min_z)
            require(road_min_z >= road_box[1][2], f"{label}: low road crossing")

    for name, chain in chains.items():
        chain.sort()
        require([index for index, _, _ in chain] == list(range(1, len(chain)+1)), f"{name}: missing wire segment")
        require(all(dist(previous[2], following[1]) < EPS for previous, following in zip(chain, chain[1:])),
                f"{name}: disconnected wire segments")

    phase_gap = float("inf")
    for (phase, label, radius, first, last), (other_phase, other_label, other_radius, a, b) in combinations(segments, 2):
        if phase == other_phase:
            continue
        gap = segment_distance(first, last, a, b) - radius - other_radius
        require(gap >= -EPS, f"Generated conductors touch across phases: {label}/{other_label}")
        phase_gap = min(phase_gap, gap)
    require(lowest < float("inf"), "Missing overhead crossing")
    equipment = {item["id"]: item for item in registry["equipment"]}
    for bay in registry["bays"]:
        for i, phase in enumerate(registry["phases"]):
            endpoints = bay_endpoints[f"{bay['id']}_conductors", phase]
            ids = bay["series_north_to_south"] + [item for branch in bay["branches"].values() for item in branch]
            if "incoming" in bay:
                gantry_tip = (bay["center_x_m"] + phase_offsets(3.6)[i], 36.75 + 0.33*0.32, 6.2)
                require(any(dist(gantry_tip, endpoint) < EPS for endpoint in endpoints),
                        f"{bay['id']}/{phase}: missing gantry jumper connection")
            for name in ids:
                for pin in terminals(equipment[name], i):
                    require(any(dist(pin, endpoint) < EPS for endpoint in endpoints),
                            f"{name}/{phase}: conductor end is missing at the terminal")
            bus_y, bus_z = registry["ais_bus"]["phase_y_m"][i], registry["ais_bus"]["z_m"]
            require(any(abs(y-bus_y) < EPS and abs(z-bus_z) < EPS for _, y, z in endpoints),
                    f"{bay['id']}/{phase}: no matching common bus tap")
    return lowest, phase_gap


def check_gazebo_schema():
    env = os.environ.copy()
    for name in ("GZ_SIM_RESOURCE_PATH", "SDF_PATH"):
        env[name] = os.pathsep.join(filter(None, (str(SIM / "models"), env.get(name))))
    for world in ("asset_test", "substation", "substation_baseline"):
        subprocess.run(["gz", "sdf", "-k", str(SIM / "worlds" / f"{world}.sdf")], check=True, env=env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gazebo", action="store_true", help="현재 월드, asset 시험 월드, 복구 월드도 gz sdf로 검사한다")
    args = parser.parse_args()
    try:
        assets = validate_assets()
        registry = json.loads(REGISTRY.read_text())
        smoke, _, smoke_robots = parse_world("asset_test", assets)
        require(not smoke_robots and smoke == {"LA_SMOKE_TEST": (assets["LA"], (0, 0, 0, 0, 0, 0))}, "Incorrect smoke test asset")
        expected = registry_instances(registry, assets)
        instances, static, robots = parse_world("substation", assets)
        terminal_count = check_terminal_meshes(registry, assets)
        clearance, phase_gap = check_layout(registry, instances, expected, static)
        robot, robot_shapes = validate_robot()
        envelope, (robot_gap, robot_neighbour) = check_robot(robot, robot_shapes, robots, registry, instances, static)
        check_drive_setup(robot)
        if args.gazebo:
            check_gazebo_schema()
    except (ValueError, OSError, ET.ParseError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Validation failed: {error}\n")
    print(f"{sum(COUNTS.values())} functional units, {len(expected)} physical equipment instances")
    print(f"{len(instances)} mesh instances, {len(static)} procedural models")
    print(f"{sum(asset['triangles'] for asset, _ in instances.values())} catalog triangles before rendering")
    print(f"Patrol road lowest conductor envelope: {clearance:.2f} m above grade")
    print(f"{terminal_count} catalog contact envelopes verified against leads")
    print(f"Generated cross-phase conductor envelope gap: {phase_gap:.3f} m")
    size = " x ".join(f"{upper-lower:.3f}" for lower, upper in zip(*envelope))
    print(f"Patrol robot envelope {size} m, wheels on the ground, {robot_gap:.2f} m to {robot_neighbour}")


if __name__ == "__main__":
    main()
