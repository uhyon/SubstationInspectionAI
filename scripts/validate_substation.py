#!/usr/bin/env python3
"""Validate the substation registry, local resources and static layout."""

import argparse
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import combinations, product
import json
from math import cos, dist, isclose, sin
import os
import subprocess
from xml.etree import ElementTree as ET

from generate_substation import REGISTRY, ROUTES, phase_offsets, terminals
from prepare_assets import read_glb, source_metrics
from substation_sdf import SIM, VERSION, model_name

COUNTS = {"TR": 2, "CB": 4, "DS": 6, "CT": 4, "CVT": 2, "LA": 4, "ES": 4}
BANKS = {"CT", "CVT", "LA", "ES"}
BAY_X = {"LB01": -36, "TB01": -12, "TB02": 12, "LB02": 36}
EPS = 1e-5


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


def parse_world(name, assets):
    root = ET.parse(SIM / "worlds" / f"{name}.sdf").getroot()
    world = root.find("world")
    require(root.get("version") == VERSION and world.get("name") == name, f"{name}: incorrect SDF world")
    require(world.findtext("scene/shadows") == "false" and world.findtext("light/cast_shadows") == "false",
            f"{name}: shadows must start disabled")
    models = {asset["model"]: asset for asset in assets.values()}
    instances = {}
    for node in world.findall("include"):
        model_uri = node.findtext("uri")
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
    require(len(set(names)) == len(names) and not set(instances) & set(names), "Duplicate world entity")
    require(all(model.findtext("static") == "true" for model in static), f"{name}: nonstatic geometry")
    return instances, static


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
                # The simplified CT uses a separate, generated primary bar.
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
    """Distance between two finite three-dimensional centerlines."""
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
            # Clip the longitudinal projection of overhead segments to the road strip.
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
    parser.add_argument("--gazebo", action="store_true", help="Also validate the active, asset-test, and recovery worlds with gz sdf")
    args = parser.parse_args()
    try:
        assets = validate_assets()
        registry = json.loads(REGISTRY.read_text())
        smoke, _ = parse_world("asset_test", assets)
        require(smoke == {"LA_SMOKE_TEST": (assets["LA"], (0, 0, 0, 0, 0, 0))}, "Incorrect smoke test asset")
        expected = registry_instances(registry, assets)
        instances, static = parse_world("substation", assets)
        terminal_count = check_terminal_meshes(registry, assets)
        clearance, phase_gap = check_layout(registry, instances, expected, static)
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


if __name__ == "__main__":
    main()
