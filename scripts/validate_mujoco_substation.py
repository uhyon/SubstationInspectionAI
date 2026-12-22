#!/usr/bin/env python3
"""Compare the compiled MuJoCo scene with v0.1.0 SDF, GLB and patrol metadata."""

import argparse
import json
from math import cos, sin
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter, process_time
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from convert_substation_to_mujoco import COLLISION_GROUP, OUTPUT, VIEWS, WORLDS, convert, source_models, xml
from substation_glb import read_parts
from substation_sdf import SIM
from validate_substation import (
    COUNTS, REGISTRY, check_patrol_routes, overlaps, parse_world, pose, registry_instances, require, validate_assets,
)

ATOL = 2e-5  # metres (and a separate absolute tolerance for unit vectors)


def peak_rss_mib():
    if sys.platform == "win32":
        return None
    from resource import RUSAGE_SELF, getrusage

    return round(getrusage(RUSAGE_SELF).ru_maxrss / (1024**2 if sys.platform == "darwin" else 1024), 2)


def close(actual, expected, label):
    np.testing.assert_allclose(actual, expected, atol=ATOL, rtol=0, err_msg=label)


def frame(node):
    x, y, z, roll, pitch, yaw = pose(node)
    rx = np.array([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    ry = np.array([[cos(pitch), 0, sin(pitch)], [0, 1, 0], [-sin(pitch), 0, cos(pitch)]])
    rz = np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])
    return np.array([x, y, z]), rz @ ry @ rx


def world_mesh(model, data, geom_id):
    mesh = model.geom_dataid[geom_id]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    position = data.geom_xpos[geom_id]
    rotation = data.geom_xmat[geom_id].reshape(3, 3)
    return model.mesh_vert[start:start + count] @ rotation.T + position


def check_mesh(model, data, shape, geom_ids, position, rotation, catalog):
    node = shape.find("geometry/mesh")
    path = SIM / "models" / node.findtext("uri").removeprefix("model://")
    scale = tuple(map(float, node.findtext("scale", "1 1 1").split()))
    if path.suffix == ".glb":
        key = path, scale
        if key not in catalog:
            catalog[key] = list(read_parts(path, scale))
        parts = catalog[key]
    else:
        vertices = np.array([line.split()[1:] for line in path.read_text().splitlines()
                             if line.startswith("v ")], dtype=float) * scale
        face_count = sum(line.startswith("f ") for line in path.read_text().splitlines())
        parts = [(0, {"baseColorFactor": [1, 1, 1, 1]}, vertices, None, range(face_count))]
    require(len(geom_ids) == len(parts), f"{path.name}: wrong number of material meshes")
    for geom_id, (_, pbr, vertices, _, faces) in zip(geom_ids, parts):
        geom = model.geom(geom_id)
        actual = world_mesh(model, data, geom_id)
        expected = vertices @ rotation.T + position
        # MuJoCo recenters/reorients each mesh. Verify its compiled world geometry
        # in original vertex order against the finished asset in SDF coordinates.
        close(actual, expected, geom.name)
        mesh = model.mesh(geom.dataid[0])
        require(mesh.facenum[0] == len(faces), f"{geom.name}: changed triangle count")
        material = model.mat(geom.matid[0])
        close(material.rgba, pbr["baseColorFactor"], material.name)
        if path.suffix == ".glb":
            start = mesh.faceadr[0]
            np.testing.assert_array_equal(model.mesh_face[start:start + len(faces)], faces)
        else:
            texture = shape.findtext("material/pbr/metal/albedo_map")
            require(Path(texture).stem in {model.tex(i).name for i in material.texid if i >= 0},
                    f"{geom.name}: wrong texture")
            require(mesh.texcoordadr[0] >= 0, f"{geom.name}: missing UV map")


def check_geometry(model, data, selection, registry, asset_bounds):
    source = "asset_test" if selection == "asset_test" else "substation"
    sdf = ET.parse(SIM / "worlds" / f"{source}.sdf").find("world")
    catalog, checked, obstacles = {}, set(), []
    stats = {"source_models": 0, "visuals": 0, "collisions": 0}
    close(model.opt.timestep, float(sdf.findtext("physics/max_step_size")), "time step")
    for name, placement, source_model in source_models(sdf, selection):
        stats["source_models"] += 1
        pos, rot = frame(placement)
        body = data.body(name)
        close(body.xpos, pos, name)
        close(body.xmat.reshape(3, 3), rot, name)
        mesh_points = []
        for link in source_model.findall("link"):
            lp, lr = frame(link)
            for shape in list(link.findall("visual")) + list(link.findall("collision")):
                prefix = f"{name}/{link.get('name')}/{shape.tag}/{shape.get('name')}"
                position, rotation = frame(shape)
                position = pos + rot @ (lp + lr @ position)
                rotation = rot @ lr @ rotation
                collision = shape.tag == "collision"
                geom_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, prefix)]
                if shape.find("geometry/mesh") is not None:
                    geom_ids = []
                    while (geom_id := mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                                       f"{prefix}_{len(geom_ids)}")) >= 0:
                        geom_ids.append(geom_id)
                    check_mesh(model, data, shape, geom_ids, position, rotation, catalog)
                    if name in asset_bounds:
                        mesh_points.extend((world_mesh(model, data, i) - pos) @ rot for i in geom_ids)
                else:
                    geom_id, = geom_ids
                    require(geom_id >= 0, f"Missing geom {prefix}")
                    geom = model.geom(geom_id)
                    kind, = shape.find("geometry")
                    close(data.geom_xpos[geom_id], position, prefix)
                    close(data.geom_xmat[geom_id].reshape(3, 3), rotation, prefix)
                    if kind.tag == "box":
                        size = np.array(kind.findtext("size").split(), dtype=float) / 2
                        close(geom.size, size, prefix)
                        require(geom.type[0] == mujoco.mjtGeom.mjGEOM_BOX, prefix)
                    else:
                        size = [float(kind.findtext("radius")), float(kind.findtext("length")) / 2]
                        close(geom.size[:2], size, prefix)
                        require(geom.type[0] == mujoco.mjtGeom.mjGEOM_CYLINDER, prefix)
                    if collision:
                        extent = np.abs(rotation) @ geom.size
                        bounds = (position - extent, position + extent)
                        if prefix == "site/body/collision/site_gravel_collision":
                            close(bounds, [[-50, -40, -0.36], [50, 40, 0]], "site bounds")
                        elif selection == "substation":
                            obstacles.append((prefix, bounds))
                    else:
                        rgba = list(map(float, shape.findtext("material/diffuse").split()))
                        rgba[3] *= 1 - float(shape.findtext("transparency", "0"))
                        close(geom.rgba, rgba, prefix)
                for geom_id in geom_ids:
                    geom = model.geom(geom_id)
                    require(geom.contype[0] == geom.conaffinity[0] == int(collision), prefix)
                    require(geom.group[0] == (COLLISION_GROUP if collision else 0), prefix)
                stats["collisions" if collision else "visuals"] += len(geom_ids)
                checked.update(geom_ids)
        if name in asset_bounds:
            asset = asset_bounds[name]
            local = np.vstack(mesh_points)
            lower, upper = local.min(axis=0), local.max(axis=0)
            expected_lower, expected_upper = asset["runtime_bounds_z_up_m"]
            close(lower, expected_lower, name)
            if asset["model"] == "substation_es_finished":
                # The manifest rounds the opened blade height up to a conservative envelope.
                close(upper[:2], expected_upper[:2], name)
                require(0 <= expected_upper[2] - upper[2] < 0.01, f"{name}: opened blade height")
            else:
                close(upper, expected_upper, name)
    require(checked == set(range(model.ngeom)), "Unexpected geoms in compiled world")
    if selection == "substation":
        road = registry["patrol_road"]
        corridor = ([road["x_limits_m"][0], road["y_limits_m"][0], 0],
                    [road["x_limits_m"][1], road["y_limits_m"][1], road["overhead_visual_min_z_m"]])
        for name, bounds in obstacles:
            require(not overlaps(corridor, bounds, (0, 1, 2)), f"Main patrol corridor obstructed by {name}")
        check_patrol_routes(registry, obstacles)
        for name, view in json.loads(VIEWS.read_text(encoding="utf-8")).items():
            camera = data.camera(name)
            eye = np.array(view["eye_xyz_m"])
            forward = np.array(view["look_at_xyz_m"]) - eye
            close(camera.xpos, eye, name)
            close(-camera.xmat.reshape(3, 3)[:, 2], forward / np.linalg.norm(forward), name)
    return stats


def step_static(model, data, steps):
    require(model.njnt == model.nv == model.nsensor == 0 and not model.body_weldid.any(),
            "Found a moving body, joint or sensor in the static world")
    before = data.geom_xpos.copy(), data.geom_xmat.copy()
    start = data.time
    wall, cpu = perf_counter(), process_time()
    mujoco.mj_step(model, data, nstep=steps)
    cpu_elapsed, elapsed = process_time() - cpu, perf_counter() - wall
    close(data.time, start + steps * model.opt.timestep, "simulation time")
    np.testing.assert_array_equal(data.geom_xpos, before[0])
    np.testing.assert_array_equal(data.geom_xmat, before[1])
    require(data.ncon == 0 and not any(data.warning.number), "Unexpected static contacts or simulator warning")
    return {"steps": steps, "elapsed_s": round(elapsed, 5), "cpu_percent": round(100 * cpu_elapsed / elapsed, 1),
            "wall_us_per_step": round(elapsed * 1e6 / steps, 3), "peak_rss_mib": peak_rss_mib()}


def check_contacts(path):
    # Temporary test geoms only. Drop two spheres onto existing collision surfaces.
    root = ET.parse(path).getroot()
    for asset in root.findall("asset/*[@file]"):
        asset.set("file", (path.parent / asset.get("file")).resolve().as_posix())
    world = root.find("worldbody")
    floor_geom = "site/body/collision/site_gravel_collision"
    equipment_geom = "TR01/body/collision/equipment_envelope"
    target = world.find(f".//geom[@name='{equipment_geom}']")
    transformer = world.find("body[@name='TR01']")
    target_pos = (np.array(transformer.get("pos").split(), dtype=float)
                  + np.array(target.get("pos").split(), dtype=float))
    target_top = target_pos[2] + float(target.get("size").split()[2])
    probes = [("road", (0, 0), 0.0, floor_geom), ("equipment", target_pos[:2], target_top, equipment_geom)]
    for name, xy, top, _ in probes:
        probe = xml(world, "body", name=name, pos=(*xy, top + 0.6))
        xml(probe, "freejoint")
        xml(probe, "inertial", pos=(0, 0, 0), mass=1, diaginertia=(0.004, 0.004, 0.004))
        xml(probe, "geom", name=name, type="sphere", size=0.1)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=2000)
    contacts = {frozenset((contact.geom1, contact.geom2)) for contact in data.contact}
    for name, _, top, target_name in probes:
        pair = frozenset((model.geom(name).id, model.geom(target_name).id))
        require(pair in contacts, f"{name}: missing contact with {target_name}")
        require(abs(data.body(name).xpos[2] - top - 0.1) < 0.003, f"{name}: sphere failed to settle")
    print("Drop probes settled on the patrol road and transformer envelope")


def regenerate(selection, bundle):
    def snapshot(root):
        return {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}

    with TemporaryDirectory() as first, TemporaryDirectory() as second:
        first, second = Path(first), Path(second)
        convert(selection, first)
        convert(selection, second)
        reference = snapshot(first)
        require(reference == snapshot(second), "Regeneration is not byte stable")
        require(all((bundle / path).read_bytes() == data for path, data in reference.items()),
                "Bundle differs from a fresh conversion")
        print(f"{selection}: {len(reference)} generated files match both clean builds byte-for-byte")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=WORLDS, default="substation")
    parser.add_argument("--bundle", type=Path, default=OUTPUT)
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--regenerate", action="store_true")
    parser.add_argument("--contacts", action="store_true", help="Drop test spheres in the full world")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    if args.contacts and args.scene != "substation":
        parser.error("--contacts requires the full substation")
    path = args.bundle / "worlds" / f"{args.scene}.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    registry = json.loads(REGISTRY.read_text(encoding="utf-8"))
    assets = validate_assets()
    if args.scene == "substation":
        expected = registry_instances(registry, assets)
        for name, (_, expected_pose) in expected.items():
            body = data.body(name)
            close(body.xpos, expected_pose[:3], name)
            yaw = expected_pose[5]
            close(body.xmat.reshape(3, 3)[:, 0], [cos(yaw), sin(yaw), 0], name)
        print(f"{sum(COUNTS.values())} functional units, {len(expected)} registered physical instances")
        instances, _ = parse_world("substation", assets)
        asset_bounds = {name: asset for name, (asset, _) in instances.items()}
    elif args.scene == "asset_test":
        asset_bounds = {"LA_SMOKE_TEST": assets["LA"]}
    else:
        asset_bounds = {"TR01": assets["TR"]}
    stats = check_geometry(model, data, args.scene, registry, asset_bounds)
    print(json.dumps(stats | step_static(model, data, args.steps)))
    if args.contacts:
        check_contacts(path)
    if args.regenerate:
        regenerate(args.scene, args.bundle)


if __name__ == "__main__":
    main()
