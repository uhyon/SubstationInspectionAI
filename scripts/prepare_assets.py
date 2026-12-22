#!/usr/bin/env python3
"""Build local Gazebo model packages from the pinned kernelCAD GLBs."""

import argparse
import hashlib
import json
from math import cos, pi, radians, sin
import struct
from xml.etree import ElementTree as ET

from substation_materials import bake_palette, prepare_surface_tiles
from substation_sdf import CONCRETE, SIM, VERSION, element, geometry, model_name, solid, static_model, write_xml

ASSETS = SIM / "assets"
CATALOG = "https://kernelcad.com/catalog/grid-substation"
DOWNLOADS = "https://mesh.kernelcad.com/catalog-downloads"

# Asset catalog, source URLs and pinned original payload digests.
SOURCES = {
    "BUS_POST": ("bus-post-insulator",
        "326eec029ed6ebd95a4eec97e20b775efc3da831da76c2fa637d77884cb4e5ba",
        "326eec029ed6ebd95a4eec97e20b775efc3da831da76c2fa637d77884cb4e5ba"),
    "CVT": ("capacitive-voltage-transformer",
        "9e47ea154fce18dc618ca5394b24f191a7e6360bd490aae6d3ec296c8c5c12b9",
        "9e47ea154fce18dc618ca5394b24f191a7e6360bd490aae6d3ec296c8c5c12b9"),
    "CT": ("current-transformer",
        "c84335a6165f3bd4f53b897cce56e27df9130091640026cb80d29629d2099230",
        "c84335a6165f3bd4f53b897cce56e27df9130091640026cb80d29629d2099230"),
    "ES": ("earthing-switch-stand",
        "555a6210b712fe02d3f74a3656d82b17d96e32be5481a06e1327c580bb85604a",
        "555a6210b712fe02d3f74a3656d82b17d96e32be5481a06e1327c580bb85604a"),
    "CB": ("live-tank-breaker",
        "152bd61b651654f13f2d76e28af4071af493e6fd18819fcd6e4195f7ab5674b5",
        "152bd61b651654f13f2d76e28af4071af493e6fd18819fcd6e4195f7ab5674b5"),
    "TR": ("main-power-transformer",
        "5984ab5703ee9e4f6d5bbf15e0bbea99f946a8435fc7a4721086c0bcb01548ca",
        "5984ab5703ee9e4f6d5bbf15e0bbea99f946a8435fc7a4721086c0bcb01548ca"),
    "GANTRY": ("overhead-line-gantry",
        "a9515cdae5f8b54673fd687cc244ea70c551695fc78e0af02f1c93f4f138e7bd",
        "a9515cdae5f8b54673fd687cc244ea70c551695fc78e0af02f1c93f4f138e7bd"),
    "LA": ("surge-arrester",
        "bcd4a180f168d4ab89fb7ee6f9273a9f84bf1234037e0f9b6f6e7344e4f7b9bb",
        "bcd4a180f168d4ab89fb7ee6f9273a9f84bf1234037e0f9b6f6e7344e4f7b9bb"),
    "DS": ("three-pole-disconnector",
        "0d1177fc0624b533b0d1f11115540e7b6e95182844e0b787f9223700c848d9a9",
        "0d1177fc0624b533b0d1f11115540e7b6e95182844e0b787f9223700c848d9a9"),
}

TITLES = {
    "TR": "Main Power Transformer",
    "CB": "Live Tank Circuit Breaker",
    "DS": "Three-Pole Disconnector",
    "CT": "Current Transformer",
    "CVT": "Capacitive Voltage Transformer",
    "LA": "Surge Arrester",
    "ES": "Earthing Switch Stand",
    "GANTRY": "Overhead Line Gantry",
    "BUS_POST": "Bus Post Insulator Stack",
}

CAD_ROOT = (
    0.001, 0, 0, 0, 0, 0, -0.001, 0, 0, 0.001, 0, 0, 0, 0, 0, 1,
)



def read_glb(payload):
    magic, version, length, json_size, json_tag = struct.unpack_from("<4sIII4s", payload)
    if (magic, version, length, json_tag) != (b"glTF", 2, len(payload), b"JSON"):
        raise ValueError("Invalid GLB header")
    end = 20 + json_size
    document = json.loads(payload[20:end])
    return document, payload[end:]


def encode_glb(document, binary_chunk):
    json_bytes = json.dumps(document, separators=(",", ":"), ensure_ascii=True).encode()
    json_bytes += b" " * (-len(json_bytes) % 4)
    return struct.pack("<4sIII4s", b"glTF", 2, 20 + len(json_bytes) + len(binary_chunk),
                       len(json_bytes), b"JSON") + json_bytes + binary_chunk


def source_metrics(document):
    root_id, = document["scenes"][document.get("scene", 0)]["nodes"]
    root = document["nodes"][root_id]
    if any(abs(actual - expected) > 1e-12 for actual, expected in zip(root["matrix"], CAD_ROOT)):
        raise ValueError("Unexpected kernelCAD axis or scale")
    if document.get("images") or any("uri" in buffer for buffer in document["buffers"]):
        raise ValueError("Asset is not a self-contained mesh")
    triangles = 0
    positions = []
    for index in root["children"]:
        node = document["nodes"][index]
        if set(node) != {"name", "mesh"}:
            raise ValueError(f"Unexpected source transform on {node['name']}")
        for primitive in document["meshes"][node["mesh"]]["primitives"]:
            if primitive.get("mode", 4) != 4:
                raise ValueError("Only triangle geometry is supported")
            position = primitive["attributes"]["POSITION"]
            positions.append(document["accessors"][position])
            count = document["accessors"][primitive.get("indices", position)]["count"]
            triangles += count // 3
    bounds = [[round(extreme(item[key][axis] for item in positions) / 1000, 6)
               for axis in range(3)] for key, extreme in (("min", min), ("max", max))]
    return bounds, triangles


def open_earthing_blade(document):
    blade, = [node for node in document["nodes"] if node.get("name") == "phase-1-blade"]
    # Pivot the single-pole blade upward around its south end in the CAD coordinates (mm).
    angle = radians(72)
    c, s = cos(angle), sin(angle)
    y, z = -190, 1395
    blade["matrix"] = [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0,
                       0, y - c*y + s*z, z - s*y - c*z, 1]


def build_asset(kind):
    stem, url_version, expected_digest = SOURCES[kind]
    raw = ASSETS / "raw" / f"{stem}.glb"
    payload = raw.read_bytes()
    digest = hashlib.sha256(payload).hexdigest()
    if digest != expected_digest:
        raise ValueError(f"{raw}: source SHA-256 mismatch")
    document, binary = read_glb(payload)
    bounds, triangles = source_metrics(document)
    original_bounds = [point.copy() for point in bounds]
    modifications = ["SDF: +90 degree mesh roll from glTF Y-up to world Z-up",
                     "SDF: separate primitive collision geometry"]
    if kind == "ES":
        open_earthing_blade(document)
        bounds[1][2] = 1.81  # Conservative upper bound of the rotated blade.
        modifications.append("GLB: rotate single-pole blade upward 72 degrees to depict normally open")
    scale = (1, 1, 1)
    if kind == "GANTRY":
        scale = (1, 1, 0.32)
        for point in bounds:
            point[1] = round(point[1] * 0.32, 6)
        modifications.append("SDF: compress north-south length to 32% to keep incoming stubs inside the site")

    material_count, mixed_primitives = bake_palette(kind, document, binary)
    payload = encode_glb(document, binary)
    modifications.append("GLB: bake vertex palette into explicit per-primitive PBR materials")
    name = model_name(kind)
    dest = SIM / "models" / name
    mesh = dest / "meshes" / f"{stem}.glb"
    mesh.parent.mkdir(parents=True, exist_ok=True)
    mesh.write_bytes(payload)
    config = ET.Element("model")
    element(config, "name", name)
    element(config, "version", "1.0")
    element(config, "sdf", "model.sdf", version=VERSION)
    element(config, "description", f"{TITLES[kind]} from kernelCAD (CC0 1.0)")
    write_xml(config, dest / "model.config")
    sdf = ET.Element("sdf", version=VERSION)
    link = static_model(sdf, name)
    solid(link, "catalog_mesh", (0, 0, 0),
          (f"model://{name}/meshes/{mesh.name}", scale), None, collide=False,
          shape="mesh", rotation=(pi / 2, 0, 0))

    link.find("visual/cast_shadows").text = "true"

    if kind == "GANTRY":
        for side, x in (("west", -6), ("east", 6)):
            geometry(link, "collision", f"{side}_tower", (x, 0, 6, 0, 0, 0), "box", (2.6, 0.83, 12))
    else:
        lo, hi = bounds
        height = min(hi[2], 4.2) if kind == "TR" else hi[2]
        geometry(link, "collision", "equipment_envelope",
                 ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, height / 2, 0, 0, 0),
                 "box", (hi[0] - lo[0], hi[1] - lo[1], height))
    write_xml(sdf, dest / "model.sdf")

    return {
        "name": TITLES[kind],
        "source_url": f"{CATALOG}/substation-{stem}/",
        "download_url": f"{DOWNLOADS}/{url_version}/grid-substation/substation-{stem}/substation-{stem}.glb",
        "license": "CC0-1.0",
        "source_format": "GLB",
        "source_path": raw.relative_to(SIM).as_posix(),
        "source_sha256": digest,
        "source_bytes": raw.stat().st_size,
        "source_bounds_z_up_m": original_bounds,
        "source_size_xyz_m": [round(b-a, 6) for a, b in zip(*original_bounds)],
        "triangles": triangles,
        "model": name,
        "runtime_mesh_path": mesh.relative_to(SIM).as_posix(),
        "runtime_sha256": hashlib.sha256(payload).hexdigest(),
        "runtime_bounds_z_up_m": bounds,
        "placeholder": False,
        "materials": material_count,
        "mixed_color_primitives": mixed_primitives,
        "modifications": modifications,
    }


def asset_test_world():
    from substation_sdf import include, world_sdf
    sdf, world = world_sdf("asset_test", (4.8, -6, 3.6), (0, 0, 1.2))
    base = static_model(world, "test_slab")
    solid(base, "slab", (0, 0, -0.1), (8, 8, 0.2), CONCRETE)
    include(world, model_name("LA"), "LA_SMOKE_TEST", (0, 0, 0))
    write_xml(sdf, SIM / "worlds" / "asset_test.sdf")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-test-only", action="store_true", help="Build only the single-surge-arrester smoke test")
    args = parser.parse_args()
    if args.asset_test_only:
        build_asset("LA")
    else:
        prepare_surface_tiles()
        manifest = {kind: build_asset(kind) for kind in SOURCES}
        (ASSETS / "asset_manifest.yaml").write_text(json.dumps(manifest, indent=2) + "\n")
    asset_test_world()


if __name__ == "__main__":
    main()
