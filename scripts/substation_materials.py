"""Convert catalog vertex palettes to explicit materials and build local surface tiles."""

from collections import Counter
from math import hypot
from random import Random
import struct
import zlib

from substation_sdf import SIM, element, geometry

SURFACES = SIM / "models" / "substation_surfaces"


def bake_palette(kind, document, binary):
    materials = {}
    mixed_primitives = 0
    for node in document["nodes"]:
        if "mesh" not in node:
            continue
        part = node["name"]
        for primitive in document["meshes"][node["mesh"]]["primitives"]:
            accessor = document["accessors"][primitive["attributes"].pop("COLOR_0")]
            view = document["bufferViews"][accessor["bufferView"]]
            if accessor["type"] not in {"VEC3", "VEC4"} or accessor["componentType"] != 5126:
                raise ValueError(f"{kind}/{part}: unsupported catalog palette encoding")
            start = 8 + view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
            stride = view.get("byteStride", 4 * int(accessor["type"][-1]))
            colors = Counter(struct.unpack_from("<3f", binary, start + i*stride)
                             for i in range(accessor["count"]))
            mixed_primitives += len(colors) > 1
            rgb = colors.most_common(1)[0][0][:3]
            rgb, metalness, roughness = finish(kind, part, rgb)
            key = (tuple(round(channel, 5) for channel in rgb), metalness, roughness)
            index = materials.setdefault(key, len(materials))
            primitive["material"] = index
    document["materials"] = [
        {"name": f"{kind.lower()}_finish_{i}",
         "pbrMetallicRoughness": {"baseColorFactor": [*rgb, 1],
                                  "metallicFactor": metal, "roughnessFactor": rough}}
        for (rgb, metal, rough), i in materials.items()
    ]
    return len(materials), mixed_primitives


def finish(kind, part, rgb):
    if any(word in part for word in ("footing", "plinth", "pile-cap")):
        return (0.41, 0.41, 0.37), 0, 0.93
    if kind == "TR" and part.startswith(("main-tank", "tank", "top-flange", "radiator")) and "valve" not in part:
        return (0.155, 0.225, 0.191), 0.08, 0.58
    if ("porcelain" in part or "insulator" in part or "divider-section" in part
        or "arrester-section" in part or "-disc-" in part or "-post-" in part or "shed-" in part
        or (kind == "BUS_POST" and part == "core")):
        return ((0.24, 0.155, 0.10) if rgb[0] < 0.5 else (0.36, 0.29, 0.226)), 0, 0.36
    if any(word in part for word in ("terminal", "-pad", "-stud", "blade", "strap", "jaw", "conductor", "jumper",
                                    "shield-wire", "-clamp", "cap", "upper-ring")):
        return rgb, 0.38, 0.42
    if (kind == "GANTRY" or any(word in part for word in ("frame", "base-plate", "pedestal", "support", "mounting", "leg"))):
        return (0.39, 0.44, 0.46), 0.32, 0.52
    return rgb, 0.06, 0.68


def write_png(path, size, pixels):
    def chunk(tag, payload):
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload))

    scanlines = b"".join(b"\0" + bytes(channel for rgb in pixels[y:y+size] for channel in rgb)
                         for y in range(0, size*size, size))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(scanlines, 9)) + chunk(b"IEND", b""))


def prepare_surface_tiles():
    dest = SURFACES / "textures"
    dest.mkdir(parents=True, exist_ok=True)
    size = 128
    for seed, name, base, variation in (
            (31, "gravel", (129, 119, 103), 30),
            (41, "asphalt", (75, 79, 80), 12),
            (53, "concrete", (167, 165, 154), 9)):
        rng = Random(seed)
        pixels = [tuple(c + jitter for c in base) for jitter in
                  (rng.randint(-variation, variation) for _ in range(size*size))]
        if name == "gravel":
            # Draw periodic pebble silhouettes into the 2D tile, including wrap-around.
            for _ in range(1500):
                x, y = rng.randrange(size), rng.randrange(size)
                width, length = rng.randint(1, 3), rng.randint(1, 3)
                shade = rng.randint(-42, 43)
                for dy in range(-length, length+1):
                    for dx in range(-width, width+1):
                        if hypot(dx/width, dy/length) > 1:
                            continue
                        light = shade - dy*8 - dx*2
                        pixels[(y+dy) % size*size + (x+dx) % size] = tuple(c + light for c in base)
        write_png(dest / f"{name}.png", size, pixels)


def surface_overlay(link, name, patches, texture, period):
    """Emit coplanar UV-mapped quads at their specified XYZ coordinates."""
    dest = SURFACES / "meshes" / f"{name}.obj"
    dest.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# Generated surface quads", "vn 0 0 1"]
    for index, (xmin, xmax, ymin, ymax, z) in enumerate(patches):
        points = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
        lines.extend(f"v {x:.6f} {y:.6f} {z:.6f}" for x, y in points)
        lines.extend(f"vt {x/period:.6f} {y/period:.6f}" for x, y in points)
        a, b, c, d = (4*index + j for j in range(1, 5))
        for triangle in ((a, b, c), (a, c, d)):
            lines.append("f " + " ".join(f"{i}/{i}/1" for i in triangle))
    dest.write_text("\n".join(lines) + "\n")
    visual = geometry(link, "visual", name, (0, 0, 0, 0, 0, 0), "mesh",
                      (f"model://substation_surfaces/meshes/{dest.name}", (1, 1, 1)))
    element(visual, "cast_shadows", "false")
    material = element(visual, "material")
    element(material, "ambient", "0.8 0.8 0.8 1")
    element(material, "diffuse", "1 1 1 1")
    metal = element(element(material, "pbr"), "metal")
    element(metal, "albedo_map", f"model://substation_surfaces/textures/{texture}.png")
    element(metal, "metalness", 0)
    element(metal, "roughness", 0.94)
