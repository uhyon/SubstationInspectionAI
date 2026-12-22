"""Decode the self-contained, material-baked GLB assets used by the v0.1.0 SDF."""

from collections import defaultdict
import struct

import numpy as np

from prepare_assets import read_glb

COMPONENTS = {5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}


def accessor(document, binary, index, kind):
    spec = document["accessors"][index]
    view = document["bufferViews"][spec["bufferView"]]
    if spec["type"] != kind or "sparse" in spec or spec.get("normalized") or view["buffer"] != 0:
        raise ValueError(f"Unsupported GLB accessor {index}")
    width = {"SCALAR": 1, "VEC3": 3}[kind]
    dtype = np.dtype(COMPONENTS[spec["componentType"]])
    offset = view.get("byteOffset", 0) + spec.get("byteOffset", 0)
    stride = view.get("byteStride", width * dtype.itemsize)
    return np.ndarray((spec["count"], width), dtype, binary, offset, (stride, dtype.itemsize))


def read_parts(path, scale):
    document, chunk = read_glb(path.read_bytes())
    length, kind = struct.unpack_from("<I4s", chunk)
    if (kind != b"BIN\x00" or length != len(chunk) - 8 or document.get("images")
            or document.get("extensionsRequired") or len(document["buffers"]) != 1
            or "uri" in document["buffers"][0]):
        raise ValueError(f"{path}: expected the untextured, baked GLB with a single embedded buffer")
    binary = memoryview(chunk)[8:]
    parts = defaultdict(list)

    def visit(index, parent):
        node = document["nodes"][index]
        if any(key in node for key in ("translation", "rotation", "scale", "skin", "weights")):
            raise ValueError(f"{path}: expected matrix/static GLB nodes")
        # glTF serializes matrices column-major. The root already maps CAD mm/Z-up
        # to glTF m/Y-up. SDF scale follows the node transforms, before its pose.
        local = np.array(node["matrix"]).reshape((4, 4), order="F") if "matrix" in node else np.eye(4)
        transform = parent @ local
        if "mesh" in node:
            for primitive in document["meshes"][node["mesh"]]["primitives"]:
                if primitive.get("mode", 4) != 4 or "targets" in primitive:
                    raise ValueError(f"{path}: expected static triangle primitives")
                attrs = primitive["attributes"]
                if set(attrs) != {"POSITION", "NORMAL"}:
                    raise ValueError(f"{path}: expected positions/normals with baked materials")
                vertices = accessor(document, binary, attrs["POSITION"], "VEC3")
                normals = accessor(document, binary, attrs["NORMAL"], "VEC3")
                indices = (accessor(document, binary, primitive["indices"], "SCALAR")
                           if "indices" in primitive else np.arange(len(vertices)))
                linear = transform[:3, :3]
                vertices = vertices @ linear.T + transform[:3, 3]
                normals = normals @ np.linalg.inv(linear)
                normals /= np.linalg.norm(normals, axis=1, keepdims=True)
                faces = indices.reshape(-1, 3)
                if np.linalg.det(linear) < 0:
                    faces = faces[:, [0, 2, 1]]
                parts[primitive["material"]].append((vertices, normals, faces))
        for child in node.get("children", []):
            visit(child, transform)

    for index in document["scenes"][document.get("scene", 0)]["nodes"]:
        visit(index, np.diag([*scale, 1.0]))
    for index, meshes in sorted(parts.items()):
        vertices, normals, faces = [], [], []
        offset = 0
        for points, directions, triangles in meshes:
            vertices.append(points)
            normals.append(directions)
            faces.append(triangles.astype(np.int32) + offset)
            offset += len(points)
        pbr = document["materials"][index]["pbrMetallicRoughness"]
        if set(pbr) != {"baseColorFactor", "metallicFactor", "roughnessFactor"}:
            raise ValueError(f"{path}: expected baked PBR factors")
        yield index, pbr, np.vstack(vertices), np.vstack(normals), np.vstack(faces)


def write_msh(path, vertices, normals, faces):
    """Write the documented MuJoCo MSH layout, little-endian, with no UV layer."""
    header = struct.pack("<4i", len(vertices), len(normals), 0, len(faces))
    path.write_bytes(header + vertices.astype("<f4").tobytes()
                     + normals.astype("<f4").tobytes() + faces.astype("<i4").tobytes())
