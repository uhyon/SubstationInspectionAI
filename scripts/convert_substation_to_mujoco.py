#!/usr/bin/env python3
"""Convert the v0.1.0 local static SDF and its final visual assets to MJCF."""

import argparse
import json
from math import atan, cos, degrees, radians, sin, tan
from pathlib import Path
from shutil import copyfile
from xml.etree import ElementTree as ET

import numpy as np

from substation_glb import read_parts, write_msh
from substation_sdf import SIM, write_xml

OUTPUT = SIM / "mujoco"
VIEWS = SIM / "config/camera_views.yaml"
WIDTH, HEIGHT = 1199, 952
WORLDS = ("asset_test", "transformer_test", "substation")
VISUAL_GROUP, COLLISION_GROUP = 0, 3


def xml(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {
        key: " ".join(f"{value:.12g}" for value in values)
        if isinstance(values, (list, tuple, np.ndarray)) else str(values)
        for key, values in attrs.items()
    })


def values(node, key, default=""):
    return [float(value) for value in node.findtext(key, default).split()]


def sdf_pose(node):
    pose = node.find("pose")
    if pose is not None and pose.attrib:
        raise ValueError(f"Unsupported SDF pose attributes on {node.attrib}")
    x, y, z, roll, pitch, yaw = values(node, "pose", "0 0 0 0 0 0")
    cr, cp, cy = (cos(angle / 2) for angle in (roll, pitch, yaw))
    sr, sp, sy = (sin(angle / 2) for angle in (roll, pitch, yaw))
    # SDFormat fixed-axis roll, pitch, yaw: Rz(yaw) Ry(pitch) Rx(roll).
    return {"pos": (x, y, z), "quat": (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                       cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)}


def model_resource(uri):
    root = SIM / "models"
    if not uri.startswith("model://"):
        raise ValueError(f"Expected a local model URI, got {uri}")
    path = (root / uri.removeprefix("model://")).resolve()
    if not path.is_relative_to(root.resolve()) or not path.exists():
        raise ValueError(f"Invalid local model URI {uri}")
    return path


def source_models(world, selection):
    if selection != "transformer_test":
        yield from ((node.get("name"), node, node) for node in world.findall("model"))
    for include in world.findall("include"):
        name = include.findtext("name")
        if selection == "transformer_test" and name != "TR01":
            continue
        model = ET.parse(model_resource(include.findtext("uri")) / "model.sdf").find("model")
        if sdf_pose(model) != {"pos": (0, 0, 0), "quat": (1, 0, 0, 0)}:
            raise ValueError(f"{name}: expected an identity pose inside the included model")
        yield name, include, model


class Assets:
    def __init__(self, root, directory):
        self.root = root
        self.directory = directory
        self.meshes = {}
        self.textures = {}

    def copy(self, path):
        # Keep bundles relocatable, including custom output directories on Windows.
        name = path.name
        copyfile(path, self.directory / name)
        return f"../assets/{name}"

    def surface(self, path, scale, source_material):
        texture_path = model_resource(source_material.findtext("pbr/metal/albedo_map"))
        if texture_path not in self.textures:
            self.textures[texture_path] = texture_path.stem
            xml(self.root, "texture", name=texture_path.stem, type="2d", file=self.copy(texture_path))
        name = path.stem
        xml(self.root, "mesh", name=name, file=self.copy(path), scale=scale, inertia="shell")
        xml(self.root, "material", name=name, texture=self.textures[texture_path],
            rgba=values(source_material, "diffuse"), specular=0, shininess=0)
        return [name]

    def catalog(self, path, scale):
        key = path, tuple(scale)
        if key not in self.meshes:
            names = []
            stem = path.stem + "_" + "_".join(format(value, ".12g") for value in scale)
            for index, pbr, vertices, normals, faces in read_parts(path, scale):
                name = f"{stem}_{index}"
                filename = name + ".msh"
                write_msh(self.directory / filename, vertices, normals, faces)
                xml(self.root, "mesh", name=name, file=f"../assets/{filename}", inertia="shell")
                # The classic renderer uses local specular lighting. Preserve the base
                # RGBA and map PBR factors to its specular and shininess controls.
                xml(self.root, "material", name=name, rgba=pbr["baseColorFactor"],
                    specular=0.12 + 0.35 * pbr["metallicFactor"], shininess=1 - pbr["roughnessFactor"])
                names.append(name)
            self.meshes[key] = names
        return self.meshes[key]


def add_geom(body, assets, shape, name):
    collision = shape.tag == "collision"
    common = dict(name=name, **sdf_pose(shape), group=COLLISION_GROUP if collision else VISUAL_GROUP,
                  contype=int(collision), conaffinity=int(collision))
    geometry, = shape.find("geometry")
    if geometry.tag == "mesh" and not collision:
        path = model_resource(geometry.findtext("uri"))
        scale = values(geometry, "scale", "1 1 1")
        if path.suffix == ".glb":
            meshes = assets.catalog(path, scale)
        elif path.suffix == ".obj":
            meshes = assets.surface(path, scale, shape.find("material"))
        else:
            raise ValueError(f"Unsupported SDF visual asset: {path}")
        for index, mesh in enumerate(meshes):
            xml(body, "geom", **(common | {"name": f"{name}_{index}"}), type="mesh", mesh=mesh, material=mesh)
        return
    if geometry.tag == "box":
        size = [extent / 2 for extent in values(geometry, "size")]
    elif geometry.tag == "cylinder":
        size = [float(geometry.findtext("radius")), float(geometry.findtext("length")) / 2]
    else:
        raise ValueError(f"Unsupported {shape.tag} geometry {geometry.tag}: {name}")
    rgba = (0.85, 0.24, 0.1, 0.42) if collision else values(shape, "material/diffuse", "1 1 1 1")
    if not collision:
        rgba[3] *= 1 - float(shape.findtext("transparency", "0"))
    xml(body, "geom", **common, type=geometry.tag, size=size, rgba=rgba)


def camera_fovy(hfov, width, height):
    return degrees(2 * atan(tan(radians(hfov) / 2) * height / width))


def add_cameras(body, selection, hfov):
    if selection == "substation":
        views = json.loads(VIEWS.read_text(encoding="utf-8"))
    elif selection == "asset_test":
        views = {"arrester": {"eye_xyz_m": [5, -6, 4], "look_at_xyz_m": [0, 0, 1.65]}}
    else:
        views = {"transformer": json.loads(VIEWS.read_text(encoding="utf-8"))["transformer"]}
    for name, view in views.items():
        eye = np.array(view["eye_xyz_m"])
        outward = eye - view["look_at_xyz_m"]
        outward = outward / np.linalg.norm(outward)
        right = np.cross([0, 0, 1], outward)
        right /= np.linalg.norm(right)
        up = np.cross(outward, right)
        xml(body, "camera", name=name, pos=eye, xyaxes=[*right, *up], fovy=camera_fovy(hfov, WIDTH, HEIGHT))


def convert(selection, output):
    source = "asset_test" if selection == "asset_test" else "substation"
    world = ET.parse(SIM / "worlds" / f"{source}.sdf").find("world")
    root = ET.Element("mujoco", model=selection)
    xml(root, "compiler", angle="radian", autolimits="true", fusestatic="false", inertiafromgeom="false")
    xml(root, "option", timestep=world.findtext("physics/max_step_size"))
    visual = xml(root, "visual")
    xml(visual, "global", offwidth=WIDTH, offheight=HEIGHT)
    xml(visual, "quality", offsamples=1)
    xml(visual, "map", znear=0.00025, zfar=15)
    xml(visual, "headlight", active=0)
    asset_dir = output / "assets"
    asset_dir.mkdir(parents=True, exist_ok=True)
    assets = Assets(xml(root, "asset"), asset_dir)
    # Gazebo's background is linear; the classic renderer stores display RGB.
    background = [1.055 * value**(1 / 2.4) - 0.055 if value > 0.0031308 else 12.92 * value
                  for value in values(world, "scene/background")[:3]]
    xml(assets.root, "texture", type="skybox", builtin="gradient", rgb1=background, rgb2=background,
        width=16, height=16)
    scene = xml(root, "worldbody")
    for light in world.findall("light"):
        if light.get("type") != "directional":
            raise ValueError("Only directional scene lights are supported")
        xml(scene, "light", name=light.get("name"), directional="true", castshadow="false",
            dir=values(light, "direction"), ambient=values(world, "scene/ambient")[:3],
            diffuse=values(light, "diffuse")[:3], specular=values(light, "specular")[:3])
    camera = world.find("gui/plugin[@filename='MinimalScene']")
    hfov = float(camera.findtext("horizontal_fov", "90"))
    add_cameras(scene, selection, hfov)
    for name, placement, model in source_models(world, selection):
        if model.findtext("static") != "true" or model.find("model") is not None:
            raise ValueError(f"{name}: expected a static model without nested models")
        body = xml(scene, "body", name=name, **sdf_pose(placement))
        links = model.findall("link")
        for link in links:
            link_body = body
            if len(links) != 1 or link.find("pose") is not None:
                link_body = xml(body, "body", name=f"{name}/{link.get('name')}", **sdf_pose(link))
            for shape in link:
                if shape.tag in {"visual", "collision"}:
                    label = f"{name}/{link.get('name')}/{shape.tag}/{shape.get('name')}"
                    add_geom(link_body, assets, shape, label)
    destination = output / "worlds" / f"{selection}.xml"
    write_xml(root, destination)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=[*WORLDS, "all"], default="substation")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    for selection in WORLDS if args.scene == "all" else (args.scene,):
        print(convert(selection, args.output.resolve()))


if __name__ == "__main__":
    main()
