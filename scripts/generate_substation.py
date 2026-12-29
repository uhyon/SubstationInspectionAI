#!/usr/bin/env python3
"""equipment_registry.yaml로 저장소용 Gazebo 변전소 월드를 만든다."""

import json
from math import ceil, cos, pi, sin
from xml.etree import ElementTree as ET

from substation_materials import surface_overlay
from substation_view import VIEWS
from substation_sdf import (
    CONCRETE, SIM, STEEL, cylinder_between, element, geometry, include, model_name, solid, static_model, world_sdf, write_xml,
)

REGISTRY = SIM / "config" / "equipment_registry.yaml"
ROUTES = SIM / "config" / "patrol_routes.yaml"
ROBOT = SIM / "config" / "patrol_robot.yaml"
GRAVEL = "0.49 0.47 0.40 1"
ASPHALT = "0.24 0.27 0.30 1"
WHITE = "0.87 0.88 0.83 1"
YELLOW = "0.94 0.65 0.13 1"
COPPER = "0.62 0.33 0.18 1"
TEAL = "0.24 0.45 0.45 1"



def world_point(item, local):
    x, y, z = item["xyz_m"]
    dx, dy, dz = local
    yaw = item.get("yaw_rad", 0)
    return (x + dx*cos(yaw) - dy*sin(yaw), y + dx*sin(yaw) + dy*cos(yaw), z + dz)


def phase_offsets(pitch):
    return (-pitch, 0, pitch)


def cable(link, name, points, radius=0.047, color=None):
    for index, (first, last) in enumerate(zip(points, points[1:]), 1):
        options = {"color": color} if color else {}
        cylinder_between(link, f"{name}_{index}", first, last, radius, **options)


def ground_and_perimeter(world, road, routes):
    ground = static_model(world, "site")
    solid(ground, "site_gravel", (0, 0, -0.18), (100, 80, 0.36), GRAVEL)
    x0, x1 = road["x_limits_m"]
    y0, y1 = road["y_limits_m"]
    surface_overlay(ground, "gravel_surface", [(-50, 50, -40, 40, 0.003)], "gravel", 0.7)
    access = [(*route["x_m"], *route["y_m"], 0.017) for route in routes]
    surface_overlay(ground, "patrol_asphalt", [(x0, x1, y0, y1, 0.017),
                    (31.75, 36.25, -22, -4, 0.017), *access], "asphalt", 0.9)
    for side, y in (("north", y1 - 0.25), ("south", y0 + 0.25)):
        solid(ground, f"edge_{side}", ((x0+x1)/2, y, 0.019), (x1-x0, 0.095, 0.006), WHITE, collide=False)
    for x in range(-44, 47, 6):
        solid(ground, f"centerline_{x}", (x, 0, 0.019), (3, 0.11, 0.006), YELLOW, collide=False)
    for route in routes:
        x, y = route["inspection_xy_m"]
        for sign in (-1, 1):
            solid(ground, f"{route['id']}_stop_{sign}", (x, y + sign*0.24, 0.02),
                  (0.9, 0.075, 0.005), YELLOW, collide=False)
    fence = static_model(world, "perimeter_fence")
    # 서쪽 출입구는 순찰 도로로 바로 이어진다.
    segments = (("north", (-49.5, 39.5), (49.5, 39.5)),
                ("south", (-49.5, -39.5), (49.5, -39.5)),
                ("east", (49.5, -39.5), (49.5, 39.5)),
                ("west_north", (-49.5, 4.25), (-49.5, 39.5)),
                ("west_south", (-49.5, -39.5), (-49.5, -4.25)))
    posts = set()
    for label, (x0, y0), (x1, y1) in segments:
        count = ceil(max(abs(x1-x0), abs(y1-y0)) / 3.6)
        dx, dy = (x1-x0)/count, (y1-y0)/count
        for i in range(count + 1):
            posts.add((round(x0+i*dx, 6), round(y0+i*dy, 6)))
        for index in range(count):
            cx, cy = x0 + (index+0.5)*dx, y0 + (index+0.5)*dy
            horizontal = dy == 0
            dims = (abs(dx), 0.05) if horizontal else (0.05, abs(dy))
            for rail, z in (("top", 2.15), ("mid", 1.15), ("bottom", 0.16)):
                solid(fence, f"{label}_{index}_{rail}", (cx, cy, z), (*dims, 0.075), STEEL,
                      collide=False)
            panel = element(fence, "visual", name=f"{label}_{index}_mesh")
            element(panel, "pose", (cx, cy, 1.14, 0, 0, 0))
            element(panel, "cast_shadows", "false")
            element(panel, "transparency", 0.76)
            geom = element(element(panel, "geometry"), "box")
            element(geom, "size", (*dims, 1.94))
            material = element(panel, "material")
            element(material, "ambient", "0.27 0.34 0.36 1")
            element(material, "diffuse", "0.27 0.34 0.36 1")
        size = (abs(x1-x0), 0.10, 2.26) if y0 == y1 else (0.10, abs(y1-y0), 2.26)
        geometry(fence, "collision", f"{label}_mesh", ((x0+x1)/2, (y0+y1)/2, 1.13, 0, 0, 0),
                 "box", size)
    for index, (x, y) in enumerate(sorted(posts)):
        solid(fence, f"post_{index}", (x, y, 1.19), (0.11, 0.11, 2.38), STEEL, collide=False)
    gate = static_model(world, "open_vehicle_gate")
    for side, y in (("north", 4.25), ("south", -4.25)):
        solid(gate, f"{side}_pillar", (-49.5, y, 1.3), (0.28, 0.28, 2.6), CONCRETE)
        solid(gate, f"{side}_open_panel", (-47.6, y, 1.08), (3.6, 0.11, 2.16), STEEL)


def buildings(world):
    building_specs = (
        ("switchgear_building", 0, -28, 33, 13, 5.9, "0.61 0.65 0.66 1"),
        ("control_room", 34, -27, 15, 10, 4.5, "0.72 0.72 0.65 1"),
    )
    for name, x, y, width, depth, height, wall in building_specs:
        link = static_model(world, name, (x, y, 0, 0, 0, 0))
        solid(link, "foundation", (0, 0, 0.12), (width + 0.8, depth + 0.7, 0.24), CONCRETE)
        solid(link, "shell", (0, 0, 0.24 + height/2), (width, depth, height), wall)
        solid(link, "roof", (0, 0, height + 0.43), (width + 0.7, depth + 0.7, 0.38), ASPHALT)
        solid(link, "north_trim", (0, depth/2 + 0.035, height - 0.6), (width, 0.07, 0.33), TEAL, collide=False)
        if name == "switchgear_building":
            for side, dx, color in (("A", -10, TEAL), ("B", 10, "0.30 0.39 0.54 1")):
                solid(link, f"door_{side}", (dx, depth/2 + 0.055, 1.55), (3.7, 0.10, 2.62), color, collide=False)
                solid(link, f"vent_{side}", (dx, depth/2 + 0.05, 4.1), (4.6, 0.08, 0.72), STEEL, collide=False)
            solid(link, "service_door", (0, depth/2 + 0.055, 1.46), (1.4, 0.10, 2.44), ASPHALT, collide=False)
        else:
            solid(link, "entry", (0, depth/2 + 0.055, 1.45), (1.6, 0.10, 2.42), TEAL, collide=False)
            for index, dx in enumerate((-5, -2.8, 2.8, 5)):
                solid(link, f"window_{index}", (dx, depth/2 + 0.055, 2.25), (1.7, 0.10, 1.11),
                      "0.28 0.44 0.53 1", collide=False)

    dock = static_model(world, "charging_station", (35.6, -8.5, 0, 0, 0, 0))
    solid(dock, "concrete_pad", (0, 0, 0.09), (4.4, 4.8, 0.18), CONCRETE)
    solid(dock, "back_panel", (0, -2.02, 1.24), (3.8, 0.16, 2.13), TEAL)
    solid(dock, "weather_canopy", (0, -0.6, 2.43), (4, 3.1, 0.20), ASPHALT)
    solid(dock, "charging_cabinet", (0.95, -1.3, 0.76), (0.85, 0.58, 1.16), STEEL)
    solid(dock, "dock_marking", (-0.7, -0.25, 0.185), (1.45, 2.4, 0.01), YELLOW, collide=False)


def transformer_civil(world, item):
    x, y, z = item["xyz_m"]
    link = static_model(world, f"{item['id']}_containment", (x, y, 0, 0, 0, 0))
    solid(link, "pad", (0, 0, z/2), (8.4, 5.6, z), CONCRETE)
    solid(link, "bund_floor", (0, 0, 0.012), (11.5, 8.8, 0.024), "0.43 0.43 0.41 1", collide=False)
    surface_overlay(link, f"{item['id']}_concrete", [(-5.6, 5.6, -4.24, 4.24, 0.027),
                    (-4.2, 4.2, -2.8, 2.8, z+0.003)], "concrete", 1.15)
    for label, dy in (("north", 4.4), ("south", -4.4)):
        solid(link, label, (0, dy, 0.23), (11.8, 0.28, 0.46), CONCRETE)
    for label, dx in (("east", 5.75), ("west", -5.75)):
        solid(link, label, (dx, 0, 0.23), (0.28, 8.52, 0.46), CONCRETE)
    # 지면의 덮개는 22.9 kV 건물로 들어가는 지하 경로를 나타낸다.
    trench = static_model(world, f"{item['id']}_lv_trench")
    for index in range(6):
        solid(trench, f"cover_{index}", (x, -17.75 - index*0.69, 0.023), (2.45, 0.66, 0.046),
              STEEL, collide=False)
    for phase, dx in zip("ABC", phase_offsets(0.48)):
        solid(trench, f"riser_{phase}", (x+dx, -16.15, 0.675), (0.20, 1.35), ASPHALT, shape="cylinder")
        top = (x+dx, -16.15, 1.35)
        pad_x = -1 + "ABC".index(phase)
        terminal = (x+pad_x, y-0.45, z+5.60)
        cable(trench, f"cable_{phase}", (terminal, (terminal[0], y-2.65, z+5.50), top), 0.065, ASPHALT)


def equipment_models(world, registry):
    for item in registry["equipment"]:
        name = item["id"]
        kind = item["type"]
        yaw = item.get("yaw_rad", 0)
        x, y, z = item["xyz_m"]
        if "phase_pitch_m" not in item:
            include(world, model_name(kind), name, (x, y, z), yaw)
            if kind == "TR":
                transformer_civil(world, item)
            continue
        support = static_model(world, f"{name}_supports")
        for phase, dx in zip(registry["phases"], phase_offsets(item["phase_pitch_m"])):
            include(world, model_name(kind), f"{name}_{phase}", (x+dx, y, z), yaw)
            if z:
                solid(support, f"footing_{phase}", (x+dx, y, 0.13), (1.35, 1.18, 0.26), CONCRETE)
                solid(support, f"stand_{phase}", (x+dx, y, (z+0.26)/2), (0.45, 0.45, z-0.26), STEEL)
                solid(support, f"mount_{phase}", (x+dx, y, z-0.035), (0.87, 0.81, 0.07), STEEL)
            if kind == "CVT":
                solid(support, f"divider_core_{phase}", (x+dx, y, z+2.01), (0.16, 1.46),
                      "0.34 0.21 0.17 1", collide=False, shape="cylinder")
            if kind == "CT":
                solid(support, f"neck_{phase}", (x+dx, y, z+1.59), (0.13, 0.23),
                      STEEL, collide=False, shape="cylinder")
                solid(support, f"primary_{phase}", (x+dx, y, z+1.79), (0.14, 0.80, 0.10),
                      COPPER, collide=False)
            if kind == "ES":
                cable(support, f"earth_strap_{phase}",
                      ((x+dx, y-0.19, 1.395), (x+dx, y-0.51, 1.19), (x+dx, y-0.51, 0.02)),
                      0.028, COPPER)


def ais_bus(world, config, phases):
    link = static_model(world, config["id"])
    xmin, xmax = config["x_limits_m"]
    height = config["z_m"]
    for phase, y in zip(phases, config["phase_y_m"]):
        cable(link, phase, ((xmin, y, height), (xmax, y, height)), 0.10)
        for index, x in enumerate((xmin, -24, 0, 24, xmax)):
            name = f"bus_support_{phase}_{index}"
            base = static_model(world, name)
            solid(base, "foot", (x, y, 0.14), (1.10, 1.10, 0.28), CONCRETE)
            post_height = height - 1.55
            solid(base, "column", (x, y, (post_height+0.28)/2),
                  (0.38, 0.38, post_height-0.28), STEEL)
            include(world, model_name("BUS_POST"), f"{name}_insulator", (x, y, post_height))


def terminals(item, phase_index):
    kind = item["type"]
    if kind == "DS":
        x = phase_offsets(2)[phase_index]
        return world_point(item, (x, 1.80, 4.215)), world_point(item, (x, -1.80, 4.215))
    if kind == "CB":
        x = phase_offsets(2.2)[phase_index]
        return world_point(item, (x, 0.66, 6.575)), world_point(item, (x, -0.66, 4.705))
    if kind == "CT":
        x = phase_offsets(item["phase_pitch_m"])[phase_index]
        return world_point(item, (x, 0.39, 1.79)), world_point(item, (x, -0.39, 1.79))
    if kind == "TR":
        # 카탈로그 변압기를 180도 돌렸으므로 HV 쪽 부싱 열은 북쪽을 향한다.
        return (world_point(item, (0.5-phase_index, -0.6, 7.27)),)
    x = phase_offsets(item["phase_pitch_m"])[phase_index]
    return (world_point(item, (x, 0.198 if kind == "ES" else 0,
                               {"ES": 1.32, "CVT": 2.753, "LA": 2.39}[kind])),)


def bus_tap(link, name, origin, bus_y, height):
    x, _, z = origin
    cable(link, name, (origin, (x, bus_y, z), (x, bus_y, height)))


def branch(link, name, origin, destinations, offset):
    # 상마다 공통 도체를 한 번 올린 뒤, 각 분기 단자로 jumper를 잇는다.
    x, y, z = origin
    level = max(z, *(point[2] for _, point in destinations)) + 1.95 + offset
    top = (x, y, level)
    cable(link, f"{name}_lead", (origin, top))
    for target, point in destinations:
        cable(link, f"{name}_to_{target}", (top, (point[0], point[1], level), point))


def road_crossing_support(world, bay, y, north=False):
    x = bay["center_x_m"]
    suffix = "_north" if north else ""
    link = static_model(world, f"{bay['id']}_crossing_support{suffix}")
    for side, dx in (("west", -4.2), ("east", 4.2)):
        solid(link, f"{side}_footing", (x+dx, y, 0.15), (1.0, 0.95, 0.3), CONCRETE)
        solid(link, f"{side}_column", (x+dx, y, 3.67), (0.32, 0.32, 6.76), STEEL)
    solid(link, "beam", (x, y, 7.07), (8.72, 0.32, 0.24), STEEL)
    for phase, dx in zip("ABC", phase_offsets(2.2)):
        include(world, model_name("BUS_POST"), f"{bay['id']}_crossing_insulator_{phase}{suffix}", (x+dx, y, 7.19))


def bay_conductors(world, registry, bay, equipment):
    name = bay["id"]
    link = static_model(world, f"{name}_conductors")
    series = [equipment[item] for item in bay["series_north_to_south"]]
    if "incoming" in bay:
        include(world, model_name("GANTRY"), f"{bay['incoming']}_gantry",
                (bay["center_x_m"], 36.75, 0), pi)
    else:
        road_crossing_support(world, bay, -6.4)
        road_crossing_support(world, bay, 4.55, north=True)

    for i, (phase, bus_y) in enumerate(zip(registry["phases"], registry["ais_bus"]["phase_y_m"])):
        pins = [terminals(item, i) for item in series]
        bus_z = registry["ais_bus"]["z_m"]
        if "incoming" in bay:
            ds_in, ct, cb, ds_bus = pins
            gantry = (bay["center_x_m"] + phase_offsets(3.6)[i], 36.75 + 0.33*0.32, 6.2)
            dx, _, _ = ds_in[0]
            line_branch = (dx, 35.6, 5.0)
            cable(link, f"{phase}_incoming", (gantry, line_branch, ds_in[0]))
            cable(link, f"{phase}_line_DS_to_CT", (ds_in[1], ct[0]))
            ct_branch = (ct[1][0], 27.75, 5.05)
            cable(link, f"{phase}_CT_to_CB", (ct[1], ct_branch, cb[0]))
            cable(link, f"{phase}_CB_to_bus_DS", (cb[1], ds_bus[0]))
            bus_tap(link, f"{phase}_bus_tap", ds_bus[1], bus_y, bus_z)
            branch_origins = {bay["incoming"]: line_branch, f"{series[1]['id']}_south": ct_branch}
        else:
            ds, cb, ct, tr = pins
            bus_tap(link, f"{phase}_bus_tap", ds[0], bus_y, bus_z)
            cable(link, f"{phase}_bus_DS_to_CB", (ds[1], cb[0]))
            cable(link, f"{phase}_CB_to_CT", (cb[1], ct[0]))
            x, y, z = ct[1]
            riser = (x, 4.93, 8.74)
            north_support = (x, 4.55, 8.74)
            crossing = (x, -6.4, 8.74)
            tx, ty, tz = tr[0]
            span = [north_support, *(
                (x, 4.55 - 10.95*t, 8.74 - 4*0.32*t*(1-t)) for t in (1/6, 2/6, 3/6, 4/6, 5/6)
            ), crossing]
            cable(link, f"{phase}_CT_to_TR", ((x, y, z), riser, *span, (tx, ty+1.35, tz+0.62), tr[0]))
            branch_origins = {f"{series[2]['id']}_south": crossing}
        for source, targets in bay["branches"].items():
            main = []
            for target in targets:
                item = equipment[target]
                destination = (target, terminals(item, i)[0])
                if item["type"] == "ES" and "transformer" in bay:
                    branch(link, f"{phase}_tap_{target}", ct[1], [destination], i*0.42)
                else:
                    main.append(destination)
            if main:
                branch(link, f"{phase}_{source}_branch", branch_origins[source], main, i*0.42)


def patrol_robot(world, robot):
    include(world, robot["model"], robot["id"], robot["xyz_m"], robot["yaw_rad"])
    # 모델 파일은 조인트를 가진 채로 두고, 월드에 놓을 때만 고정한다.
    element(world.findall("include")[-1], "static", str(robot["static"]).lower())


def normalize_baseline_collision_names(path):
    """복구용 snapshot은 그대로 두고, 겹치는 collision 이름만 고친다."""
    if not path.is_file():
        return

    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(path, parser).getroot()
    changed = False
    for link in root.iter("link"):
        visuals = {node.get("name") for node in link.findall("visual")}
        collisions = link.findall("collision")
        used_names = {node.get("name") for node in collisions} | visuals
        for collision in collisions:
            name = collision.get("name")
            if name in visuals:
                replacement = f"{name}_collision"
                if replacement in used_names:
                    raise ValueError(f"{path}: collision name {replacement} already exists")
                collision.set("name", replacement)
                used_names.add(replacement)
                changed = True
    if changed:
        write_xml(root, path)


def main():
    registry = json.loads(REGISTRY.read_text())
    view = json.loads(VIEWS.read_text())["overview"]
    root, world = world_sdf("substation", view["eye_xyz_m"], view["look_at_xyz_m"])
    ground_and_perimeter(world, registry["patrol_road"], json.loads(ROUTES.read_text())["routes"])
    buildings(world)
    equipment_models(world, registry)
    firewall = static_model(world, "transformer_firewall")
    solid(firewall, "footing", (0, -13, 0.16), (1.5, 8.7, 0.32), CONCRETE)
    solid(firewall, "wall", (0, -13, 2.98), (0.35, 8.2, 5.32), CONCRETE)
    outbound = static_model(world, "feeder_trench_covers")
    for index, x in enumerate((-12, -7, 7, 12), start=1):
        solid(outbound, f"F{index:02d}", (x, -36.8, 0.018), (0.92, 4.5, 0.036), STEEL, collide=False)
    ais_bus(world, registry["ais_bus"], registry["phases"])
    equipment = {item["id"]: item for item in registry["equipment"]}
    for bay in registry["bays"]:
        bay_conductors(world, registry, bay, equipment)
    patrol_robot(world, json.loads(ROBOT.read_text()))
    write_xml(root, SIM / "worlds" / "substation.sdf")
    normalize_baseline_collision_names(SIM / "worlds" / "substation_baseline.sdf")


if __name__ == "__main__":
    main()
