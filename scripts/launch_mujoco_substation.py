#!/usr/bin/env python3
"""Open the static scene, capture the saved views, or measure offscreen frame rate."""

import argparse
import json
import os
from pathlib import Path
from time import perf_counter, process_time, sleep

import mujoco
from PIL import Image

from convert_substation_to_mujoco import HEIGHT, OUTPUT, WIDTH, WORLDS, COLLISION_GROUP
from validate_mujoco_substation import peak_rss_mib


def open_viewer(model, data, camera, seconds):
    from mujoco import viewer

    with viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as window:
        with window.lock():
            window.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            window.cam.fixedcamid = model.camera(camera).id
            window.opt.geomgroup[COLLISION_GROUP] = 0
        deadline = perf_counter() + seconds if seconds else float("inf")
        frames = 0
        while window.is_running() and perf_counter() < deadline:
            window.sync()
            frames += 1
            sleep(0.02)
        if not frames:
            raise RuntimeError("Viewer closed before the first synchronization")
        print(f"GUI opened and synchronized {frames} times (camera {camera})")


def capture(model, data, cameras, directory, frames):
    if directory is not None:
        directory.mkdir(parents=True, exist_ok=True)
    options = mujoco.MjvOption()
    options.geomgroup[COLLISION_GROUP] = 0
    with mujoco.Renderer(model, height=HEIGHT, width=WIDTH) as renderer:
        for camera in cameras:
            renderer.update_scene(data, camera=camera, scene_option=options)
            image = renderer.render()
            if directory is not None:
                Image.fromarray(image).save(directory / f"{camera}.png")
        if frames:
            from OpenGL import GL

            renderer.update_scene(data, camera=cameras[0], scene_option=options)
            for _ in range(5):
                renderer.render()
            wall, cpu = perf_counter(), process_time()
            for _ in range(frames):
                renderer.update_scene(data, camera=cameras[0], scene_option=options)
                renderer.render()
            elapsed = perf_counter() - wall
            print(json.dumps({
                "camera": cameras[0], "resolution": [WIDTH, HEIGHT], "frames": frames,
                "backend": os.environ.get("MUJOCO_GL", "glfw"),
                "renderer": GL.glGetString(GL.GL_RENDERER).decode(),
                "fps": round(frames / elapsed, 2),
                "cpu_percent": round(100 * (process_time() - cpu) / elapsed, 1),
                "peak_rss_mib": peak_rss_mib(),
            }))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=WORLDS, default="substation")
    parser.add_argument("--bundle", type=Path, default=OUTPUT)
    parser.add_argument("--camera", help="Saved camera name; defaults to the first view")
    parser.add_argument("--capture", type=Path, metavar="DIRECTORY", help="Save PNGs, using all views by default")
    parser.add_argument("--frames", type=int, default=0, help="Benchmark this many offscreen frames")
    parser.add_argument("--seconds", type=float, default=0, help="Close the GUI after this many seconds")
    args = parser.parse_args()
    if min(args.frames, args.seconds) < 0:
        parser.error("frame count and duration must be non-negative")
    path = args.bundle / "worlds" / f"{args.scene}.xml"
    if not path.is_file():
        parser.error(f"{path} is missing; run convert_substation_to_mujoco.py first")
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cameras = [model.camera(index).name for index in range(model.ncam)]
    if args.camera is not None:
        if args.camera not in cameras:
            parser.error(f"available cameras: {', '.join(cameras)}")
        cameras = [args.camera]
    if args.capture is not None or args.frames:
        capture(model, data, cameras, args.capture, args.frames)
    else:
        open_viewer(model, data, cameras[0], args.seconds)


if __name__ == "__main__":
    main()
