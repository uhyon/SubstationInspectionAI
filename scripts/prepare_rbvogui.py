#!/usr/bin/env python3
"""Robotnik 공식 xacro를 Gazebo용 SDF로 바꿔 simulation/models/robotnik_rbvogui에 저장한다.

변전소를 실행할 때는 필요 없다. 공식 모델을 다시 받아 갱신할 때만 쓴다.
xacro와 gz가 PATH에 있어야 한다(ROS 2 Jazzy의 setup.bash를 먼저 읽는다).
"""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from simplify_mesh import simplify_file
from substation_sdf import SIM, element, write_xml

MODEL = "robotnik_rbvogui"
FOLDER = SIM / "models" / MODEL
MANIFEST = SIM / "assets" / "rbvogui_manifest.yaml"
XACRO = "robots/rbvogui/rbvogui.urdf.xacro"
# 패키지 이름: (공식 저장소 주소, 저장소 안의 패키지 위치)
PACKAGES = {
    "robotnik_description": ("https://github.com/RobotnikAutomation/robotnik_description", "."),
    "robotnik_sensors": ("https://github.com/RobotnikAutomation/robotnik_sensors", "robotnik_sensors"),
}
# 겉모습 메시 가운데 이것만 면을 줄인다. 공식 파일은 37.5 MB, 삼각형 231,186개다. 고른 근거는 PLANS.md에 있다.
SIMPLIFIED = "robotnik_sensors/meshes/depth/intel_realsense_d435/intel_d435_color.dae"
SIMPLIFIED_TEXTURE = "intel_d435.png"
TOLERANCE_MM = 0.1
COLLADA = "{http://www.collada.org/2005/11/COLLADASchema}"


def run(*command, **options):
    return subprocess.run([str(part) for part in command], check=True, capture_output=True, text=True, **options).stdout


def convert(checkouts):
    """xacro를 공식 기본 인자로 펼친 뒤 gz sdf로 변환한다. 구동 정의를 더한 URDF도 돌려준다."""
    with TemporaryDirectory() as temporary:
        # $(find 패키지)가 받은 폴더를 찾도록 임시 ament 색인을 만든다.
        share = Path(temporary) / "share"
        index = share / "ament_index/resource_index/packages"
        index.mkdir(parents=True)
        for package, folder in checkouts.items():
            (index / package).touch()
            (share / package).symlink_to(folder, target_is_directory=True)
        env = os.environ.copy()
        env["AMENT_PREFIX_PATH"] = os.pathsep.join(filter(None, (temporary, env.get("AMENT_PREFIX_PATH"))))
        source = checkouts["robotnik_description"] / XACRO
        urdf = Path(temporary) / "rbvogui.urdf"
        run("xacro", source, "-o", urdf, env=env)
        # 구동 정의는 공식 인자 gazebo_ignition을 켰을 때만 나온다. 센서와 플러그인은 가져오지 않는다.
        control = ET.fromstring(run("xacro", source, "gazebo_ignition:=true", env=env)).find("ros2_control")
        description = ET.parse(urdf).getroot()
        description.append(control)
        return ET.fromstring(run("gz", "sdf", "-p", urdf)), description


def referenced_files(package, folder, relative):
    """메시와, 메시가 상대 경로로 부르는 텍스처를 돌려준다."""
    yield relative
    if relative.suffix == ".dae":
        images = ET.parse(folder / relative).getroot().findall(f"{COLLADA}library_images/{COLLADA}image")
        for image in images:
            yield relative.parent / image.findtext(f"{COLLADA}init_from")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--description", type=Path, required=True, help="robotnik_description을 받은 폴더")
    parser.add_argument("--sensors", type=Path, required=True, help="robotnik_sensors를 받은 폴더")
    args = parser.parse_args()
    repositories = {"robotnik_description": args.description.resolve(), "robotnik_sensors": args.sensors.resolve()}
    checkouts = {name: repositories[name] / PACKAGES[name][1] for name in PACKAGES}
    root, description = convert(checkouts)

    # 공식 파일이 slip1, slip2를 link 바로 아래에 두어 SDF 규격에 없고 Gazebo도 읽지 않는다.
    removed = []
    for link in root.iter("link"):
        for tag in ("slip1", "slip2"):
            for node in link.findall(tag):
                removed.append(f"{link.get('name')}/{tag}={node.text}")
                link.remove(node)

    files = {}
    for uri in root.iter("uri"):
        if not uri.text.startswith("model://"):
            continue
        package, _, relative = uri.text.removeprefix("model://").partition("/")
        uri.text = f"model://{MODEL}/{package}/{relative}"
        for path in referenced_files(package, checkouts[package], Path(relative)):
            files[f"{package}/{path.as_posix()}"] = checkouts[package] / path
    for package, repository in repositories.items():
        files[f"{package}/LICENSE"] = repository / "LICENSE"

    if FOLDER.exists():
        shutil.rmtree(FOLDER)
    for name, source in files.items():
        target = FOLDER / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
    commit = run("git", "-C", repositories["robotnik_sensors"], "rev-parse", "HEAD").strip()
    original = files[SIMPLIFIED]
    note = (f"MODIFIED from the original Robotnik file (robotnik_sensors commit {commit}): triangle count reduced by "
            f"scripts/simplify_mesh.py, tolerance {TOLERANCE_MM} mm. BSD-3-Clause; see robotnik_sensors/LICENSE.")
    result = simplify_file(original, original.with_name(SIMPLIFIED_TEXTURE), FOLDER / SIMPLIFIED, TOLERANCE_MM, note)
    modified = {SIMPLIFIED: {
        "original_url": f"{PACKAGES['robotnik_sensors'][0]}/blob/{commit}/{SIMPLIFIED}",
        "original_sha256": sha256(original.read_bytes()).hexdigest(),
        "original_bytes": original.stat().st_size,
        "method": "scripts/simplify_mesh.py: quadric error edge collapse onto original vertices",
        "tolerance_mm": TOLERANCE_MM,
        **result,
    }}
    write_xml(root, FOLDER / "model.sdf")
    # 로봇 조종에만 쓴다. Gazebo 화면의 모양은 model.sdf에서 나오므로 메시 주소는 공식 표기를 그대로 둔다.
    write_xml(description, FOLDER / "rbvogui.urdf")
    config = ET.Element("model")
    element(config, "name", MODEL)
    element(config, "version", "1.0")
    element(config, "sdf", "model.sdf", version=root.get("version"))
    author = element(config, "author")
    element(author, "name", "Robotnik Automation S.L.")
    element(config, "description",
            "Robotnik RB-VOGUI base model converted from the official xacro. One camera mesh is simplified. "
            "BSD-3-Clause; see the LICENSE files.")
    write_xml(config, FOLDER / "model.config")

    model = root.find("model")
    manifest = {
        "model": MODEL,
        "sources": {name: {
            "url": PACKAGES[name][0],
            "branch": run("git", "-C", repository, "branch", "--show-current").strip(),
            "commit": run("git", "-C", repository, "rev-parse", "HEAD").strip(),
            "license": "BSD-3-Clause",
            "license_file": f"{name}/LICENSE",
        } for name, repository in repositories.items()},
        "entry_file": f"robotnik_description/{XACRO}",
        "xacro_arguments": "official defaults",
        "converter": "xacro, then gz sdf -p",
        "removed_after_conversion": removed,
        "modified_files": modified,
        "links": [link.get("name") for link in model.findall("link")],
        "joints": {joint.get("name"): joint.get("type") for joint in model.findall("joint")},
        "frames": len(model.findall("frame")),
        "mass_kg": round(sum(float(mass.text) for mass in model.findall("link/inertial/mass")), 6),
        "model_sdf_sha256": sha256((FOLDER / "model.sdf").read_bytes()).hexdigest(),
        "urdf_sha256": sha256((FOLDER / "rbvogui.urdf").read_bytes()).hexdigest(),
        "files": {name: {"sha256": sha256((FOLDER / name).read_bytes()).hexdigest(),
                         "bytes": (FOLDER / name).stat().st_size} for name in sorted(files)},
    }
    MANIFEST.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
    print(f"{len(manifest['links'])} links, {len(manifest['joints'])} joints, {manifest['mass_kg']} kg, "
          f"{sum(item['bytes'] for item in manifest['files'].values())} bytes")


if __name__ == "__main__":
    main()
