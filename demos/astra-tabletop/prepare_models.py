"""Fetch the ROBOTIS simulation assets and the OpenCV Zoo palm detector."""
import hashlib
import os
from pathlib import Path
import tempfile
import urllib.request
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "models"
SCENE = ASSETS / "mujoco/omx/scene.xml"
REV = "1938884c7697fb3e9e5aefaea307f5b570dd6fa0"
ZOO_REV = "48b10fa505aeb51fbd127fc60a5c660040e823b7"
PALM_NAME = "palm_detection_mediapipe_2023feb.onnx"
PALM_SHA = "78ff51c38496b7fc8b8ebdb6cc8c1abb02fa6c38427c6848254cdaba57fcce7c"
REPO = f"https://raw.githubusercontent.com/ROBOTIS-GIT/open_manipulator/{REV}/"


def fetch(url, dest, sha=None):
    if dest.is_file() and (sha is None or hashlib.sha256(dest.read_bytes()).hexdigest() == sha):
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=60) as response:
        content = response.read()
    if not content or (sha and hashlib.sha256(content).hexdigest() != sha):
        raise ValueError(f"Incomplete or unexpected file: {url}")
    with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as out:
        out.write(content)
        temp_path = Path(out.name)
    try:
        os.replace(temp_path, dest)
    finally:
        temp_path.unlink(missing_ok=True)
    print(dest.relative_to(ROOT))


def prepare():
    base = REPO + "open_manipulator_description/"
    for name in ("scene.xml", "omx.xml"):
        fetch(base + "mujoco/omx/" + name, SCENE.with_name(name))
    for mesh in ET.parse(SCENE.with_name("omx.xml")).findall("./asset/mesh"):
        path = mesh.attrib["file"]
        fetch(base + path, ASSETS / path)
    fetch(REPO + "LICENSE", ASSETS / "LICENSE-ROBOTIS")
    zoo_path = f"opencv/opencv_zoo/{ZOO_REV}/models/palm_detection_mediapipe/"
    fetch("https://media.githubusercontent.com/media/" + zoo_path + PALM_NAME,
          ASSETS / PALM_NAME, PALM_SHA)
    fetch("https://raw.githubusercontent.com/" + zoo_path + "LICENSE",
          ASSETS / "LICENSE-OpenCV-Zoo-Palm")


if __name__ == "__main__":
    prepare()
