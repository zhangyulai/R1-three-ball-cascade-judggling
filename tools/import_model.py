"""Rebuild a portable copy of Spur's unmodified, articulated 'real' profile."""

import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spur = ROOT / "refs/spur"
sys.path[:0] = [str(spur / "sim"), str(spur / "python")]
from r1sim import model  # noqa: E402

assets = ROOT / "assets"
(assets / "meshes").mkdir(parents=True, exist_ok=True)
root = ET.fromstring(model.robot_xml("real"))
compiler = root.find("compiler")
src = Path(compiler.get("meshdir"))
compiler.set("meshdir", "meshes")
for mesh in root.findall("asset/mesh[@file]"):
    old = src / mesh.get("file")
    dest = mesh.get("name") + ".stl"
    shutil.copyfile(old, assets / "meshes" / dest)
    mesh.set("file", dest)
ET.indent(root)
ET.ElementTree(root).write(assets / "r1_dex.xml", encoding="unicode")
for f, name in [
    ("LICENSE", "Spur.LICENSE"),
    ("NOTICE", "Spur.NOTICE"),
    ("models/r1/LICENCE", "R1.LICENSE"),
    ("models/dex3_1/LICENSE", "Dex3.LICENSE"),
]:
    shutil.copyfile(spur / f, assets / name)
