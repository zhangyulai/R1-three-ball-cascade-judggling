"""Assemble the fixed-base R1, independent ball free joints and MuJoCo cameras."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIDES = ("left", "right")
EXTERNAL_VIEWS = ("front", "side", "oblique", "main")
VIEWS = (*EXTERNAL_VIEWS, "head")
COLORS = ("0.94 0.022 0.034 1", "1 0.66 0.012 1", "0.025 0.19 0.98 1")
DT = 0.001
RADIUS = 0.035
MASS = 0.055
ROBOT = json.loads((ROOT / "configs/robot.json").read_text())
HAND = ROBOT["hand"]
CENTER, negative_offset, _ = HAND["left_center_m"]
OFFSET = -negative_offset
FINGERS = np.array(HAND["left_bowl_rad"])
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1, -1, -1, -1, -1, -1])


def fmt(a):
    return " ".join(f"{x:.12g}" for x in a)


def build(n=1, visual=False):
    root = ET.parse(ROOT / "assets/r1_dex.xml").getroot()
    root.find("compiler").set("meshdir", str(ROOT / "assets/meshes"))
    world = root.find("worldbody")
    pelvis = world.find("body")
    pelvis.set("pos", "0 0 .74256325")
    act = root.find("actuator")
    # Compile out only the six base coordinates, 12 leg joints and two waist joints.
    for b in world.iter("body"):
        j = b.find("joint")
        if j is not None and any(
            x in j.get("name")
            for x in ("floating_base", "hip_", "knee_", "ankle_", "waist_")
        ):
            motor = act.find(f"./motor[@joint='{j.get('name')}']")
            if motor is not None:
                act.remove(motor)
            b.remove(j)
    root.remove(root.find("sensor"))
    for site in list(world.iter("site")):
        site.set("rgba", "0 0 0 0")
    for side, sign in zip(SIDES, (1, -1)):
        palm = world.find(f".//body[@name='{side}_hand_palm_link']")
        ET.SubElement(
            palm,
            "site",
            name=side + "_center",
            pos=fmt([CENTER, -sign * OFFSET, 0]),
            size=".002",
            rgba="0 0 0 0",
        )
    for i in range(n):
        b = ET.SubElement(
            world, "body", name=f"ball{i}", pos=fmt([0.36, i * 0.25, 1.25])
        )
        ET.SubElement(b, "freejoint", name=f"free{i}")
        ET.SubElement(
            b,
            "geom",
            name=f"ball{i}",
            type="sphere",
            size=str(RADIUS),
            mass=str(MASS),
            rgba=COLORS[i],
            contype="4",
            conaffinity="7",
            condim="6",
            priority="5",
            friction=".12 .002 .001",
            solref=".004 1.5",
            solimp=".95 .99 .001",
        )
    if not visual:
        for parent in (root.find("asset"), *world.iter("body")):
            for x in list(parent):
                if x.tag == "mesh" or (x.tag == "geom" and "mesh" in x.attrib):
                    parent.remove(x)
    else:
        add_scene(root, world)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    assert m.nu == 26 and m.nv == 26 + 6 * n
    return m


def add_scene(root, world):
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1920", offheight="1080")
    ET.SubElement(
        vis,
        "quality",
        offsamples="4",
        shadowsize="4096",
        numslices="48",
        numstacks="32",
    )
    ET.SubElement(
        vis,
        "headlight",
        ambient=".42 .43 .44",
        diffuse=".19 .19 .19",
        specular=".08 .08 .08",
    )
    ET.SubElement(
        vis,
        "map",
        znear=".02",
        zfar="25",
        shadowscale="1.5",
        shadowclip="3.6",
        fogstart="4",
        fogend="11",
        haze="0.3",
    )
    ET.SubElement(vis, "rgba", haze=".15 .25 .35 1", fog=".15 .25 .35 1")
    # Same built-in checker and material as Unitree's MuJoCo R1 scene.
    asset = root.find("asset")
    ET.SubElement(
        asset,
        "texture",
        type="2d",
        name="groundplane",
        builtin="checker",
        mark="edge",
        rgb1=".2 .3 .4",
        rgb2=".1 .2 .3",
        markrgb=".8 .8 .8",
        width="300",
        height="300",
    )
    ET.SubElement(
        asset,
        "material",
        name="groundplane",
        texture="groundplane",
        texuniform="true",
        texrepeat="5 5",
        reflectance=".2",
    )
    floor = world.find('geom[@name="floor"]')
    floor.attrib.pop("rgba")
    floor.set("material", "groundplane")
    sun = world.find("light")
    sun.attrib.update(
        directional="false",
        pos="2 -2 5",
        dir="-.46 .48 -1",
        cutoff="61",
        exponent="3",
        attenuation="1 0 0",
        diffuse=".47 .45 .43",
        specular=".43 .43 .44",
    )
    ET.SubElement(
        world,
        "light",
        pos="-1 1 2.5",
        dir=".5 -.5 -1",
        diffuse=".26 .295 .32",
        castshadow="false",
    )
    ET.SubElement(
        root.find("asset"),
        "texture",
        type="skybox",
        builtin="flat",
        rgb1="0 0 0",
        rgb2="0 0 0",
        width="512",
        height="3072",
    )
    # The optical center is the original R1 head camera site, attached to yaw
    # downstream of the pitch joint. This additional view has no collision body.
    head = world.find('.//body[@name="head_yaw_link"]')
    optical_center = head.find('site[@name="head_camera"]').get("pos")
    pitch = np.deg2rad(10)
    ET.SubElement(
        head,
        "camera",
        name="head",
        pos=optical_center,
        xyaxes=fmt([0, -1, 0, np.sin(pitch), 0, np.cos(pitch)]),
        fovy="125",
    )
    for name, yaw in zip(EXTERNAL_VIEWS, (0, 90, 32, 19), strict=True):
        c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
        a = 0.18 if name == "main" else 0.25
        direction = np.array([c * np.cos(a), s * np.cos(a), np.sin(a)])
        right = np.array([-s, c, 0])
        up = np.cross(direction, right)
        ET.SubElement(
            world,
            "camera",
            name=name,
            pos=fmt(
                np.array([0.13, 0, 0.734 if name == "main" else 0.708])
                + direction * 3.7
            ),
            xyaxes=fmt(np.r_[right, up]),
            fovy="25.5",
        )
