"""Verify robot materials and ball registration in a native MuJoCo MP4.

No frames are rendered here. MuJoCo supplies camera poses and ball centers, and
FFmpeg decodes the existing video for an independent pixel check at each tick.
"""

import hashlib
import json
import subprocess

import mujoco as mj
import numpy as np

from cascade.scene import DT, ROOT, build

OUT = ROOT / "outputs"
SOURCE = ROOT / "assets/r1_dex.xml"


def robot_colors(model):
    """Read resolved RGBA, including materials overriding default geom colors."""
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    options = mj.MjvOption()
    groups = options.geomgroup.copy()
    # Include the two normally hidden group-3 wrist adapters in the audit.
    options.geomgroup[:] = 1
    scene = mj.MjvScene(model, maxgeom=2048)
    mj.mjv_updateScene(
        model, data, options, None, mj.MjvCamera(), mj.mjtCatBit.mjCAT_ALL, scene
    )
    colors, hidden = {}, []
    for obj in scene.geoms[: scene.ngeom]:
        if obj.objtype != mj.mjtObj.mjOBJ_GEOM:
            continue
        i = obj.objid
        name = model.geom(i).name
        if model.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
            name = model.mesh(model.geom_dataid[i]).name
        elif not (name.endswith("_adapter_geom") or name == "backpack_visual"):
            continue
        assert name not in colors
        colors[name] = obj.rgba.copy()
        if not groups[model.geom_group[i]]:
            hidden.append(name)
    return colors, hidden


def check_materials(model):
    original, _ = robot_colors(mj.MjModel.from_xml_path(str(SOURCE)))
    effective, hidden = robot_colors(model)
    assert original.keys() == effective.keys() and len(effective) == 51
    error = max(float(np.max(np.abs(effective[k] - v))) for k, v in original.items())
    by_color = {}
    for name, rgba in effective.items():
        key = " ".join(f"{c:.5f}" for c in rgba)
        by_color.setdefault(key, []).append(name)
    assert error == 0.0, "Robot colors differ from the unmodified source model"
    return {
        "source": str(SOURCE.relative_to(ROOT)),
        "source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        "comparison": "MuJoCo mjv_updateScene effective RGBA before lighting",
        "robot_geoms_checked": len(effective),
        "visible_in_default_geom_groups": len(effective) - len(hidden),
        "additional_geoms_in_hidden_groups": hidden,
        "max_absolute_rgba_error": error,
        "rgba_to_original_geometry": by_color,
    }


def project(model, q, camera, fps, height, width):
    """Sample the same 1 ms timestamps as cascade.video; +Y up and -Z forward."""
    ticks = np.rint(np.arange(round(len(q) * DT * fps)) / (DT * fps)).astype(int)
    cid = model.cam(camera).id
    gids = [model.geom(f"ball{i}").id for i in range(3)]
    assert model.cam_bodyid[cid] == 0
    data = mj.MjData(model)
    xyz = np.empty((len(ticks), 3, 3))
    for frame, tick in enumerate(ticks):
        data.qpos[:] = q[tick]
        mj.mj_forward(model, data)
        xyz[frame] = data.geom_xpos[gids]
    origin = data.cam_xpos[cid]
    rotation = data.cam_xmat[cid].reshape(3, 3)
    fovy = float(model.cam_fovy[cid])
    focal = height / (2.0 * np.tan(np.deg2rad(fovy) / 2.0))
    local = (xyz - origin) @ rotation
    depth = -local[..., 2]
    assert np.all(depth > 0)
    centers = local[..., :2] * [focal, -focal] / depth[..., None] + [
        width / 2,
        height / 2,
    ]
    radii = model.geom_size[gids, 0] * focal / depth
    margins = np.minimum(centers, [width, height] - centers) - radii[..., None]
    assert margins.min() > 0
    separation = np.linalg.norm(centers - np.roll(centers, 1, axis=1), axis=2)
    info = {
        "camera": camera,
        "camera_xyz_m": origin.tolist(),
        "camera_to_world_rotation": rotation.tolist(),
        "vertical_fov_deg": fovy,
        "first_last_sim_tick": [int(ticks[0]), int(ticks[-1])],
        "minimum_projected_center_distance_px": float(separation.min()),
        "projected_radius_range_px": [float(radii.min()), float(radii.max())],
        "minimum_frame_margin_px": float(margins.min()),
    }
    return centers, radii, info


def pixels(movie, centers, radii, height, width):
    """Count distinctly colored pixels inside each projected sphere's central disk."""
    pad = int(np.ceil(radii.max())) + 2
    x, y = np.maximum(0, np.floor((centers.min(axis=(0, 1)) - pad) / 2).astype(int) * 2)
    x1, y1 = np.minimum(
        [width, height], np.ceil((centers.max(axis=(0, 1)) + pad) / 2).astype(int) * 2
    )
    w, h = x1 - x, y1 - y
    cmd = [
        "ffmpeg",
        "-nostdin",
        "-v",
        "error",
        "-i",
        str(movie),
        "-map",
        "0:v:0",
        "-vf",
        f"crop={w}:{h}:{x}:{y}",
        "-vsync",
        "0",
        "-pix_fmt",
        "rgb24",
        "-f",
        "rawvideo",
        "pipe:1",
    ]
    counts = np.zeros(radii.shape, dtype=int)
    fractions = np.zeros_like(radii)
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as p:
        for j, points in enumerate(centers - [x, y]):
            raw = p.stdout.read(w * h * 3)
            assert len(raw) == w * h * 3, f"Unexpected end of video at frame {j}"
            image = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 3)
            for i, (cx, cy) in enumerate(points):
                r = 0.75 * radii[j, i]
                top, left = int(cy - r), int(cx - r)
                bottom, right = int(cy + r) + 1, int(cx + r) + 1
                yy, xx = np.ogrid[top:bottom, left:right]
                disk = (xx + 0.5 - cx) ** 2 + (yy + 0.5 - cy) ** 2 <= r**2
                red, green, blue = (
                    image[top:bottom, left:right][disk].astype(np.int16).T
                )
                hit = (
                    (red > 100) & (red - green > 45) & (red - blue > 45),
                    (red > 120)
                    & (green > 68)
                    & (green - blue > 40)
                    & (red - blue > 55),
                    (blue > 100) & (blue - red > 45) & (blue - green > 30),
                )[i]
                counts[j, i] = hit.sum()
                fractions[j, i] = hit.mean()
        assert not p.stdout.read(1), "Unexpected extra video frames"
        assert p.wait() == 0
    return counts, fractions


if __name__ == "__main__":
    colors = check_materials(build(3, True))
    (OUT / "model_colors.json").write_text(json.dumps(colors, indent=2) + "\n")
    print(f"{colors['robot_geoms_checked']} robot geoms match the source model.")
