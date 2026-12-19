"""Check both panels of the two complete, synchronized MuJoCo recordings.

The left view must register every ball. A head-camera sightline may be blocked,
so report the right view's color counts separately, including its misses.
"""

import hashlib
import json
import subprocess

import mujoco as mj
import numpy as np

from cascade.scene import DT, build
from tools.verify_media import inspect
from tools.verify_native import OUT, pixels, project

FPS, SECONDS = 30, 34
PANEL_W, H = 960, 1080
COLORS = ("red", "yellow", "blue")
TRACES = {"mild": "phase5.npz", "moderate": "vision_moderate.npz"}


def external_view(model, q, movie):
    """The center 960 columns of the 1920 px external frame are at x=0..959."""
    centers, radii, info = project(model, q, "main", FPS, H, PANEL_W * 2)
    centers[:, :, 0] -= PANEL_W / 2
    margin = np.minimum(centers, [PANEL_W, H] - centers) - radii[:, :, None]
    assert margin.min() > 0, "External view clipped a ball"
    count, fraction = pixels(movie, centers, radii, H, PANEL_W)
    hit = (count >= 50) & (fraction >= 0.10)
    return {
        "camera": "main",
        "first_last_sim_tick": info["first_last_sim_tick"],
        "source_crop_xywh": [480, 0, PANEL_W, H],
        "minimum_margin_after_crop_px": float(margin.min()),
        "criterion": "At least 50 matching pixels and 10% of each central disk (0.75 projected radius)",
        "minimum_matching_pixels": count.min(axis=0).tolist(),
        "minimum_matching_fraction": fraction.min(axis=0).tolist(),
        "matched_frames_per_ball": hit.sum(axis=0).tolist(),
        "matched_ball_positions": int(hit.sum()),
        "expected_ball_positions": int(hit.size),
        "missed_frame_ball_pairs": np.argwhere(~hit).tolist(),
        "passed": bool(hit.all()),
    }


def sphere_pixels(image, center, radius, focal, principal, ball):
    """Measure pixels inside a sphere's exact projected silhouette.

    A close, off-axis sphere need not project to a circle. Compute its tangent
    rectangle, clip to the actual panel and test the camera ray of each pixel.
    All coordinates in 'center' use camera right, down, forward axes.
    """
    x, y, depth = center
    if depth <= -radius:
        return 0, 0
    if depth > radius:
        xy = center[:2]
        d = depth**2 - radius**2
        offset = depth * xy * focal / d + principal
        half = radius * np.sqrt(d + xy**2) * focal / d
        left, top = np.maximum(np.floor(offset - half).astype(int), 0)
        right, bottom = np.minimum(np.ceil(offset + half).astype(int), [PANEL_W, H])
        if left >= right or top >= bottom:
            return 0, 0
    else:
        left, top, right, bottom = 0, 0, PANEL_W, H
    dy, dx = np.ogrid[top:bottom, left:right]
    dx = dx + 0.5 - principal[0]
    dy = dy + 0.5 - principal[1]
    dot = dx * x + dy * y + focal * depth
    norm2 = dx**2 + dy**2 + focal**2
    inside = (dot > 0) & (dot**2 >= norm2 * (center @ center - radius**2))
    red, green, blue = image[top:bottom, left:right][inside].astype(np.int16).T
    if ball == 0:
        matched = (red > 100) & (red - green > 45) & (red - blue > 45)
    elif ball == 1:
        matched = (red > 120) & (green > 68) & (green - blue > 40) & (red - blue > 55)
    else:
        matched = (blue > 100) & (blue - red > 45) & (blue - green > 30)
    return int(matched.sum()), int(inside.sum())


def head_view(model, q, movie):
    """Recompute the moving camera extrinsics for each recorded physics step."""
    cid = model.cam("head").id
    assert model.cam_bodyid[cid] != 0, "Head camera must move with the robot"
    gids = [model.geom(f"ball{i}").id for i in range(3)]
    fovy = float(model.cam_fovy[cid])
    focal = H / (2 * np.tan(np.deg2rad(fovy) / 2))
    principal = np.array([PANEL_W / 2, H / 2])
    ticks = np.rint(np.arange(FPS * SECONDS) / (DT * FPS)).astype(int)
    d = mj.MjData(model)
    count = np.zeros((len(ticks), 3), dtype=int)
    area = np.zeros_like(count)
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
        f"crop={PANEL_W}:{H}:{PANEL_W}:0",
        "-vsync",
        "0",
        "-pix_fmt",
        "rgb24",
        "-f",
        "rawvideo",
        "pipe:1",
    ]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as proc:
        for j, tick in enumerate(ticks):
            raw = proc.stdout.read(H * PANEL_W * 3)
            assert len(raw) == H * PANEL_W * 3, f"Missing right panel at frame {j}"
            rgb = np.frombuffer(raw, np.uint8).reshape(H, PANEL_W, 3)
            d.qpos[:] = q[tick]
            mj.mj_forward(model, d)
            camera = d.cam_xmat[cid].reshape(3, 3)
            local = (d.geom_xpos[gids] - d.cam_xpos[cid]) @ camera
            local[:, 1:] *= -1
            for i, gid in enumerate(gids):
                count[j, i], area[j, i] = sphere_pixels(
                    rgb, local[i], model.geom_size[gid, 0], focal, principal, i
                )
        assert not proc.stdout.read(1), "Additional right-panel frames"
        assert proc.wait() == 0
    fraction = count / np.maximum(area, 1)
    visible = (count >= 50) & (fraction >= 0.01)
    all_seen = visible.all(axis=1)
    return {
        "camera": "head",
        "attached_to": model.body(model.cam_bodyid[cid]).name,
        "vertical_fov_deg": fovy,
        "principal_point_in_panel_px": principal.tolist(),
        "first_last_sim_tick": [int(ticks[0]), int(ticks[-1])],
        "criterion": "At least 50 matching pixels and 1% of the in-panel sphere silhouette. Partial occlusions can still be visible.",
        "visible_frames_per_ball": visible.sum(axis=0).tolist(),
        "visible_fraction_per_ball": visible.mean(axis=0).tolist(),
        "minimum_matching_pixels": count.min(axis=0).tolist(),
        "minimum_matching_fraction": fraction.min(axis=0).tolist(),
        "all_three_visible_frames": int(all_seen.sum()),
        "all_three_visible_fraction": float(all_seen.mean()),
        "outside_panel_frames_per_ball": (area == 0).sum(axis=0).tolist(),
        "in_panel_below_threshold_frames_per_ball": ((area > 0) & ~visible)
        .sum(axis=0)
        .tolist(),
        "missed_frame_indices": {
            color: np.flatnonzero(~visible[:, i]).tolist()
            for i, color in enumerate(COLORS)
        },
    }


def check(model, mode):
    movie = OUT / f"R1_dual_{mode}_1080p.mp4"
    trace = OUT / TRACES[mode]
    stream = inspect(movie.name, SECONDS, FPS)
    with np.load(trace, allow_pickle=False) as z:
        assert z["vision_mode"].item() == mode
        q = z["q"]
    assert q.shape == (round(SECONDS / DT), model.nq)
    left = external_view(model, q, movie)
    right = head_view(model, q, movie)
    return {
        "movie": movie.name,
        "trace": trace.name,
        "trace_sha256": hashlib.sha256(trace.read_bytes()).hexdigest(),
        "stream": stream,
        "colors": list(COLORS),
        "frames": FPS * SECONDS,
        "frame_numbering": "zero-based",
        "left": left,
        "right": right,
        "external_registration_passed": left["passed"],
    }


if __name__ == "__main__":
    model = build(3, True)
    results = {mode: check(model, mode) for mode in TRACES}
    (OUT / "dual_audit.json").write_text(json.dumps(results, indent=2) + "\n")
    for mode, row in results.items():
        print(
            mode,
            row["left"]["matched_frames_per_ball"],
            row["right"]["visible_frames_per_ball"],
        )
    raise SystemExit(
        0 if all(r["external_registration_passed"] for r in results.values()) else 1
    )
