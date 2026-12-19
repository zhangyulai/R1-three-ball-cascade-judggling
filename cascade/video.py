"""Render a verified motor replay. The live physical state is never interpolated."""

import subprocess
import time
from pathlib import Path

import mujoco as mj
import numpy as np

from .scene import DT, VIEWS, build
from .dual import DualView


def render(trace, output, camera="front", height=1080, fps=50, dual_view=False):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    width = height * 16 // 9
    if dual_view and camera == "head":
        raise ValueError("Select an external camera for the left view.")
    with np.load(trace, allow_pickle=False) as data:
        q, v, torque = [data[k] for k in ("q", "v", "torque")]
        m = build((q.shape[1] - 26) // 7, True)
        panel = DualView(m, data, camera, height) if dual_view else None
    d = mj.MjData(m)
    d.qpos[:] = q[0]
    d.qvel[:] = v[0]
    mj.mj_forward(m, d)
    ticks = np.rint(np.arange(round(len(q) * DT * fps)) / (DT * fps)).astype(int)
    args = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s:v",
        f"{width}x{height}",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "5",
        "-preset",
        "fast",
        "-crf",
        "15",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
    ]
    i_frame = 0
    start = time.perf_counter()
    tmp = output.with_suffix(".partial.mp4")
    with mj.Renderer(m, height, width // 2 if panel else width) as r:
        with subprocess.Popen([*args, str(tmp)], stdin=subprocess.PIPE) as proc:
            try:
                for i, cmd in enumerate(torque):
                    mj.mj_step1(m, d)
                    if (
                        np.max(np.abs(d.qpos - q[i])) > 1.0e-7
                        or np.max(np.abs(d.qvel - v[i])) > 1.0e-7
                    ):
                        raise RuntimeError(f"Motor replay diverged at t={i} ms")
                    if i_frame < len(ticks) and i == ticks[i_frame]:
                        r.update_scene(d, camera)
                        r.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 1
                        frame = r.render()
                        if panel:
                            r.update_scene(d, "head")
                            frame = panel.compose(frame, r.render(), d, i)
                        proc.stdin.write(frame.tobytes())
                        i_frame += 1
                        if i_frame % 250 == 0:
                            print(
                                f"{output.name} {i_frame}/{len(ticks)}, {time.perf_counter() - start:.1f}s",
                                flush=True,
                            )
                    d.ctrl[:] = cmd
                    mj.mj_step2(m, d)
            finally:
                proc.stdin.close()
            if proc.wait() != 0 or i_frame != len(ticks):
                raise RuntimeError("Video encoding failed")
    tmp.replace(output)
    print(f"{output}  {i_frame} frames  {width}x{height} @ {fps}fps", flush=True)


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("trace", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--camera", choices=VIEWS, default="front")
    ap.add_argument("--height", type=int, choices=[540, 720, 1080], default=1080)
    ap.add_argument("--fps", type=int, choices=[24, 25, 30, 50, 60], default=50)
    ap.add_argument(
        "--dual-view",
        action="store_true",
        help="Show synchronized head view and sensor data on the right",
    )
    render(**vars(ap.parse_args()))
