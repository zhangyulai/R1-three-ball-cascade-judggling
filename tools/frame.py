"""Render actual trace samples at selected timesteps for checking framing."""

import sys

import mujoco as mj
import numpy as np
from PIL import Image

from cascade.scene import build


def frames(archive, ticks, name, width):
    q = np.load(archive)["q"]
    m = build((q.shape[1] - 26) // 7, True)
    d = mj.MjData(m)
    with mj.Renderer(m, width * 9 // 16, width) as r:
        for i in ticks:
            d.qpos[:] = q[i]
            mj.mj_forward(m, d)
            r.update_scene(d, name)
            r.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 1
            Image.fromarray(r.render()).save(f"logs/{name}_{i}.png")


if __name__ == "__main__":
    frames(sys.argv[1], list(map(int, sys.argv[4:])), sys.argv[2], int(sys.argv[3]))
