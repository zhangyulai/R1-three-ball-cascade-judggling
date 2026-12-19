import json

import mujoco as mj
import numpy as np
from PIL import Image

from cascade.control import Servo
from cascade.scene import FINGERS, MIRROR, ROOT, SIDES, build


def main():
    m = build(0, True)
    d = mj.MjData(m)
    q = np.r_[[-0.11, 0.115, 0.11, 0.10, -1.67], FINGERS]
    q = np.r_[q, q * MIRROR, 0.0, 0.0]
    d.qpos[:] = q
    servo = Servo(m)
    zeros = np.zeros(m.nv)
    for i in range(1000):
        servo.step(d, q, zeros, zeros)
    result = {
        "phase": 1,
        "seconds": d.time,
        "motors": m.nu,
        "max_error_rad": float(np.max(abs(d.qpos - q))),
        "soles_m": [d.site(s + "_foot").xpos.tolist() for s in SIDES],
        "palms_m": [d.site(s + "_center").xpos.tolist() for s in SIDES],
        "contacts": d.ncon,
    }
    print(result)
    assert (
        result["max_error_rad"] < 0.002
        and max(abs(x[2]) for x in result["soles_m"]) < 1.0e-5
    )
    assert len(m.actuator_trnid) == 26 and d.ncon == 0
    with mj.Renderer(m, 540, 960) as r:
        for name in ("front", "side", "oblique"):
            r.update_scene(d, name)
            r.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 1
            Image.fromarray(r.render()).save(ROOT / f"outputs/stance_{name}.png")
    (ROOT / "outputs/phase1.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
