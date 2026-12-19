"""Exercise the same window and rendering path without taking desktop focus."""

import json

from cascade.live import Live
from cascade.metrics import evaluate
from cascade.run import simulate
from cascade.scene import ROOT, VIEWS

cfg = json.loads((ROOT / "configs/best.json").read_text())["5"]
viewer = Live(hidden=True)


def cb(i, m, d):
    viewer.view = (i // 500) % len(VIEWS)
    return viewer(i, m, d)


try:
    m, x = simulate(5, 2.2, cfg, visual=True, callback=cb, vision="mild")
    report = evaluate(m, x, 5)
    print(
        "GLFW frames",
        viewer.frames,
        "catches",
        report["consecutive_catches"],
        report["violations"],
    )
    assert (
        viewer.frames > 120
        and not report["violations"]
        and report["consecutive_catches"] >= 4
    )
finally:
    viewer.close()
