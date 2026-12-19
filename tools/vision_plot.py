"""Create a self-contained SVG from recorded telemetry and cross-check its statistics."""

import json
from html import escape
from pathlib import Path

import numpy as np

from cascade.ballistics import predict_landing

OUT = Path(__file__).resolve().parents[1] / "outputs"
INK, MUTED, GRID = "#142E46", "#466079", "#DCE5EC"
TEAL, AMBER, BLUE, PURPLE = "#008475", "#C35910", "#126CB3", "#784CA6"
svg = [
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1400 1160" width="1400" height="1160" role="img" aria-labelledby="title desc">',
    '<title id="title">R1 三球杂耍的视觉延迟与落点预测误差</title>',
    '<desc id="desc">上图比较红球的真实高度、送达观测和滤波估计。下图显示轻度和中度噪声下的水平落点预测误差，每档含首次蓝球进球。</desc>',
    '<rect width="1400" height="1160" fill="white"/>',
    '<g font-family="Noto Sans CJK SC, Microsoft YaHei, PingFang SC, sans-serif">',
]


def text(x, y, value, size=20, color=INK, weight=400, align="start"):
    svg.append(
        f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
        f'font-weight="{weight}" text-anchor="{align}">{escape(str(value))}</text>'
    )


def line(x, y, xx, yy, color=GRID, width=1.5, dash="none"):
    svg.append(
        f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{xx:.2f}" y2="{yy:.2f}" '
        f'stroke="{color}" stroke-width="{width}" stroke-dasharray="{dash}"/>'
    )


def dot(x, y, r, color, edge="white", width=1):
    svg.append(
        f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}" '
        f'stroke="{edge}" stroke-width="{width}"/>'
    )


def trace(x, y, color, width, dash="none"):
    points = " ".join(f"{a:.2f},{b:.2f}" for a, b in zip(x, y))
    svg.append(
        f'<polyline points="{points}" fill="none" stroke="{color}" '
        f'stroke-width="{width}" stroke-dasharray="{dash}" stroke-linejoin="round"/>'
    )


def load(name, report):
    with np.load(OUT / name) as a:
        q, v, estimates = a["q"], a["v"], a["estimates"]
        captures, observations, previews = (
            a["captures"],
            a["measurements"],
            a["preview"],
        )
        assert str(a["vision_mode"]) == report["vision_mode"] and report["pass"]
    period = report["estimate_interval_ms"]
    z = report["preview"]["plane_m"]
    errors = []
    for t, b, *_ in previews:
        t, b = int(t), int(b)
        u = estimates[t // period, b]
        p, s = 26 + b * 7, 26 + b * 6
        predicted = predict_landing(u[:3], u[3:], z)[0]
        actual = predict_landing(q[t, p : p + 3], v[t, s : s + 3], z)[0]
        errors.append(1000 * np.linalg.norm(predicted[:2] - actual[:2]))
    errors = np.asarray(errors)
    stats = report["preview"]["landing_xy_error_mm"]
    assert len(errors) == stats["samples"] == 97 and previews[0, 1] == 2
    assert np.allclose(
        [np.sqrt(np.mean(errors**2)), np.percentile(errors, 95), errors.max()],
        [stats[k] for k in ("rmse", "p95", "max")],
        rtol=1e-10,
    )
    return (
        errors,
        q[:, 28] * 1000,
        estimates[:, 0, 2] * 1000,
        captures,
        observations[:, 0, 2] * 1000,
    )


def timeline(data, audit):
    _, truth, est, clocks, measured = data
    period = audit["estimate_interval_ms"]
    cfg = audit["configured"]

    def x(ms):
        return 144 + (ms - 300) * 1176 / 350

    def y(mm):
        return 568 - (mm - 950) * 322 / 350

    text(68, 146, "01", 23, TEAL, 700)
    text(124, 146, "红球第一次抛起后，相机看到的是较早的位置", 27, INK, 700)
    text(
        1330,
        146,
        f"中度噪声   ·   {cfg['fps']} Hz   ·   延迟 {cfg['latency_ms']} ms",
        20,
        MUTED,
        500,
        "end",
    )
    text(68, 210, "高度（mm）", 19, MUTED)
    line(516, 203, 564, 203, INK, 5)
    text(575, 210, "仿真真值", 20)
    dot(742, 203, 6, "white", AMBER, 3.5)
    text(758, 210, "相机观测（按送达时刻）", 20)
    line(1040, 203, 1092, 203, TEAL, 4, "10 6")
    text(1106, 210, "滤波估计（当前时刻）", 20)
    for mm in range(950, 1301, 50):
        line(144, y(mm), 1320, y(mm))
        text(125, y(mm) + 7, mm, 18, MUTED, 400, "end")
    for ms in range(300, 651, 50):
        line(x(ms), 568, x(ms), 575, MUTED, 1.4)
        text(x(ms), 600, ms, 18, MUTED, 400, "middle")
    t = np.arange(300, 651)
    trace(x(t), y(truth[t]), INK, 5.3)
    u = t[t % period == 0]
    assert np.isfinite(est[u // period]).all()
    trace(x(u), y(est[u // period]), TEAL, 3.6, "10 6")
    for (capture, delivery), value in zip(clocks, measured):
        if 300 <= delivery <= 650 and np.isfinite(value):
            dot(x(delivery), y(value), 5.5, "white", AMBER, 3)
    i = np.flatnonzero(clocks[:, 0] == 600)[0]
    a, b = clocks[i]
    diff = measured[i] - truth[b]
    line(x(b), y(measured[i]) + 7, x(b), y(truth[b]) - 5, AMBER, 2.5, "4 4")
    line(x(b) - 9, y(truth[b]), x(b) + 9, y(truth[b]), AMBER, 2)
    svg.append('<rect x="167" y="395" width="583" height="136" fill="white"/>')
    line(181, 402, 181, 525, AMBER, 4)
    text(204, 427, f"{a} ms 采集，{b} ms 送达", 23, AMBER, 700)
    text(204, 465, f"送达时，观测值比红球实际高度高 {diff:.1f} mm。", 20)
    text(204, 502, "滤波器按采集时间修正轨迹，再用重力模型推算当前高度。", 20)
    text(730, 635, "仿真时间（ms）", 20, MUTED, 500, "middle")


def distribution(records, audits):
    line(68, 665, 1332, 665, GRID, 2)
    text(68, 717, "02", 23, TEAL, 700)
    text(124, 717, "两档观测条件下，预判落点偏离了多少？", 27, INK, 700)
    text(
        68,
        759,
        "每个点代表一次接球预判。横坐标为估计轨迹与真实轨迹在接球平面上的水平距离。",
        20,
        MUTED,
    )

    def x(d):
        return 212 + d * 90

    for mm in range(10):
        line(x(mm), 802, x(mm), 1019)
        text(x(mm), 1050, mm, 18, MUTED, 400, "middle")
    for pos, name in [(1140, "均方根误差"), (1280, "95% 分位")]:
        text(pos, 805, name, 19, MUTED, 500, "middle")
    line(68, 911, 1332, 911)
    for data, report, label, color, mid in zip(
        records, audits, ["轻度", "中度"], [BLUE, PURPLE], [854, 963]
    ):
        cfg, stats = report["configured"], report["preview"]["landing_xy_error_mm"]
        text(68, mid - 2, label, 23, color, 700)
        text(68, mid + 28, f"{cfg['fps']} Hz · {cfg['latency_ms']} ms", 16, MUTED)
        # Beeswarm: keep horizontal values exact, separate nearby marks vertically.
        pts = []
        for idx in np.argsort(data[0]):
            px = x(data[0][idx])
            offsets = [0] + [sign * j * 6.75 for j in range(1, 24) for sign in (-1, 1)]
            dy = next(
                v
                for v in offsets
                if all((px - u) ** 2 + (v - w) ** 2 >= 6.65**2 for u, w in pts)
            )
            pts.append((px, dy))
            assert abs(dy) <= 48
            if idx == 0:
                dot(px, mid + dy, 6, "white", color, 3)
            else:
                dot(px, mid + dy, 3.35, color, "white", 0.6)
        for pos, key in [(1140, "rmse"), (1280, "p95")]:
            text(pos, mid + 8, f"{stats[key]:.2f}", 26, color, 700, "middle")
    text(618, 1080, "预判水平误差（mm）", 20, MUTED, 500, "middle")
    dot(76, 1120, 6, "white", MUTED, 2.5)
    text(
        96,
        1127,
        "空心点为首次落入手中的蓝球。每档 34 秒、97 次预判，接球平面高度 852 mm。表中单位为 mm。",
        19,
        MUTED,
    )


if __name__ == "__main__":
    reports = {
        Path(a["file"]).name: a
        for a in json.loads((OUT / "vision_audit.json").read_text())
    }
    files = ["phase5.npz", "vision_moderate.npz"]
    audits = [reports[f] for f in files]
    records = [load(f, reports[f]) for f in files]
    text(68, 69, "R1 三球杂耍中的视觉延迟与落点预测", 39, INK, 700)
    text(1330, 65, "MuJoCo   /   位置观测与弹道滤波", 20, MUTED, 500, "end")
    line(68, 96, 1332, 96, INK, 2)
    timeline(records[1], audits[1])
    distribution(records, audits)
    svg.append("</g></svg>")
    (OUT / "vision_comparison.svg").write_text("\n".join(svg) + "\n", encoding="utf-8")
