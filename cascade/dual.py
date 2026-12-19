"""Synchronized MuJoCo views with causal overlays of logged position telemetry."""

from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .scene import ROOT
from .vision import PRESETS, SAMPLE_MS

WHITE = "#f3f8ff"
MINT = "#4bf5d0"
FAINT = "#bed2e5"
INK = "#06131f"
VIEW_NAMES = {
    "main": "全身视角",
    "front": "正面视角",
    "side": "侧面视角",
    "oblique": "斜前方视角",
}


@lru_cache(maxsize=12)
def font(px):
    return ImageFont.truetype(str(ROOT / "assets/CameraLabels.otf"), px)


def project(points, origin, rotation, fovy, w, h):
    """Project world points using the head pose at the displayed physics step."""
    relative = (points - origin) @ rotation
    focal = h / (2 * np.tan(np.deg2rad(fovy) / 2))
    depth = -relative[:, 2:]
    xy = relative[:, :2] * [focal, -focal] / np.where(depth > 0, depth, np.nan)
    return xy + [w / 2, h / 2]


class Telemetry:
    def __init__(self, trace):
        self.mode = (
            str(trace["vision_mode"].item()) if "vision_mode" in trace else "off"
        )
        if self.mode != "off":
            self.times = trace["captures"]
            self.xyz = trace["measurements"]
            self.est = trace["estimates"]
            self.touch = trace["touch"]

    def read(self, tick):
        """No future samples. A missing ball in the newest packet stays missing."""
        idx = np.searchsorted(self.times[:, 1], tick, side="right") - 1
        if idx < 0:
            return None
        k = tick // SAMPLE_MS
        latest = self.est[k, :, :3].copy()
        # Invalidate an older free-flight estimate as soon as a touch arrives.
        latest[np.any(self.touch[k * SAMPLE_MS : tick] & 3, axis=0)] = np.nan
        return self.times[idx], self.xyz[idx], latest


class DualView:
    def __init__(self, model, trace, camera, height):
        self.cid = model.cam("head").id
        self.fovy = model.cam_fovy[self.cid]
        self.camera = camera
        self.h = height
        self.w = height * 16 // 9 // 2
        self.scale = height / 1080
        self.data = Telemetry(trace)
        self.labels = Image.new("RGBA", (self.w * 2, self.h))
        draw = ImageDraw.Draw(self.labels)
        # Fade the display edges, keeping the middle and the robot unobstructed.
        for j in range(self.px(112)):
            alpha = round(195 * (1 - j / self.px(112)) ** 1.35)
            for y in (j, self.h - j - 1):
                draw.line((0, y, 2 * self.w, y), fill=(4, 15, 27, alpha))
        draw.line(
            (self.w - 1, 0, self.w - 1, self.h),
            fill=(175, 203, 223, 165),
            width=self.px(2),
        )
        for x, title in [(36, VIEW_NAMES[camera]), (996, "头部视角")]:
            left, top = self.px(x), self.px(31)
            draw.rounded_rectangle(
                (left, top, left + self.px(5), top + self.px(28)), self.px(2), fill=MINT
            )
            self.label(draw, x + 18, 44, title, 29)
        if self.data.mode != "off":
            cfg = PRESETS[self.data.mode]
            level = "轻度" if self.data.mode == "mild" else "中度"
            self.label(draw, 36, 1037, level + "模拟视觉", 25)
            self.label(
                draw,
                225,
                1037,
                f"{cfg['fps']} Hz    ·    延迟 {cfg['latency_ms']} ms    ·    丢测概率 {cfg['drop_probability']:.0%}",
                23,
                FAINT,
            )
            self.marker(draw, self.px(1010), self.px(1038), False)
            self.label(draw, 1037, 1037, "最新观测", 24)
            self.marker(draw, self.px(1195), self.px(1038), True)
            self.label(draw, 1222, 1037, "滤波估计", 24)
        else:
            self.label(draw, 36, 1037, "直接读取球状态", 24)

    def px(self, value):
        return round(value * self.scale)

    def label(self, draw, x, y, text, size, color=WHITE, anchor="lm"):
        draw.text(
            (self.px(x), self.px(y)),
            text,
            font=font(self.px(size)),
            fill=color,
            anchor=anchor,
            stroke_width=1,
            stroke_fill="#101d2a",
        )

    def marker(self, draw, x, y, filtered):
        # Small center markers leave the ball contour visible.
        r = self.px(11 if filtered else 14)
        for color, thickness in [(INK, 6), (MINT if filtered else WHITE, 3)]:
            width = max(1, self.px(thickness))
            if filtered:
                draw.line((x - r, y, x + r, y), fill=color, width=width)
                draw.line((x, y - r, x, y + r), fill=color, width=width)
            else:
                a = r + width // 2
                draw.ellipse((x - a, y - a, x + a, y + a), outline=color, width=width)

    def compose(self, left, right, d, tick):
        frame = Image.new("RGB", (self.w * 2, self.h))
        frame.paste(Image.fromarray(left), (0, 0))
        frame.paste(Image.fromarray(right), (self.w, 0))
        draw = ImageDraw.Draw(frame)
        arrival = self.data.read(tick) if self.data.mode != "off" else None
        if arrival is not None:
            times, observed, filtered = arrival
            for flag, points in enumerate([observed, filtered]):
                pixels = project(
                    points,
                    d.cam_xpos[self.cid],
                    d.cam_xmat[self.cid].reshape(3, 3),
                    self.fovy,
                    self.w,
                    self.h,
                )
                for x, y in pixels:
                    if 0 <= x < self.w and 0 <= y < self.h:
                        self.marker(draw, round(x) + self.w, round(y), flag)
        frame.paste(self.labels, (0, 0), self.labels)
        self.label(
            draw,
            924,
            44,
            f"{tick // 60000:02d}:{tick // 1000 % 60:02d}.{tick % 1000:03d}",
            25,
            WHITE,
            "rm",
        )
        if arrival is not None:
            count = int(np.isfinite(observed[:, 0]).sum())
            self.label(
                draw,
                1884,
                44,
                f"采样 {times[0] * 0.001:.3f} s   →   送达 {times[1] * 0.001:.3f} s",
                22,
                FAINT,
                "rm",
            )
            self.label(
                draw,
                1884,
                1037,
                f"有效观测   {count} / {len(observed)}",
                24,
                WHITE if count == len(observed) else "#ffd482",
                "rm",
            )
        elif self.data.mode != "off":
            self.label(draw, 1884, 1037, "等待观测", 24, FAINT, "rm")
        return frame
