"""Decode each complete MP4, verify rate and duration, and record artifact digests."""

import hashlib
import json
import subprocess
from fractions import Fraction

from cascade.scene import ROOT

MANIFEST = {
    "R1_dual_mild_1080p.mp4": (34, 30),
    "R1_dual_moderate_1080p.mp4": (34, 30),
    "R1_endurance_120s.mp4": (120, 30),
    "phase2_oblique.mp4": (22, 50),
    "phase3_front.mp4": (23, 50),
    "phase4_front.mp4": (34, 50),
    "phase5_front.mp4": (34, 50),
    "phase5_side.mp4": (34, 50),
    "phase5_oblique.mp4": (34, 50),
}


def inspect(name, seconds, rate):
    path = ROOT / "outputs" / name
    info = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=width,height,pix_fmt,codec_name,r_frame_rate,duration,nb_frames:frame=best_effort_timestamp_time",
                "-of",
                "json",
                str(path),
            ]
        )
    )
    stream = info["streams"][0]
    assert (stream["width"], stream["height"]) == (1920, 1080)
    assert stream["codec_name"] == "h264" and stream["pix_fmt"] == "yuv420p"
    assert (
        float(stream["duration"]) == seconds
        and Fraction(stream["r_frame_rate"]) == rate
    )
    assert len(info["frames"]) == int(stream["nb_frames"]) == seconds * rate
    error = max(
        abs(float(f["best_effort_timestamp_time"]) - i / rate)
        for i, f in enumerate(info["frames"])
    )
    assert error < 1.0e-6
    print(name, len(info["frames"]), rate, seconds, flush=True)
    return {
        **stream,
        "max_timestamp_error_s": error,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
    }


if __name__ == "__main__":
    results = {name: inspect(name, *params) for name, params in MANIFEST.items()}
    (ROOT / "outputs/media.json").write_text(json.dumps(results, indent=2))
