"""Build and integrity-check the portable source, assets, videos and evidence bundle."""

import json
import re
from hashlib import sha256
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

ROOT = Path(__file__).resolve().parents[1]
INCLUDE = [
    "README.md",
    "EXPERIMENTS.md",
    ".gitattributes",
    ".gitignore",
    "local.env",
    "run.sh",
    "requirements.txt",
    "cascade/*.py",
    "tests/*.py",
    "tools/*.py",
    "tools/*.sh",
    "configs/*.json",
    "assets/**/*",
    "outputs/*.json",
    "outputs/*.npz",
    "outputs/dual_cover.jpg",
    "outputs/*.png",
    "outputs/vision_comparison.svg",
    "outputs/runs/endurance_120s.*",
    "logs/verify.txt",
    "logs/unittest.log",
    "logs/live_smoke.txt",
    "logs/development/stress5mm_before.json",
    "logs/development/padded/phase2_initial.txt",
    "logs/development/padded/phase3_initial.json",
    "logs/development/padded/passed/phase*.json",
    "logs/development/padded/passed/audit.json",
    "logs/development/native/phase*.json",
]


def package():
    outputs = ROOT / "outputs"
    if any(outputs.glob("*.partial.mp4")):
        raise RuntimeError("Finish recording all views before packaging.")
    media = json.loads((outputs / "media.json").read_text())
    dual = json.loads((outputs / "dual_audit.json").read_text())
    assert set(dual) == {"mild", "moderate"}
    for row in dual.values():
        assert row["external_registration_passed"]
        assert row["stream"]["sha256"] == media[row["movie"]]["sha256"]
        assert (
            row["trace_sha256"]
            == sha256((outputs / row["trace"]).read_bytes()).hexdigest()
        )
    vision = json.loads((outputs / "vision_audit.json").read_text())
    assert all(rec["pass"] for rec in vision) and {
        rec["vision_mode"] for rec in vision
    } == {"mild", "moderate"}
    for name, info in media.items():
        assert sha256((outputs / name).read_bytes()).hexdigest() == info["sha256"], name
    files = sorted(
        {
            f.relative_to(ROOT)
            for pattern in INCLUDE
            for f in ROOT.glob(pattern)
            if f.is_file()
        }
    )
    files.extend(Path("outputs") / name for name in sorted(media))
    for link in re.findall(r"\]\(([^)]+)\)", (ROOT / "README.md").read_text()):
        if not link.startswith("https://"):
            assert Path(link) in files, link
    archive = ROOT / "R1_Cascade.zip"
    sums = []
    with ZipFile(archive, "w") as z:
        for p in files:
            path = ROOT / p
            sums.append(sha256(path.read_bytes()).hexdigest() + "  " + p.as_posix())
            compressed = p.suffix not in {".mp4", ".npz", ".jpg", ".png"}
            z.write(
                path,
                "R1_Cascade/" + p.as_posix(),
                compress_type=ZIP_DEFLATED if compressed else ZIP_STORED,
            )
        z.writestr("R1_Cascade/SHA256SUMS", "\n".join(sums) + "\n")
    with ZipFile(archive) as z:
        assert z.testzip() is None
    print(
        f"{len(files)} files | {archive.name} | {archive.stat().st_size / 1e6:.2f} MB"
    )
    print("sha256", sha256(archive.read_bytes()).hexdigest())


if __name__ == "__main__":
    package()
