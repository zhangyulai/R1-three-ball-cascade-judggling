"""Execute phases in order. Stop on a failed acceptance gate. By default, save new traces under outputs/recheck."""

import argparse
import json
from pathlib import Path

import numpy as np

from cascade.__main__ import DURATIONS
from cascade.metrics import evaluate
from cascade.run import simulate
from cascade.scene import ROOT
from cascade.vision import MODES
from tools.audit_vision import audit as audit_vision


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vision", choices=MODES, default="mild")
    parser.add_argument("--out", type=Path, default=ROOT / "outputs/recheck")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    config = json.loads((ROOT / "configs/best.json").read_text())
    for phase, seconds in DURATIONS.items():
        m, x = simulate(phase, seconds, config[str(phase)], vision=args.vision)
        report = evaluate(m, x, phase)
        report.update(
            params=config[str(phase)], seed=0, jitter_mm=0.0, vision_mode=args.vision
        )
        report["recentered"] = x.recentered
        reference = ROOT / f"outputs/phase{phase}.npz"
        if phase == 5 and args.vision == "moderate":
            reference = ROOT / "outputs/vision_moderate.npz"
        if reference.exists() and reference.parent.resolve() != args.out.resolve():
            with np.load(reference) as previous:
                if str(previous.get("vision_mode", "off")) == args.vision:
                    report["max_difference"] = {
                        k: float(np.max(np.abs(previous[k] - getattr(x, k))))
                        for k in ("q", "v", "torque")
                    }
                    if max(report["max_difference"].values()) > 1e-7:
                        raise RuntimeError(
                            f"Phase {phase} differs from saved reference"
                        )
        print(
            f"Phase {phase}  {report['consecutive_catches']} catches  pass={report['pass']}  {report.get('max_difference', '')}",
            flush=True,
        )
        path = args.out / f"phase{phase}.npz"
        x.save(path)
        if args.vision != "off":
            check = audit_vision(path, phase=phase)
            report["sensor_audit"] = check
            if not check["pass"]:
                raise RuntimeError(check["failures"])
        (args.out / f"phase{phase}.json").write_text(json.dumps(report, indent=2))
        if not report["pass"]:
            raise SystemExit(f"Phase {phase} failed. See {args.out}/phase{phase}.json.")


if __name__ == "__main__":
    main()
