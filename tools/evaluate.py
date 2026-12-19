"""Full-length seeded trials. Every requested run is retained in the report."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from cascade.metrics import evaluate
from cascade.run import simulate
from cascade.scene import ROOT
from cascade.vision import MODES

DURATIONS = {2: 22, 3: 23, 4: 34, 5: 34}


def trial(request):
    phase, seed, jitter, cfg, vision = request
    m, out = simulate(
        phase, DURATIONS[phase], cfg, seed=seed, jitter=jitter, vision=vision
    )
    r = evaluate(m, out, phase)
    return dict(
        phase=phase,
        vision=r.get("vision", {"mode": "off"}),
        seed=seed,
        jitter_mm=jitter * 1000,
        initial_position_m=out.q[0, 26:].reshape((-1, 7))[:, :3].tolist(),
        passed=r["pass"],
        recentered=out.recentered,
        consecutive_catches=r["consecutive_catches"],
        per_ball=r["per_ball"],
        violations=r["violations"],
        duration_s=r["duration_s"],
        peak_force_N=max(r["peak_ball_force_N"]),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vision", choices=MODES, default="off")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--seed", type=int, default=100)
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument(
        "--mm",
        type=float,
        default=0.25,
        help="uniform initial x/y perturbation per axis in mm",
    )
    parser.add_argument("--phases", type=int, nargs="+", default=[2, 3, 4, 5])
    parser.add_argument("--output")
    args = parser.parse_args()
    if not args.output:
        args.output = (
            "outputs/trials.json"
            if args.vision == "off"
            else f"outputs/trials_{args.vision}.json"
        )
    cfg = json.loads((ROOT / "configs/best.json").read_text())
    jobs = [
        (k, s, args.mm / 1000, cfg[str(k)], args.vision)
        for k in args.phases
        for s in range(args.seed, args.seed + args.runs)
    ]
    results = []
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for result in pool.map(trial, jobs):
            results.append(result)
            print(
                result["phase"],
                result["seed"],
                result["passed"],
                result["consecutive_catches"],
                result["violations"][:1],
                flush=True,
            )
    report = {
        "vision": args.vision,
        "jitter_mm": args.mm,
        "runs": results,
        "summary": {},
    }
    for k in args.phases:
        group = [r for r in results if r["phase"] == k]
        counts = [r["consecutive_catches"] for r in group]
        success = sum(r["passed"] for r in group)
        report["summary"][k] = dict(
            passed=success,
            trials=len(group),
            success_rate=success / len(group),
            min_catches=min(counts),
            max_catches=max(counts),
            mean_catches=float(np.mean(counts)),
        )
    print(report["summary"])
    (ROOT / args.output).write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
