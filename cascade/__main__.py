"""Command-line entry point for live execution, testing and offscreen recording."""

import argparse
import json
import os
from pathlib import Path

from .metrics import evaluate
from .run import simulate
from .scene import ROOT, VIEWS
from .video import render
from .vision import MODES

DURATIONS = {2: 22, 3: 23, 4: 34, 5: 34}


def main():
    ap = argparse.ArgumentParser(description="R1 + Dex3-1 | MuJoCo 三球杂耍")
    ap.add_argument("--phase", type=int, choices=DURATIONS, default=5)
    ap.add_argument(
        "--mode",
        choices=["live", "record", "test"],
        default="live"
        if os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")
        else "test",
    )
    ap.add_argument("--seconds", type=float)
    ap.add_argument("--config", type=Path, default=ROOT / "configs/best.json")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jitter-mm", type=float, default=0.0)
    ap.add_argument(
        "--vision",
        choices=MODES,
        default="mild",
        help="球位置观测，off 为直接读取，mild 和 moderate 为两档模拟视觉",
    )
    ap.add_argument("--camera", choices=VIEWS, default="main")
    ap.add_argument(
        "--dual-view",
        action=argparse.BooleanOptionalAction,
        help="录制时并排显示外部机位与头部视角。开启模拟视觉时默认启用，可用 --no-dual-view 关闭",
    )
    ap.add_argument("--height", type=int, choices=[540, 720, 1080], default=1080)
    ap.add_argument("--fps", type=int, choices=[24, 25, 30, 50, 60], default=50)
    ap.add_argument(
        "--name", default="latest", help="Output prefix under outputs/runs/"
    )
    args = ap.parse_args()
    if args.dual_view and args.camera == "head":
        ap.error("分屏左侧请选择 main、front、side 或 oblique 机位")
    if args.dual_view is None:
        args.dual_view = args.vision != "off" and args.camera != "head"
    if not args.name.replace("_", "").replace("-", "").isalnum():
        ap.error("请用字母、数字、连字符或下划线指定文件名")
    seconds = DURATIONS[args.phase] if args.seconds is None else args.seconds
    if seconds < 0.5 or args.jitter_mm < 0:
        ap.error("时长需至少 0.5 秒，扰动需为非负数")
    cfg = json.loads(args.config.read_text())[str(args.phase)]
    (ROOT / "outputs/runs").mkdir(exist_ok=True, parents=True)
    dest = ROOT / "outputs/runs" / args.name
    viewer = None
    if args.mode == "live":
        from .live import Live

        viewer = Live(args.camera)
        print(
            "按 1、2、3、4、5 切换正面、侧面、斜前方、主机位和头部视角。空格暂停，Esc 退出。",
            flush=True,
        )
    try:
        m, trace = simulate(
            args.phase,
            seconds,
            cfg,
            args.seed,
            args.jitter_mm / 1000,
            viewer is not None,
            viewer,
            vision=args.vision,
        )
    except (KeyboardInterrupt, InterruptedError):
        print("本次运行已中止，未写入验收结果。")
        return
    finally:
        if viewer:
            viewer.close()
    report = evaluate(m, trace, args.phase)
    report.update(
        params=cfg,
        seed=args.seed,
        jitter_mm=args.jitter_mm,
        vision_mode=args.vision,
        recentered=trace.recentered,
    )
    trace.save(dest.with_suffix(".npz"))
    dest.with_suffix(".json").write_text(json.dumps(report, indent=2))
    print(
        f"仿真 {seconds:.3f} 秒，连续接球 {report['consecutive_catches']} 次，分球计数 {report['per_ball']}。"
    )
    print(
        f"达到阶段门槛 {report['pass']}，异常 {report['violations'][:3]}。记录位置 {dest}.json"
    )
    if "vision" in report:
        info = report["vision"]
        print(
            f"模拟视觉 {args.vision}，{info['fps']} Hz，延迟 {info['latency_ms']} ms，实测丢测率 {info['drop_fraction']:.2%}，预瞄修正 {info['preview_updates']} 次。"
        )
    if args.mode == "record":
        render(
            dest.with_suffix(".npz"),
            dest.with_suffix(".mp4"),
            args.camera,
            args.height,
            args.fps,
            dual_view=args.dual_view,
        )


if __name__ == "__main__":
    main()
