#!/usr/bin/env bash
# Render the release from motor commands through the same MuJoCo scene as the live viewer.
set -euo pipefail
cd "$(dirname "$0")/.."
./run.sh --help >/dev/null
source local.env
python -m cascade.video outputs/phase5.npz outputs/R1_dual_mild_1080p.mp4 --camera main --fps 30 --dual-view
python -m cascade.video outputs/vision_moderate.npz outputs/R1_dual_moderate_1080p.mp4 --camera main --fps 30 --dual-view
ffmpeg -nostdin -v error -ss 0.9666 -i outputs/R1_dual_moderate_1080p.mp4 -frames:v 1 -q:v 2 -y outputs/dual_cover.jpg
for pair in "5 front" "5 side" "5 oblique" "2 oblique" "3 front" "4 front"; do
    read -r phase view <<<"$pair"
    python -m cascade.video "outputs/phase${phase}.npz" "outputs/phase${phase}_${view}.mp4" --camera "$view" --height 1080 --fps 50
done
python -m cascade.video outputs/runs/endurance_120s.npz outputs/R1_endurance_120s.mp4 --camera oblique --height 1080 --fps 30
ffprobe -v error -count_frames -select_streams v:0 -show_entries stream=width,height,codec_name,r_frame_rate,nb_read_frames,duration,pix_fmt -of json outputs/R1_endurance_120s.mp4 >outputs/endurance_video.json
python tools/verify_native.py
python tools/check_dual.py
python tools/verify_media.py
