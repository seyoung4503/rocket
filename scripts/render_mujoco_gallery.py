"""Render every episode of a MuJoCo evaluation to MP4 clips, plus a list of what each shows.

    PYTHONPATH=src ../rocket/.venv/bin/python scripts/render_mujoco_gallery.py \
        --episodes 50 --workers 16 --out-dir out/gallery

Same scenarios, controller, estimator and seeds as

    scripts/evaluate_navigation.py --controllers actuator_rcs --modes estimated \
        --edf-roll --edf-rcs --estimator mekf --physics mujoco

so clip <difficulty>-<seed> is episode <seed> of that evaluation.  Each clip
runs from --tail-seconds before touchdown until the vehicle has come to rest,
then holds the last frame.  Writes <out-dir>/v/<difficulty>-<seed>.mp4 and
<out-dir>/clips.json (one record per line).  Needs ffmpeg on PATH.
"""

from __future__ import annotations

import argparse
import json
import sys
import warnings
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

DIFFICULTIES = "calm,moderate,hard,divert,divert_hard,spin"


def _render_one(job) -> dict:
    difficulty, seed, out_dir, size, fps, tail_seconds, hold_seconds, cam_distance = job
    warnings.filterwarnings("ignore")
    import render_mujoco as rm

    ep = rm.render_episode(
        difficulty, seed, fps=fps, width=size, height=size, tail_seconds=tail_seconds,
        cam_distance=cam_distance,
    )
    name = f"v/{difficulty}-{seed:02d}.mp4"
    rm.write_clip(ep["frames"], Path(out_dir) / name, fps, hold_seconds)

    info = ep["info"]
    rec = {
        "scenario": difficulty,
        "seed": seed,
        "file": name,
        "seconds": round(len(ep["frames"]) / fps + hold_seconds, 1),
        "reason": info.get("reason"),
        "success": bool(info.get("success")),
        "touchdown_ok": bool(info.get("touchdown_ok")),
        "stands": bool(info.get("stands")),
        "broke": ep["broke"],
    }
    if ep["touchdown"]:
        rec.update({k: round(v, 2) for k, v in ep["touchdown"].items()})
    return rec


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--difficulties", default=DIFFICULTIES)
    ap.add_argument("--episodes", type=int, default=50)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out-dir", default="out/gallery")
    ap.add_argument("--size", type=int, default=480, help="clip width and height in pixels (even)")
    ap.add_argument("--cam-distance", type=float, default=4.2, help="camera distance in m")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--tail-seconds", type=float, default=5.0)
    ap.add_argument("--hold-seconds", type=float, default=1.0)
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    (out_dir / "v").mkdir(parents=True, exist_ok=True)
    jobs = [
        (d, seed, str(out_dir), args.size, args.fps, args.tail_seconds, args.hold_seconds,
         args.cam_distance)
        for d in args.difficulties.split(",")
        for seed in range(args.episodes)
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        records = list(ex.map(_render_one, jobs, chunksize=1))

    lines = ",\n".join(json.dumps(r, ensure_ascii=False) for r in records)
    (out_dir / "clips.json").write_text("[\n" + lines + "\n]\n", encoding="utf-8")
    total = sum((out_dir / r["file"]).stat().st_size for r in records)
    print(f"wrote {len(records)} clips to {out_dir} ({total / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
