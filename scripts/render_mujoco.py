"""Render one MuJoCo landing episode to a GIF or MP4 (3D view of the same evaluation run).

    PYTHONPATH=src ../rocket/.venv/bin/python scripts/render_mujoco.py \
        --difficulty hard --seed 3 --output out/landing_hard_3.gif

Runs the episode exactly as scripts/evaluate_navigation.py does (same
controller, estimator, seed), with --physics mujoco, and records frames
through the flight and the post-touchdown settle.  The orange bar under the
engine is the thrust: its length follows the thrust magnitude and it leans
with the gimbal.

The output format follows the file extension: .gif (PIL) or .mp4 (needs
ffmpeg on PATH; about 10x smaller).  To render many episodes at once see
scripts/render_mujoco_gallery.py.

To look at the model interactively instead:
    ../rocket/.venv/bin/python -m mujoco.viewer --mjcf=src/rocketsim/assets/rocket.xml
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from collections import deque
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))

import evaluate_navigation as nav  # noqa: E402
from rocketsim import dynamics as dyn  # noqa: E402
from rocketsim import quaternion as quat  # noqa: E402
from rocketsim.envs import make_landing_env  # noqa: E402

THRUST_RGBA = np.array([0.95, 0.5, 0.1, 0.9], dtype=np.float32)


def render_episode(
    difficulty: str,
    seed: int,
    controller: str = "actuator_rcs",
    estimator_kind: str = "mekf",
    fps: int = 20,
    width: int = 480,
    height: int = 480,
    tail_seconds: float = 0.0,
    cam_distance: float = 5.5,
) -> dict:
    """Run one episode and return its frames (H x W x 3 uint8 arrays) and outcome.

    ``tail_seconds`` > 0 keeps only that much flight before touchdown (or, if
    the vehicle never touches down, before the episode ends); everything after
    touchdown is always kept.
    """
    rcs = controller.endswith("_rcs")
    env = make_landing_env(
        difficulty,
        edf_roll=True,
        edf_rcs=rcs,
        realistic_sensors=(estimator_kind in ("ekf", "mekf")),
        physics="mujoco",
    )
    env.reset(seed=seed)
    ctrl = nav.make_controller(controller, env, "nominal")
    estimator, est, is_ekf = nav._build_estimator(env, estimator_kind)

    renderer = mujoco.Renderer(env.model, height=height, width=width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 130.0, -8.0, cam_distance
    every = max(1, int(round(1.0 / (fps * env.sim_dt))))
    before: deque = deque(maxlen=int(tail_seconds * fps) if tail_seconds > 0 else None)
    after: list[np.ndarray] = []
    count = 0

    def record(e, state) -> None:
        nonlocal count
        count += 1
        if count % every:
            return
        pos = e.data.qpos[0:3]
        cam.lookat[:] = (pos[0], pos[1], max(pos[2], 0.8))
        renderer.update_scene(e.data, camera=cam)
        # Thrust bar: from the engine, opposite to the thrust direction.
        thrust = float(state[dyn.THRUST])
        if thrust > 0.5:
            rot = quat.quat_to_rotmat(state[dyn.QUAT])
            gx, gy = e._prev_gimbal
            direction = rot @ dyn.thrust_direction_body(gx, gy)
            engine = pos + rot @ np.array([0.0, 0.0, -e.vehicle.engine_offset])
            tip = engine - direction * (0.6 * thrust / e.vehicle.max_thrust)
            scene = renderer.scene
            if scene.ngeom < scene.maxgeom:
                geom = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(
                    geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                    np.eye(3).flatten(), THRUST_RGBA,
                )
                mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.02, engine, tip)
                scene.ngeom += 1
        (after if e._touched else before).append(renderer.render().copy())

    env.step_hook = record

    done = False
    info: dict = {}
    while not done:
        if is_ekf:
            ctrl_state = est.copy()
            ctrl_state[dyn.POS] = ctrl_state[dyn.POS] - env._pad_shift_accum
        else:
            ctrl_state = est
        cmd = ctrl(env.t, ctrl_state)
        _, _, term, trunc, info = env.step(env.command_to_action(cmd))
        est = estimator.update(env.sensor_reading) if is_ekf else estimator.update(env.measured, env.control_dt)
        done = term or trunc
    renderer.close()

    touchdown = None
    broke: list[str] = []
    if info.get("reason") == "touchdown":
        sc = env.scenario
        touchdown = nav.summarize_touchdown(env)
        limits = {
            "offset": sc.max_touchdown_offset, "vspeed": sc.max_touchdown_vspeed,
            "hspeed": sc.max_touchdown_hspeed, "tilt": sc.max_touchdown_tilt_deg,
        }
        broke = [name for name, lim in limits.items() if touchdown[name] > lim]
    return {
        "frames": list(before) + after,
        "frames_before_touchdown": len(before),
        "info": info,
        "touchdown": touchdown,
        "broke": broke,
    }


def write_gif(frames: list[np.ndarray], path: Path, fps: int) -> None:
    # 64-color palette keeps a 10 s clip to a few MB.
    images = [Image.fromarray(f).quantize(colors=64, dither=Image.Dither.NONE) for f in frames]
    images[0].save(
        path, save_all=True, append_images=images[1:], duration=int(1000 / fps), loop=0,
        optimize=True,
    )


def write_mp4(frames: list[np.ndarray], path: Path, fps: int, crf: int = 30) -> None:
    """H.264 in MP4 through ffmpeg (yuv420p + faststart so browsers play it)."""
    h, w = frames[0].shape[:2]
    cmd = [
        "ffmpeg", "-loglevel", "error", "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "-",
        "-an", "-c:v", "libx264", "-preset", "slow", "-crf", str(crf), "-threads", "1",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path),
    ]
    subprocess.run(cmd, input=b"".join(f.tobytes() for f in frames), check=True)


def write_clip(frames: list[np.ndarray], path: Path, fps: int, hold_seconds: float = 0.0) -> None:
    """Write frames to ``path`` (.gif or .mp4), optionally freezing on the last frame."""
    frames = frames + [frames[-1]] * int(round(hold_seconds * fps))
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix == ".gif":
        write_gif(frames, path, fps)
    elif path.suffix == ".mp4":
        write_mp4(frames, path, fps)
    else:
        raise ValueError(f"unsupported output format: {path.suffix!r} (use .gif or .mp4)")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--difficulty", default="moderate")
    ap.add_argument("--controller", default="actuator_rcs")
    ap.add_argument("--estimator", default="mekf", choices=("lowpass", "ekf", "mekf"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--output", default="out/landing_mujoco.gif", help=".gif or .mp4")
    ap.add_argument(
        "--tail-seconds", type=float, default=0.0,
        help="keep only this many seconds of flight before touchdown (0 = whole episode)",
    )
    ap.add_argument(
        "--hold-seconds", type=float, default=0.0,
        help="freeze on the last frame for this long, so the outcome stays visible",
    )
    ap.add_argument("--cam-distance", type=float, default=5.5, help="camera distance in m")
    args = ap.parse_args()

    ep = render_episode(
        args.difficulty, args.seed, controller=args.controller, estimator_kind=args.estimator,
        fps=args.fps, width=args.width, height=args.height, tail_seconds=args.tail_seconds,
        cam_distance=args.cam_distance,
    )
    out = Path(args.output)
    write_clip(ep["frames"], out, args.fps, args.hold_seconds)

    info = ep["info"]
    print(f"reason={info.get('reason')} success={info.get('success')} "
          f"touchdown_ok={info.get('touchdown_ok')} stands={info.get('stands')}")
    if ep["touchdown"]:
        print("touchdown:", {k: round(v, 2) for k, v in ep["touchdown"].items()})
    if info.get("settle"):
        print("settle:", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in info["settle"].items()})
    print(f"wrote {out} ({len(ep['frames'])} frames, {out.stat().st_size / 1e6:.2f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
