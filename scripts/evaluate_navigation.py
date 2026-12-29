"""Compare controllers on true, raw measured and estimated state.

This isolates the next GNC layer: Navigation. Physics and success criteria still
use the true state, but controllers can be fed:

  * true      -- ideal, not hardware-realistic
  * measured  -- raw noisy measurement
  * estimated -- low-pass/complementary estimated state

Examples:
    python scripts/evaluate_navigation.py --difficulties noisy --episodes 100
    python scripts/evaluate_navigation.py --difficulties hard,noisy --controllers pid,waypoint
    python scripts/evaluate_navigation.py --output docs/navigation_experiments.md
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from rocketsim import dynamics as dyn  # noqa: E402
from rocketsim import quaternion as quat  # noqa: E402
from rocketsim.controllers import (  # noqa: E402
    LandingCvxpyGuidancePID,
    LandingCvxpyMPC,
    LandingCvxpyWaypointPID,
    LandingFeasibleWaypointMPC,
    LandingFullDynamicsMPC,
    LandingPID,
    LandingVerticalMPC,
)
from rocketsim.envs import make_landing_env  # noqa: E402
from rocketsim.navigation import LowPassStateEstimator  # noqa: E402
from rocketsim.navigation.estimator import LowPassEstimatorConfig  # noqa: E402


CONTROLLERS = (
    "pid", "vertical", "cvxpy", "guidance", "waypoint", "feasible", "full",
    "actuator",  # Step 1 actuator-aware MPC + PID waypoint (2026-05-29 v1)
    # A/B sweep on horizontal-tracking aggressiveness in the actuator-aware MPC
    # (q_pos[xy] / q_final_pos[xy]). Default is 1.2 / 45 which causes ~96%
    # gimbal saturation; A and B relax those weights 4x / 8x respectively.
    "actuator_a",
    "actuator_b",
    # Step 2: Step 1 + thrust-magnitude 1st-order lag matching the EDF
    # spool-up tau (vehicle.thrust_time_constant). Still point-mass.
    "actuator2",
    # Step 3: linearized 6-DOF MPC — attitude φ + body ω as states.
    # First MPC that leaves the point-mass assumption.  Uses the same
    # lookahead=10 wrapper machinery as actuator / actuator2.
    "scp",
    # Step 3 warm-start SCP: time-varying linearization around previous
    # plan's attitude trajectory (one SCP iteration per replan).
    "scp_warm",
    # Step 3 full SCP: multi-iteration solver (3 inner iterations).
    "scp_full",
    # Noisy weakness sweep: actuator with EMA smoothing on xy waypoint
    # to attenuate noise-driven replan jitter.
    "actuator_smooth_05",
    "actuator_smooth_07",
    "scp_warm_smooth_05",
    "scp_warm_smooth_07",
    # SpaceX-style time-indexed trajectory tracking variants — drop the
    # single-point lookahead in favor of plan-time-interpolated
    # (p_ref, v_ref, u_ff). See
    # docs/2026-05-29_1653_v1_lookahead_vs_spacex_design.md.
    "tracking_pointmass",
    "tracking_actuator",
    "tracking_actuator2",
    # Full SpaceX-style: bare tracker + position integrator + landing gate
    # + touchdown commit. See trajectory_tracker.LandingTrajectoryTrackingFullMPC.
    "full_pointmass",
    "full_actuator",
    "full_actuator2",
    # Proper SpaceX-style stack built from scratch in src/rocketsim/spacex:
    # min-fuel convex MPC + glideslope + shrinking horizon + time-indexed
    # PD+I tracker. See docs/2026-05-29_1753_v1_spacex_style_design.md.
    "spacex",
    # SpaceX stack with Step 1 (slew) / Step 1+2 (slew + thrust-mag lag)
    # actuator-aware constraints ported into the convex landing MPC.
    "spacex_actuator",
    "spacex_actuator2",
    # Roll-PID-wrapped variants: existing controller + active roll
    # control via Command.roll_cmd (consumed by edf_vane_torque_max).
    "pid_roll",
    "actuator_roll",
    "actuator_roll_tuned",
    "scp_warm_roll",
    # RCS fan-array variants: roll + direct lateral translation (and
    # optional pitch/yaw assist) via the canted fan ring; needs --edf-rcs.
    "pid_rcs",
    "actuator_rcs",
    "actuator_rcs_tuned",
    "scp_warm_rcs",
)

# actuator_rcs re-tuned on the MuJoCo twin with GPS velocity: Optuna trial 17
# of .tuning/actuator_rcs_mujoco.db (2026-12-29, 28 trials, tuning seeds
# 1000-1099, hard / divert_hard / divert).  On the evaluation seeds 0-299
# (300 per scenario, --estimator mekf --gps-velocity --physics mujoco) it
# passes 1729/1800 against 1589/1800 for the untuned actuator_rcs:
# hard 67 -> 88 %, divert_hard 66 -> 91 %  (out/eval_n300_actuator_rcs_t17.md).
# Trial 23 scored the same within noise (1727/1800) and was not kept.
_ACTUATOR_RCS_TUNED = {
    "rcs": dict(kp_pos=3.949137, kd_pos=5.298037, force_clamp=4.898219),
    "gate": dict(creep=0.087895, tight_frac=0.412711,
                 gate_tilt_deg=9.920791, gate_speed=0.996829,
                 v_min=0.395783),
}


MODES = ("true", "measured", "estimated")


def make_controller(name: str, env, plant_model: str):
    vehicle = env.vehicle if plant_model == "oracle" else env.base
    if name == "pid":
        return LandingPID(vehicle, env.world)
    if name == "vertical":
        return LandingVerticalMPC(vehicle, env.world)
    if name == "cvxpy":
        return LandingCvxpyMPC(vehicle, env.world)
    if name == "guidance":
        return LandingCvxpyGuidancePID(vehicle, env.world)
    if name == "waypoint":
        return LandingCvxpyWaypointPID(vehicle, env.world)
    if name == "feasible":
        return LandingFeasibleWaypointMPC(vehicle, env.world)
    if name == "full":
        return LandingFullDynamicsMPC(vehicle, env.world)
    if name == "actuator":
        from rocketsim.controllers import LandingActuatorAwareWaypointPID
        return LandingActuatorAwareWaypointPID(vehicle, env.world)
    if name == "actuator_a":
        from rocketsim.controllers import LandingActuatorAwareWaypointPID
        return LandingActuatorAwareWaypointPID(
            vehicle, env.world, q_pos_xy=0.3, q_final_pos_xy=15.0
        )
    if name == "actuator_b":
        from rocketsim.controllers import LandingActuatorAwareWaypointPID
        return LandingActuatorAwareWaypointPID(
            vehicle, env.world, q_pos_xy=0.15, q_final_pos_xy=8.0
        )
    if name == "actuator2":
        from rocketsim.controllers import LandingActuatorAwareMagLagWaypointPID
        return LandingActuatorAwareMagLagWaypointPID(vehicle, env.world)
    if name == "scp":
        from rocketsim.controllers import LandingScp6DofWaypointPID
        return LandingScp6DofWaypointPID(vehicle, env.world)
    if name == "scp_warm":
        from rocketsim.controllers import LandingScpWarm6DofWaypointPID
        return LandingScpWarm6DofWaypointPID(vehicle, env.world)
    if name == "scp_full":
        from rocketsim.controllers import LandingScpFull6DofWaypointPID
        return LandingScpFull6DofWaypointPID(vehicle, env.world)
    if name == "actuator_smooth_05":
        from rocketsim.controllers import LandingActuatorAwareWaypointPID
        return LandingActuatorAwareWaypointPID(
            vehicle, env.world, xy_ref_alpha=0.5
        )
    if name == "actuator_smooth_07":
        from rocketsim.controllers import LandingActuatorAwareWaypointPID
        return LandingActuatorAwareWaypointPID(
            vehicle, env.world, xy_ref_alpha=0.7
        )
    if name == "scp_warm_smooth_05":
        from rocketsim.controllers import LandingScpWarm6DofWaypointPID
        return LandingScpWarm6DofWaypointPID(
            vehicle, env.world, xy_ref_alpha=0.5
        )
    if name == "scp_warm_smooth_07":
        from rocketsim.controllers import LandingScpWarm6DofWaypointPID
        return LandingScpWarm6DofWaypointPID(
            vehicle, env.world, xy_ref_alpha=0.7
        )
    if name == "tracking_pointmass":
        from rocketsim.controllers import LandingPointMassTrackingMPC
        return LandingPointMassTrackingMPC(vehicle, env.world)
    if name == "tracking_actuator":
        from rocketsim.controllers import LandingActuatorTrackingMPC
        return LandingActuatorTrackingMPC(vehicle, env.world)
    if name == "tracking_actuator2":
        from rocketsim.controllers import LandingActuatorMagLagTrackingMPC
        return LandingActuatorMagLagTrackingMPC(vehicle, env.world)
    if name == "full_pointmass":
        from rocketsim.controllers import LandingPointMassTrackingFullMPC
        return LandingPointMassTrackingFullMPC(vehicle, env.world)
    if name == "full_actuator":
        from rocketsim.controllers import LandingActuatorTrackingFullMPC
        return LandingActuatorTrackingFullMPC(vehicle, env.world)
    if name == "full_actuator2":
        from rocketsim.controllers import LandingActuatorMagLagTrackingFullMPC
        return LandingActuatorMagLagTrackingFullMPC(vehicle, env.world)
    if name == "spacex":
        from rocketsim.spacex import LandingControllerSpaceX
        return LandingControllerSpaceX(vehicle, env.world)
    if name == "spacex_actuator":
        from rocketsim.spacex import (
            ActuatorAwareLandingMPC,
            LandingControllerSpaceX,
        )
        return LandingControllerSpaceX(
            vehicle, env.world, planner_cls=ActuatorAwareLandingMPC
        )
    if name == "spacex_actuator2":
        from rocketsim.spacex import (
            ActuatorMagLagLandingMPC,
            LandingControllerSpaceX,
        )
        return LandingControllerSpaceX(
            vehicle, env.world, planner_cls=ActuatorMagLagLandingMPC
        )
    if name == "pid_roll":
        from rocketsim.controllers import RollPIDWrapper
        return RollPIDWrapper(LandingPID(vehicle, env.world), vehicle, env.world)
    if name == "actuator_roll":
        from rocketsim.controllers import (
            LandingActuatorAwareWaypointPID,
            RollPIDWrapper,
        )
        return RollPIDWrapper(
            LandingActuatorAwareWaypointPID(vehicle, env.world),
            vehicle, env.world,
        )
    if name == "actuator_roll_tuned":
        # Best params from joint actuator+roll tuning (Optuna trial,
        # .tuning/actuator_roll.db, 2026-06-01) run with --edf-roll
        # --edf-vane.  n=20 tuning showed worst-case 50 % (divert_hard)
        # vs the untuned actuator_roll baseline's 44 % -- this controller
        # exists so n=50 verification can confirm.
        from rocketsim.controllers import (
            LandingActuatorAwareWaypointPID,
            RollPIDWrapper,
        )
        inner = LandingActuatorAwareWaypointPID(
            vehicle, env.world,
            slew_factor=0.356485,
            slack_weight=29.539559,
            q_pos_xy=1.073348,
            q_final_pos_xy=100.965930,
            xy_ref_alpha=0.414014,
            lookahead=13,
        )
        return RollPIDWrapper(
            inner, vehicle, env.world,
            kp_roll=1.000273,
            kd_roll=0.473556,
            ki_roll=4.045720,
        )
    if name == "scp_warm_roll":
        from rocketsim.controllers import (
            LandingScpWarm6DofWaypointPID,
            RollPIDWrapper,
        )
        return RollPIDWrapper(
            LandingScpWarm6DofWaypointPID(vehicle, env.world),
            vehicle, env.world,
        )
    if name == "pid_rcs":
        from rocketsim.controllers import LandingPID, RcsWrapper
        return RcsWrapper(LandingPID(vehicle, env.world), vehicle, env.world)
    if name == "actuator_rcs":
        from rocketsim.controllers import (
            LandingActuatorAwareWaypointPID,
            RcsWrapper,
        )
        return RcsWrapper(
            LandingActuatorAwareWaypointPID(vehicle, env.world),
            vehicle, env.world,
        )
    if name == "actuator_rcs_tuned":
        from rocketsim.controllers import (
            LandingActuatorAwareWaypointPID,
            RcsWrapper,
        )
        return RcsWrapper(
            LandingActuatorAwareWaypointPID(
                vehicle, env.world, **_ACTUATOR_RCS_TUNED["gate"]
            ),
            vehicle, env.world, **_ACTUATOR_RCS_TUNED["rcs"],
        )
    if name == "scp_warm_rcs":
        from rocketsim.controllers import (
            LandingScpWarm6DofWaypointPID,
            RcsWrapper,
        )
        return RcsWrapper(
            LandingScpWarm6DofWaypointPID(vehicle, env.world),
            vehicle, env.world,
        )
    raise ValueError(f"unknown controller: {name}")


def summarize_touchdown(env):
    pos = env.state[dyn.POS]
    vel = env.state[dyn.VEL]
    return {
        "offset": float(np.linalg.norm(pos[:2])),
        "vspeed": float(max(0.0, -vel[2])),
        "hspeed": float(np.linalg.norm(vel[:2])),
        "tilt": float(np.rad2deg(quat.tilt_angle(env.state[dyn.QUAT]))),
    }


def _build_estimator(env, estimator_kind: str):
    """Construct the navigation estimator + its initial estimate.

    Returns (estimator, initial_estimate, is_ekf).  The EKF path consumes the
    realistic IMU/GPS/baro sensor bundle; the low-pass path filters the
    full-state measurement.
    """
    if estimator_kind == "ekf":
        from rocketsim.navigation.ekf import EkfStateEstimator

        est_obj = EkfStateEstimator(mass=env.base.mass)
        return est_obj, est_obj.reset(env.sensor_reading), True
    if estimator_kind == "mekf":
        from rocketsim.navigation.mekf import CoupledEkfStateEstimator

        est_obj = CoupledEkfStateEstimator(mass=env.base.mass)
        return est_obj, est_obj.reset(env.sensor_reading), True
    est_obj = LowPassStateEstimator(
        LowPassEstimatorConfig.for_obs_noise(getattr(env, "obs_noise", 0.0))
    )
    return est_obj, est_obj.reset(env.measured), False


def _run_one_episode(args):
    """Top-level worker function for ProcessPoolExecutor (must be picklable).

    Each call constructs a FRESH env/controller/estimator inside the worker
    process, runs one episode, and returns a small dict. All work is local to
    the worker, so episodes can run in true parallel across CPU cores.
    """
    (ep, difficulty, controller_name, mode, plant_model,
     edf_roll, edf_roll_scale, edf_vane, edf_vane_torque_max, edf_rcs,
     estimator_kind, physics, gps_velocity, vehicle_kwargs) = args
    env = make_landing_env(
        difficulty,
        edf_roll=edf_roll, edf_roll_scale=edf_roll_scale,
        edf_vane=edf_vane, edf_vane_torque_max=edf_vane_torque_max,
        edf_rcs=edf_rcs,
        realistic_sensors=(estimator_kind in ("ekf", "mekf")),
        gps_velocity=gps_velocity,
        physics=physics,
        **(vehicle_kwargs or {}),
    )
    env.reset(seed=ep)
    ctrl = make_controller(controller_name, env, plant_model)
    estimator, est, is_ekf = _build_estimator(env, estimator_kind)

    done = False
    ep_energy = 0.0
    while not done:
        if is_ekf:
            # The EKF tracks the *continuous* (inertial) position; the
            # controllers regulate to the pad at the origin.  Convert by
            # subtracting the accumulated divert offset so the divert shows
            # up as a moved target, not a teleported estimate.
            ctrl_state = est.copy()
            ctrl_state[dyn.POS] = ctrl_state[dyn.POS] - env._pad_shift_accum
        elif mode == "estimated":
            ctrl_state = est  # low-pass estimate is already pad-relative
        elif mode == "true":
            ctrl_state = env.state
        elif mode == "measured":
            ctrl_state = env.measured
        else:
            raise ValueError(f"unknown mode: {mode}")
        cmd = ctrl(env.t, ctrl_state)
        ep_energy += cmd.throttle * env.control_dt
        _, _, term, trunc, info = env.step(env.command_to_action(cmd))
        if is_ekf:
            est = estimator.update(env.sensor_reading)
        elif mode == "estimated":
            est = estimator.update(env.measured, env.control_dt)
        done = term or trunc

    reason = info.get("reason", "")
    out = {
        "ep": ep,
        "reason": reason,
        "success": bool(info.get("success", False)),
        # MuJoCo physics only (None otherwise): the touchdown numbers alone,
        # and whether it came to rest upright.  There, success = both.
        "touchdown_ok": info.get("touchdown_ok"),
        "stands": info.get("stands"),
        "energy": ep_energy,
        "touchdown": summarize_touchdown(env) if reason == "touchdown" else None,
    }
    return out


class _ContactTally:
    """Breaks the MuJoCo verdict (success = touchdown numbers ok AND standing at
    rest) into its parts.  All fields stay None under the built-in physics."""

    def __init__(self) -> None:
        self.seen = False
        self.touchdown_ok = 0   # the four touchdown numbers pass (June's criterion)
        self.fell_after_ok = 0  # ...but it tipped over afterwards (false positives)
        self.stands = 0         # at rest upright, whatever the touchdown numbers

    def add(self, touchdown_ok, stands) -> None:
        if stands is None:
            return
        self.seen = True
        self.touchdown_ok += int(bool(touchdown_ok))
        self.fell_after_ok += int(bool(touchdown_ok) and not stands)
        self.stands += int(bool(stands))

    def fields(self) -> dict:
        return {
            "touchdown_ok": self.touchdown_ok if self.seen else None,
            "fell_after_ok": self.fell_after_ok if self.seen else None,
            "stands": self.stands if self.seen else None,
        }


def _aggregate_results(results, env_for_thresholds):
    """Combine per-episode dicts into the shape eval_mode used to return."""
    succ = 0
    landed = 0
    reasons: dict[str, int] = {}
    fail = {"offset": 0, "vspeed": 0, "hspeed": 0, "tilt": 0}
    touchdown = []
    energy = []
    tally = _ContactTally()
    sc = env_for_thresholds.scenario
    for r in sorted(results, key=lambda d: d["ep"]):
        reason = r["reason"]
        reasons[reason] = reasons.get(reason, 0) + 1
        succ += int(r["success"])
        tally.add(r.get("touchdown_ok"), r.get("stands"))
        energy.append(r["energy"])
        if reason == "touchdown" and r["touchdown"] is not None:
            landed += 1
            metrics = r["touchdown"]
            touchdown.append(metrics)
            if not r["success"]:
                if metrics["offset"] > sc.max_touchdown_offset:
                    fail["offset"] += 1
                if metrics["vspeed"] > sc.max_touchdown_vspeed:
                    fail["vspeed"] += 1
                if metrics["hspeed"] > sc.max_touchdown_hspeed:
                    fail["hspeed"] += 1
                if metrics["tilt"] > sc.max_touchdown_tilt_deg:
                    fail["tilt"] += 1
    return {
        "success": succ,
        "landed": landed,
        "reasons": reasons,
        "fail": fail,
        "touchdown": touchdown,
        "energy": energy,
        **tally.fields(),
    }


def eval_mode(
    difficulty: str,
    controller_name: str,
    mode: str,
    n: int,
    plant_model: str,
    n_workers: int = 1,
    edf_roll: bool = False,
    edf_roll_scale: float = 1.0,
    edf_vane: bool = False,
    edf_vane_torque_max: float = 0.5,
    edf_rcs: bool = False,
    estimator_kind: str = "lowpass",
    physics: str = "rocketsim",
    gps_velocity: bool = False,
    vehicle_kwargs: dict | None = None,
):
    env_kwargs = dict(
        edf_roll=edf_roll, edf_roll_scale=edf_roll_scale,
        edf_vane=edf_vane, edf_vane_torque_max=edf_vane_torque_max,
        edf_rcs=edf_rcs,
        realistic_sensors=(estimator_kind in ("ekf", "mekf")),
        gps_velocity=gps_velocity,
        physics=physics,
        **(vehicle_kwargs or {}),
    )
    if n_workers > 1:
        from concurrent.futures import ProcessPoolExecutor

        args_list = [
            (ep, difficulty, controller_name, mode, plant_model,
             edf_roll, edf_roll_scale, edf_vane, edf_vane_torque_max, edf_rcs,
             estimator_kind, physics, gps_velocity, vehicle_kwargs)
            for ep in range(n)
        ]
        with ProcessPoolExecutor(max_workers=n_workers) as ex:
            results = list(ex.map(_run_one_episode, args_list, chunksize=1))
        env_ref = make_landing_env(difficulty, **env_kwargs)
        env_ref.reset(seed=0)
        return _aggregate_results(results, env_ref)

    env = make_landing_env(difficulty, **env_kwargs)
    succ = 0
    landed = 0
    reasons: dict[str, int] = {}
    fail = {"offset": 0, "vspeed": 0, "hspeed": 0, "tilt": 0}
    touchdown = []
    energy = []
    tally = _ContactTally()

    for ep in range(n):
        env.reset(seed=ep)
        ctrl = make_controller(controller_name, env, plant_model)
        # Adaptive estimator: filter strength scales with input noise so
        # clean inputs (hard, obs_noise=0) aren't unnecessarily lagged.
        estimator, est, is_ekf = _build_estimator(env, estimator_kind)

        done = False
        ep_energy = 0.0
        while not done:
            if is_ekf:
                ctrl_state = est.copy()
                ctrl_state[dyn.POS] = ctrl_state[dyn.POS] - env._pad_shift_accum
            elif mode == "estimated":
                ctrl_state = est
            elif mode == "true":
                ctrl_state = env.state
            elif mode == "measured":
                ctrl_state = env.measured
            else:
                raise ValueError(f"unknown mode: {mode}")

            cmd = ctrl(env.t, ctrl_state)
            ep_energy += cmd.throttle * env.control_dt
            _, _, term, trunc, info = env.step(env.command_to_action(cmd))
            if is_ekf:
                est = estimator.update(env.sensor_reading)
            elif mode == "estimated":
                est = estimator.update(env.measured, env.control_dt)
            done = term or trunc

        reason = info.get("reason", "")
        reasons[reason] = reasons.get(reason, 0) + 1
        succ += int(info.get("success", False))
        tally.add(info.get("touchdown_ok"), info.get("stands"))
        energy.append(ep_energy)
        if reason == "touchdown":
            landed += 1
            metrics = summarize_touchdown(env)
            touchdown.append(metrics)
            if not info.get("success", False):
                if metrics["offset"] > env.scenario.max_touchdown_offset:
                    fail["offset"] += 1
                if metrics["vspeed"] > env.scenario.max_touchdown_vspeed:
                    fail["vspeed"] += 1
                if metrics["hspeed"] > env.scenario.max_touchdown_hspeed:
                    fail["hspeed"] += 1
                if metrics["tilt"] > env.scenario.max_touchdown_tilt_deg:
                    fail["tilt"] += 1

    return {
        "success": succ,
        "landed": landed,
        "reasons": reasons,
        "fail": fail,
        "touchdown": touchdown,
        "energy": energy,
        **tally.fields(),
    }


def touchdown_mean(result) -> tuple[float, float, float, float] | None:
    if not result["touchdown"]:
        return None
    arr = np.array(
        [
            [m["offset"], m["vspeed"], m["hspeed"], m["tilt"]]
            for m in result["touchdown"]
        ],
        dtype=float,
    )
    return (
        float(arr[:, 0].mean()),
        float(arr[:, 1].mean()),
        float(arr[:, 2].mean()),
        float(arr[:, 3].mean()),
    )


def print_result(label: str, result, n: int) -> None:
    print(f"=== {label} (n={n}) ===")
    if result.get("stands") is None:
        print(f"  soft landings : {result['success']}/{n} ({100 * result['success'] / n:.0f}%)")
    else:
        ok, fell, st = result["touchdown_ok"], result["fell_after_ok"], result["stands"]
        print(f"  success       : {result['success']}/{n} ({100 * result['success'] / n:.0f}%)"
              "  [touchdown numbers ok AND standing at rest]")
        print(f"  touchdown ok  : {ok}/{n} ({100 * ok / n:.0f}%)  [the four numbers only]")
        print(f"  fell after ok : {fell}  [passed the numbers, then tipped over]")
        print(f"  standing      : {st}/{n} ({100 * st / n:.0f}%)  [whatever the touchdown numbers]")
    print(f"  reached ground: {result['landed']}/{n}")
    print(f"  reasons       : {result['reasons']}")
    print(f"  throttle int  : mean {np.mean(result['energy']):.2f}")
    mean = touchdown_mean(result)
    if mean is not None:
        offset, vspeed, hspeed, tilt = mean
        print(
            "  touchdown mean: "
            f"offset {offset:.2f} m, "
            f"vspeed {vspeed:.2f} m/s, "
            f"hspeed {hspeed:.2f} m/s, "
            f"tilt {tilt:.1f} deg"
        )
    if result["success"] < result["landed"]:
        print(f"  landed fail   : {result['fail']}")
    print()


def format_reasons(reasons: dict[str, int]) -> str:
    if not reasons:
        return ""
    return ", ".join(f"{k}:{v}" for k, v in sorted(reasons.items()))


def append_markdown_table(lines: list[str], records: list[dict]) -> None:
    lines.append("| difficulty | controller | plant model | input | success | touchdown ok | fell after ok | stands | landed | throttle int | touchdown mean | reasons | landed fail |")
    lines.append("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|")
    for rec in records:
        result = rec["result"]
        n = rec["episodes"]
        mean = touchdown_mean(result)
        if mean is None:
            touchdown = "-"
        else:
            offset, vspeed, hspeed, tilt = mean
            touchdown = (
                f"offset {offset:.2f} m, "
                f"vspeed {vspeed:.2f} m/s, "
                f"hspeed {hspeed:.2f} m/s, "
                f"tilt {tilt:.1f} deg"
            )
        fail = "-"
        if result["success"] < result["landed"]:
            fail = format_reasons({k: v for k, v in result["fail"].items() if v})
        if result.get("stands") is None:
            td_ok = fell = stands = "-"  # built-in physics has no ground contact
        else:
            td_ok = f"{result['touchdown_ok']}/{n} ({100 * result['touchdown_ok'] / n:.0f}%)"
            fell = str(result["fell_after_ok"])
            stands = f"{result['stands']}/{n} ({100 * result['stands'] / n:.0f}%)"
        lines.append(
            "| "
            f"{rec['difficulty']} | "
            f"{rec['controller']} | "
            f"{rec['plant_model']} | "
            f"{rec['mode']} | "
            f"{result['success']}/{n} ({100 * result['success'] / n:.0f}%) | "
            f"{td_ok} | "
            f"{fell} | "
            f"{stands} | "
            f"{result['landed']}/{n} | "
            f"{np.mean(result['energy']):.2f} | "
            f"{touchdown} | "
            f"{format_reasons(result['reasons'])} | "
            f"{fail} |"
        )


def write_markdown(path: Path, records: list[dict], episodes: int) -> None:
    lines = [
        "# Navigation / GNC Controller Experiments",
        "",
        "Date: 2026-05-28",
        "",
        "Purpose: compare the same landing controllers when they consume ideal true state, raw noisy measured state, or estimated state. Physics and touchdown scoring always use the true simulated vehicle state.",
        "",
        f"Episodes per row: {episodes}",
        "",
        "Controller labels:",
        "",
        "- `pid`: cascaded LandingPID baseline.",
        "- `vertical`: PID attitude/XY with sampled 1D vertical MPC throttle.",
        "- `cvxpy`: direct 3D point-mass convex MPC thrust-vector guidance plus TVC attitude tracking.",
        "- `guidance`: convex MPC waypoint/feed-forward acceleration tracked by a feedback layer.",
        "- `waypoint`: convex MPC XY waypoint guidance with the existing PID landing gate.",
        "- `feasible`: convex MPC XY waypoint guidance projected into a simple attitude/actuator feasibility envelope before PID tracking.",
        "- `full`: sampled nonlinear MPC that rolls candidates through the same 6-DOF rigid-body dynamics used by the simulator.",
        "",
        "Input labels:",
        "",
        "- `true`: non-hardware upper bound; controller receives exact simulator state.",
        "- `measured`: raw sensor-like measurement.",
        "- `estimated`: controller receives the navigation estimator output.",
        "",
        "Plant model labels:",
        "",
        "- `nominal`: controller uses the nominal EDF model while the episode may randomize the actual vehicle.",
        "- `oracle`: controller is given the randomized vehicle model for that episode. This is not hardware-realistic by itself, but isolates whether failures come from model mismatch versus controller structure.",
        "",
    ]
    append_markdown_table(lines, records)
    lines.extend(
        [
            "",
            "## Readout",
            "",
            "- The comparison is only meaningful within each difficulty because `hard` changes initial conditions and disturbances, while `noisy` isolates sensor noise on top of the moderate disturbance preset.",
            "- A controller that improves under `true` but collapses under `measured` is not ready for hardware; it needs a stronger navigation/estimation layer before controller tuning is meaningful.",
            "- `landed fail` breaks down soft-landing misses after reaching the ground: pad offset, vertical speed, horizontal speed, and tilt.",
            "- With `--physics mujoco`, `success` = touchdown numbers ok AND standing at rest after engine cut. `touchdown ok` is the four numbers alone (what the built-in physics calls success), `fell after ok` counts touchdowns that passed the numbers and then tipped over, `stands` counts vehicles at rest upright whatever the numbers.",
            "",
        ]
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--difficulty",
        default="noisy",
        choices=[
            "calm", "moderate", "hard", "unknown", "recovery", "noisy",
            "divert", "divert_hard", "spin",
        ],
        help="single difficulty; kept for compatibility",
    )
    ap.add_argument(
        "--difficulties",
        default=None,
        help="comma-separated difficulties; overrides --difficulty",
    )
    ap.add_argument("--controller", default="pid", choices=CONTROLLERS)
    ap.add_argument(
        "--controllers",
        default=None,
        help=f"comma-separated controllers: {', '.join(CONTROLLERS)}; overrides --controller",
    )
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument(
        "--plant-model",
        default="nominal",
        choices=["nominal", "oracle"],
        help="controller model: nominal base vehicle or oracle episode vehicle",
    )
    ap.add_argument(
        "--modes",
        default="true,measured,estimated",
        help="comma-separated: true, measured, estimated",
    )
    ap.add_argument("--output", default=None, help="optional markdown output path")
    ap.add_argument(
        "--workers",
        type=int,
        default=1,
        help="number of parallel worker processes (1 = sequential)",
    )
    ap.add_argument(
        "--edf-roll",
        action="store_true",
        help="enable EDF fan reaction torque + gyroscopic precession "
             "(see docs/2026-05-29_2108_v1_edf_roll_physics_design.md)",
    )
    ap.add_argument(
        "--edf-roll-scale",
        type=float,
        default=1.0,
        help="scale factor on EDF roll torque/inertia (1.0 = single fan, "
             "0.1 = ~90 percent cancelled by counter-rotating fan)",
    )
    ap.add_argument(
        "--edf-vane",
        action="store_true",
        help="enable exhaust-vane roll control on the vehicle "
             "(adds active body-z torque authority via Command.roll_cmd)",
    )
    ap.add_argument(
        "--edf-vane-torque-max",
        type=float,
        default=0.5,
        help="maximum vane torque (N·m at full thrust)",
    )
    ap.add_argument(
        "--edf-rcs",
        action="store_true",
        help="enable the side-mounted canted RCS fan array "
             "(throttle-independent roll + direct lateral force; "
             "used by the *_rcs controllers)",
    )
    ap.add_argument(
        "--estimator",
        choices=("lowpass", "ekf", "mekf"),
        default="lowpass",
        help="navigation estimator: 'lowpass'=full-state (idealized); 'ekf'=cascaded; 'mekf'=coupled error-state EKF. realistic sensors auto-enabled for ekf/mekf. (legacy help: filters the full-state "
             "measurement (idealized); 'ekf' fuses a realistic IMU + "
             "intermittent position fix + barometer (forces realistic sensors)",
    )
    ap.add_argument(
        "--physics",
        choices=("rocketsim", "mujoco"),
        default="rocketsim",
        help="physics engine: 'rocketsim'=built-in equations (touchdown = CG at z=0); "
             "'mujoco'=same forces, MuJoCo rigid body + legs + solid ground "
             "(touchdown = first contact, plus a 'still standing' check)",
    )
    ap.add_argument(
        "--gps-velocity",
        action="store_true",
        help="the GPS fix also carries the receiver's Doppler velocity "
             "(0.10 m/s per axis, same 5 Hz as the position fix); needs "
             "--estimator ekf/mekf, and only the mekf fuses it",
    )
    ap.add_argument(
        "--vehicle-json",
        default=None,
        help="vehicle model to fly instead of vehicle.py's defaults: a JSON "
             "file with mass, inertia ([Ixx, Iyy, Izz]), engine_offset and, "
             "when the side-fan ring is already inside those numbers, "
             "rcs_array_mass=0.  Written by cad/layout_model.py --sim-json "
             "(parts layout -> vehicle model).  Controllers read the same "
             "model.",
    )
    args = ap.parse_args()
    if args.gps_velocity and args.estimator != "mekf":
        ap.error("--gps-velocity needs --estimator mekf")
    vehicle_kwargs = None
    if args.vehicle_json:
        import json as _json

        with open(args.vehicle_json) as f:
            spec = _json.load(f)
        vehicle_kwargs = dict(
            vehicle_overrides={k: spec[k] for k in ("mass", "inertia", "engine_offset")}
        )
        if "rcs_array_mass" in spec:
            vehicle_kwargs["rcs_array_mass"] = float(spec["rcs_array_mass"])

    difficulties = (
        [d.strip() for d in args.difficulties.split(",") if d.strip()]
        if args.difficulties
        else [args.difficulty]
    )
    controllers = (
        [c.strip() for c in args.controllers.split(",") if c.strip()]
        if args.controllers
        else [args.controller]
    )
    modes = [m.strip() for m in args.modes.split(",") if m.strip()]
    unknown_controllers = sorted(set(controllers) - set(CONTROLLERS))
    unknown_modes = sorted(set(modes) - set(MODES))
    if unknown_controllers:
        raise ValueError(f"unknown controllers: {unknown_controllers}")
    if unknown_modes:
        raise ValueError(f"unknown modes: {unknown_modes}")

    records = []
    for difficulty in difficulties:
        for controller in controllers:
            print(
                f"Navigation evaluation @ {difficulty}, "
                f"controller={controller}, plant_model={args.plant_model}, "
                f"physics={args.physics}, gps_velocity={args.gps_velocity}, "
                f"vehicle={args.vehicle_json or 'default'}\n"
            )
            for mode in modes:
                result = eval_mode(
                    difficulty,
                    controller,
                    mode,
                    args.episodes,
                    args.plant_model,
                    n_workers=args.workers,
                    edf_roll=args.edf_roll,
                    edf_roll_scale=args.edf_roll_scale,
                    edf_vane=args.edf_vane,
                    edf_vane_torque_max=args.edf_vane_torque_max,
                    edf_rcs=args.edf_rcs,
                    estimator_kind=args.estimator,
                    physics=args.physics,
                    gps_velocity=args.gps_velocity,
                    vehicle_kwargs=vehicle_kwargs,
                )
                print_result(mode, result, args.episodes)
                records.append(
                    {
                        "difficulty": difficulty,
                        "controller": controller,
                        "plant_model": args.plant_model,
                        "mode": mode,
                        "episodes": args.episodes,
                        "result": result,
                    }
                )

    if args.output:
        write_markdown(Path(args.output), records, args.episodes)
        print(f"Wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
