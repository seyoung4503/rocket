"""Checks for the MuJoCo twin (envs/mujoco_env.py).

Run:  PYTHONPATH=src ../rocket/.venv/bin/python tests/test_mujoco_env.py

The twin must (1) agree with hand calculations, (2) agree with the built-in
simulator while in free flight, and (3) add believable ground contact.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from rocketsim import dynamics as dyn  # noqa: E402
from rocketsim import quaternion as quat  # noqa: E402
from rocketsim.envs import make_landing_env  # noqa: E402

G = 9.80665


def _env_at(state: np.ndarray, **kwargs):
    """A calm MuJoCo env whose episode starts exactly at ``state``."""
    env = make_landing_env("calm", physics="mujoco", **kwargs)
    env.reset(seed=0)
    env.state = state.copy()
    env._on_reset()
    return env


def _applied(throttle=0.0, gx=0.0, gy=0.0) -> np.ndarray:
    a = np.zeros(9)
    a[0], a[1], a[2] = throttle, gx, gy
    return a


ZERO = np.zeros(3)


def test_stand_height_matches_model():
    env = make_landing_env("calm", physics="mujoco")
    assert abs(env.stand_height - 0.55) < 1e-9, env.stand_height


def test_vehicle_overrides_move_the_airframe_with_the_cg():
    """A vehicle model from the parts layout (cad/layout_model.py): CG
    0.382 m above the gimbal pivot instead of 0.45 m.  The feet stay 0.10 m
    below the pivot, so the standing CG height becomes 0.482 m, the model's
    mass / inertia are the given ones (no extra side-fan ring added), and the
    default vehicle is left exactly as it was."""
    layout = dict(mass=3.09, inertia=[0.3179, 0.3186, 0.01355], engine_offset=0.382)
    env = make_landing_env("calm", physics="mujoco", edf_rcs=True, rcs_array_mass=0.0,
                           vehicle_overrides=layout)
    assert abs(env.stand_height - 0.482) < 1e-9, env.stand_height
    env.reset(seed=0)
    assert abs(env.stand_height - 0.482) < 1e-9, env.stand_height
    assert env.base.mass == 3.09 and env.base.engine_offset == 0.382
    assert np.allclose(np.diag(env.base.inertia), layout["inertia"])
    assert abs(env.model.body_mass[env._bid] - env.vehicle.mass) < 1e-12
    assert np.allclose(env.model.body_inertia[env._bid], np.diag(env.vehicle.inertia))
    site_z = env.model.site("engine").pos[2]
    assert abs(site_z + 0.382) < 1e-9, site_z

    # standing on its feet at that height, engine off: stays put
    env = _env_at(dyn.initial_state(position=(0, 0, 0.0), thrust=0.0), edf_rcs=True,
                  rcs_array_mass=0.0, vehicle_overrides=layout)
    state = env.state
    for _ in range(250):
        state = env._advance(state, _applied(), ZERO, ZERO)
    assert abs(state[dyn.POS][2]) < 2e-3, state[dyn.POS]
    assert math.degrees(quat.tilt_angle(state[dyn.QUAT])) < 0.1

    default = make_landing_env("calm", physics="mujoco")
    assert abs(default.stand_height - 0.55) < 1e-9
    assert default.base.mass == 2.5 and default.base.engine_offset == 0.45


def test_hand_calc_gimbal_tilt():
    """Hover thrust, gimbal held at 5 deg: torque = T sin(5 deg) * 0.45 m,
    angular acceleration = torque / I = 8.0 rad/s^2, so 0.1 s later the body
    has tilted 0.5 * 8.0 * 0.1^2 rad = 2.3 deg."""
    env = _env_at(dyn.initial_state(position=(0, 0, 5.0), thrust=2.5 * G))
    v = env.vehicle
    hover = v.mass * G
    gimbal = math.radians(5.0)
    alpha = hover * math.sin(gimbal) * v.engine_offset / v.inertia[0, 0]
    expected_deg = math.degrees(0.5 * alpha * 0.1**2)

    state = env.state
    for _ in range(50):  # 0.1 s
        state = env._advance(state, _applied(hover / v.max_thrust, gx=gimbal), ZERO, ZERO)
    tilt_deg = math.degrees(quat.tilt_angle(state[dyn.QUAT]))
    assert abs(alpha - 8.0) < 0.05, alpha
    assert abs(tilt_deg - expected_deg) < 0.02, (tilt_deg, expected_deg)


def test_free_fall_time():
    """No thrust, feet 1 m above the ground: contact after sqrt(2 h / g) = 0.452 s."""
    env = _env_at(dyn.initial_state(position=(0, 0, 1.0)))
    env.vehicle.drag_coeff = 0.0  # pure free fall for the hand formula
    steps = 0
    while not env._touched and steps < 1000:
        env.state = env._integrate(_applied(), ZERO, ZERO)
        steps += 1
    t_contact = steps * env.sim_dt
    assert abs(t_contact - math.sqrt(2 * 1.0 / G)) < 2 * env.sim_dt, t_contact


def test_free_flight_matches_rocketsim():
    """Same open-loop commands, wind and gust force for 1 s: the two engines
    must end at the same state while nothing touches the ground."""
    start = dyn.initial_state(
        position=(0.5, -0.3, 8.0),
        velocity=(0.4, 0.2, -2.0),
        quaternion=(math.cos(0.05), math.sin(0.05), 0.0, 0.0),
        omega=(0.1, -0.2, 0.5),
        thrust=20.0,
    )
    env = _env_at(start, edf_roll=True, edf_rcs=True)
    v, world = env.vehicle, env.world
    wind = np.array([3.0, -1.0, 0.0])
    fext = np.array([0.5, 0.2, 0.0])

    s_ref = start.copy()
    s_mj = env.state
    for i in range(500):
        t = i * env.sim_dt
        a = _applied(0.55 + 0.2 * math.sin(6 * t), 0.05 * math.sin(9 * t), 0.04 * math.cos(7 * t))
        a[4], a[6] = 2.0 * math.sin(5 * t), 0.3  # RCS lateral force + roll torque
        s_ref = dyn.rk4_step(s_ref, a, env.sim_dt, v, world, wind, fext)
        s_mj = env._advance(s_mj, a, wind, fext)

    assert env.data.ncon == 0
    pos_err = np.linalg.norm(s_mj[dyn.POS] - s_ref[dyn.POS])
    vel_err = np.linalg.norm(s_mj[dyn.VEL] - s_ref[dyn.VEL])
    ang_err = math.degrees(
        2 * math.acos(min(1.0, abs(float(np.dot(s_mj[dyn.QUAT], s_ref[dyn.QUAT])))))
    )
    assert pos_err < 1e-4, pos_err  # 0.1 mm after 1 s of maneuvering
    assert vel_err < 1e-4, vel_err
    assert ang_err < 0.01, ang_err
    assert abs(s_mj[dyn.THRUST] - s_ref[dyn.THRUST]) < 1e-3


def test_gentle_drop_stands():
    """Upright, 5 cm above the ground, no thrust: it lands on its feet and stays up."""
    env = _env_at(dyn.initial_state(position=(0, 0, 0.05)))
    while not env._touched:
        env.state = env._integrate(_applied(), ZERO, ZERO)
    done, reason = env._check_done()
    assert done and reason == "touchdown"
    assert env.settle["stands"], env.settle
    assert env.settle["final_tilt_deg"] < 1.0, env.settle
    # resting CG height = standing height (feet on the floor, not sunk in)
    assert abs(env.data.qpos[2] - env.stand_height) < 5e-3, env.data.qpos[2]


def test_sideways_touchdown_falls_over():
    """Coming down tilted 35 deg with sideways speed: it must not be counted as standing."""
    half = math.radians(35.0) / 2
    env = _env_at(
        dyn.initial_state(
            position=(0, 0, 0.3),
            velocity=(1.5, 0.0, -1.0),
            quaternion=(math.cos(half), 0.0, math.sin(half), 0.0),
        )
    )
    while not env._touched:
        env.state = env._integrate(_applied(), ZERO, ZERO)
    env._check_done()
    assert not env.settle["stands"], env.settle
    assert env.settle["final_tilt_deg"] > 45.0, env.settle


def test_episode_reports_both_verdicts():
    """A full PID landing through the public step() API: info carries the
    touchdown-numbers verdict, the 'stands' verdict, and success = both."""
    from rocketsim.controllers import LandingPID

    env = make_landing_env("calm", physics="mujoco")
    env.reset(seed=0)
    ctrl = LandingPID(env.base, env.world)
    done = False
    while not done:
        cmd = ctrl(env.t, env.state)
        _, _, term, trunc, info = env.step(env.command_to_action(cmd))
        done = term or trunc
    assert info["reason"] == "touchdown", info
    assert info["touchdown_ok"] is True, info
    assert info["stands"] is True, info
    assert info["success"] is True, info


class _SidePush:
    """Disturbance stub: no wind, a steady sideways force on the CG."""

    def __init__(self, force_n: float):
        self.force = np.array([force_n, 0.0, 0.0])

    def step(self, t, dt, rng):
        return ZERO, self.force


def test_ok_touchdown_that_tips_over_is_a_failure():
    """Comes down upright at 0.2 m/s on the pad, so the four touchdown numbers
    pass.  A steady 15 N side force (tipping needs m*g*0.25/0.55 = 11 N) then
    pushes it over.  success must be False."""
    env = _env_at(dyn.initial_state(position=(0, 0, 0.004), velocity=(0, 0, -0.2)))
    env.disturbance = _SidePush(15.0)
    engine_off = np.zeros(env.action_space.shape)
    engine_off[0] = -1.0
    done = False
    while not done:
        _, _, term, trunc, info = env.step(engine_off)
        done = term or trunc
    assert info["reason"] == "touchdown", info
    assert info["touchdown_ok"] is True, info
    assert info["stands"] is False, info
    assert info["success"] is False, info


if __name__ == "__main__":
    tests = [(k, f) for k, f in sorted(globals().items()) if k.startswith("test_") and callable(f)]
    for name, fn in tests:
        fn()
        print(f"ok  {name}")
    print("all tests passed")
