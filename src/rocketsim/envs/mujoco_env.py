"""MuJoCo-backed landing environment: the same task, a second physics engine.

Division of labor
-----------------
* **Forces and torques** (thrust + gimbal, drag, wind, EDF roll reaction, vanes,
  RCS array) come from the SAME code as the built-in simulator,
  ``dynamics.state_derivative``.  The applied wrench is recovered from the
  accelerations it returns, so there is exactly one force model in the project.
* **Motion** (F = m a, torque = I alpha, ground contact, time integration) is
  solved by MuJoCo instead of ``dynamics.rk4_step``.

What is new compared with the built-in simulator
------------------------------------------------
* The vehicle has legs and the ground is a solid surface.
* "Touchdown" is the first contact with the ground (a foot, or the body if it
  comes down sideways) instead of the CG crossing z = 0.  The stored state at
  that instant is judged by the unchanged ``LandingScenario.is_soft_landing``
  thresholds and reported as ``info["touchdown_ok"]`` — the verdict the
  built-in simulator calls success.
* After touchdown the engine is cut and the simulation keeps going until the
  vehicle comes to rest (at most ``settle_time`` seconds; rigid legs can rock
  for ~3 s before settling).  ``info["stands"]`` reports whether it came to
  rest upright — something the built-in simulator cannot see.
* ``info["success"]`` is the landing verdict: ``touchdown_ok`` AND ``stands``.
  A touchdown that passes the four numbers and then tips over is a failure
  (decided 2026-12-28).  The terminal reward still uses the touchdown numbers.

Altitude convention: ``state[POS][2]`` is the CG height minus the standing CG
height, so z = 0 still means "feet on the ground while upright" and scenarios,
controllers and sensors work unchanged.
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from .. import dynamics as dyn
from .. import quaternion as quat
from .landing_env import LandingEnv

MODEL_PATH = Path(__file__).resolve().parent.parent / "assets" / "rocket.xml"


def shifted_model_xml(engine_offset: float) -> str | None:
    """rocket.xml with the airframe moved along z so that the gimbal pivot
    (the "engine" site) sits ``engine_offset`` below the CG (= the body
    origin).  Feet, legs and hull all move together, so the standing CG
    height follows the vehicle model.  None when rocket.xml already matches.
    """
    import xml.etree.ElementTree as ET

    root = ET.parse(MODEL_PATH).getroot()
    body = next(b for b in root.iter("body") if b.get("name") == "rocket")
    site = next(el for el in body.iter("site") if el.get("name") == "engine")
    dz = -float(engine_offset) - float(site.get("pos").split()[2])
    if abs(dz) < 1e-12:
        return None
    for el in list(body.iter("geom")) + list(body.iter("site")):
        if el.get("fromto"):
            v = [float(x) for x in el.get("fromto").split()]
            v[2] += dz
            v[5] += dz
            el.set("fromto", " ".join(repr(x) for x in v))
        else:
            v = [float(x) for x in el.get("pos", "0 0 0").split()]
            v[2] += dz
            el.set("pos", " ".join(repr(x) for x in v))
    return ET.tostring(root, encoding="unicode")


def stand_height(model: mujoco.MjModel) -> float:
    """CG height above the ground when the vehicle stands upright on its feet."""
    lowest = min(
        model.geom_pos[g][2] - model.geom_size[g][0]
        for g in range(model.ngeom)
        if model.geom(g).name.startswith("foot")
    )
    return float(-lowest)


class MujocoLandingEnv(LandingEnv):
    def __init__(
        self,
        *args,
        settle_time: float = 6.0,
        stand_tilt_deg: float = 10.0,
        rest_hold: float = 0.2,
        **kwargs,
    ):
        super().__init__(*args, **kwargs)
        # Post-touchdown check: engine cut, simulate until at rest (at most
        # settle_time seconds); the vehicle "stands" if it is at rest with a
        # tilt below stand_tilt_deg.  "At rest" = slower than 2 cm/s and
        # 0.05 rad/s for rest_hold seconds in a row.
        self.settle_time = settle_time
        self.stand_tilt_deg = stand_tilt_deg
        self.rest_hold = rest_hold

        self._model_engine_offset: float | None = None
        self.sync_model()

        self._touched = False
        self._post_touch_state: np.ndarray | None = None
        self.settle: dict | None = None
        # Optional observer called after every physics step (flight and
        # settle) with (env, state) — used by scripts/render_mujoco.py.
        self.step_hook = None

    def sync_model(self) -> None:
        """(Re)build the MuJoCo model when the nominal lever arm changed.

        rocket.xml is drawn for the default vehicle (CG 0.45 m above the
        gimbal pivot).  A vehicle model with another ``engine_offset`` (see
        ``make_landing_env(vehicle_overrides=...)``) gets the same airframe
        placed at its own CG.  The nominal value is used, not the
        per-episode randomized one, so the default vehicle keeps exactly the
        geometry it always had.
        """
        offset = float(self.base.engine_offset)
        if self._model_engine_offset == offset:
            return
        xml = shifted_model_xml(offset)
        if xml is None:
            self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        else:
            self.model = mujoco.MjModel.from_xml_string(xml)
        self.model.opt.timestep = self.sim_dt
        self.model.opt.gravity[:] = (0.0, 0.0, -self.world.gravity)
        self.data = mujoco.MjData(self.model)
        self._bid = self.model.body("rocket").id
        self.stand_height = stand_height(self.model)
        self._model_engine_offset = offset

    # --- rocketsim state <-> MuJoCo qpos/qvel --------------------------------
    # Free joint: qpos = [xyz (world), quat wxyz (body->world)],
    #             qvel = [linear velocity (world), angular velocity (body)]
    # which is exactly the rocketsim state layout apart from the origin.

    def _origin(self) -> np.ndarray:
        """World position of the state's origin (pad center at standing CG height)."""
        return self._pad_shift_accum + np.array([0.0, 0.0, self.stand_height])

    def _write_state(self, state: np.ndarray) -> None:
        d = self.data
        d.qpos[0:3] = state[dyn.POS] + self._origin()
        d.qpos[3:7] = state[dyn.QUAT]
        d.qvel[0:3] = state[dyn.VEL]
        d.qvel[3:6] = state[dyn.OMEGA]

    def _read_state(self, thrust: float) -> np.ndarray:
        d = self.data
        s = np.zeros(dyn.STATE_DIM)
        s[dyn.POS] = d.qpos[0:3] - self._origin()
        s[dyn.QUAT] = quat.quat_normalize(d.qpos[3:7])
        s[dyn.VEL] = d.qvel[0:3]
        s[dyn.OMEGA] = d.qvel[3:6]
        s[dyn.THRUST] = thrust
        return s

    # --- physics hooks -------------------------------------------------------

    def _on_reset(self) -> None:
        self.sync_model()
        v = self.vehicle
        inertia = np.asarray(v.inertia, dtype=float)
        if not np.allclose(inertia, np.diag(np.diag(inertia))):
            raise ValueError("MujocoLandingEnv needs a diagonal inertia tensor")
        self.model.body_mass[self._bid] = v.mass
        self.model.body_inertia[self._bid] = np.diag(inertia)
        mujoco.mj_setConst(self.model, self.data)
        mujoco.mj_resetData(self.model, self.data)
        self._write_state(self.state)
        mujoco.mj_forward(self.model, self.data)
        self._touched = False
        self._post_touch_state = None
        self.settle = None

    def _advance(
        self, state: np.ndarray, applied: np.ndarray, wind: np.ndarray, fext: np.ndarray
    ) -> np.ndarray:
        """One sim step: rocketsim computes the wrench, MuJoCo moves the body."""
        v = self.vehicle
        dt = self.sim_dt

        # MuJoCo holds the applied wrench constant over the step, so evaluate
        # it at the middle of the step (midpoint rule): predict the mid-step
        # state with the force model, then take the wrench there.  This keeps
        # the twin second-order accurate against rocketsim's RK4.  Thrust
        # spool-up is a first-order lag, so its exact solution is used.
        thrust_cmd = float(np.clip(applied[0], 0.0, 1.0)) * v.max_thrust
        gap = state[dyn.THRUST] - thrust_cmd
        tau = v.thrust_time_constant
        s_mid = state + 0.5 * dt * dyn.state_derivative(state, applied, v, self.world, wind, fext)
        s_mid[dyn.QUAT] = quat.quat_normalize(s_mid[dyn.QUAT])
        s_mid[dyn.THRUST] = thrust_cmd + gap * math.exp(-0.5 * dt / tau)

        d = dyn.state_derivative(s_mid, applied, v, self.world, wind, fext)

        # Recover the applied wrench.  MuJoCo adds gravity and the gyroscopic
        # term (omega x I omega) itself, so both are taken back out here.
        f_world = v.mass * d[dyn.VEL]
        f_world[2] += v.mass * self.world.gravity
        omega = s_mid[dyn.OMEGA]
        tau_body = v.inertia @ d[dyn.OMEGA] + np.cross(omega, v.inertia @ omega)
        rot = quat.quat_to_rotmat(s_mid[dyn.QUAT])

        self.data.xfrc_applied[self._bid, 0:3] = f_world
        self.data.xfrc_applied[self._bid, 3:6] = rot @ tau_body
        mujoco.mj_step(self.model, self.data)
        new_state = self._read_state(thrust_cmd + gap * math.exp(-dt / tau))
        if self.step_hook is not None:
            self.step_hook(self, new_state)
        return new_state

    def _integrate(self, applied: np.ndarray, wind: np.ndarray, fext: np.ndarray) -> np.ndarray:
        before = self.state
        after = self._advance(before, applied, wind, fext)
        if self.data.ncon > 0 and not self._touched:
            # First ground contact.  Keep the state from the start of this
            # step as the touchdown state, so the contact force has not yet
            # changed the velocities that the soft-landing check looks at.
            self._touched = True
            self._post_touch_state = after
            return before.copy()
        return after

    def _check_done(self) -> tuple[bool, str]:
        if self._touched:
            if self.settle is None:
                self.settle = self._settle()
            return True, "touchdown"
        # The ground is handled by contact above, not by CG height, so keep
        # the scenario's z <= pad_alt rule from firing on its own.
        s = self.state.copy()
        s[2] = max(s[2], self.scenario.pad_alt + 1e-9)
        return self.scenario.check_done(s, self.t)

    def _settle(self) -> dict:
        """Engine cut at touchdown; simulate until at rest and see if it stayed up."""
        hold = np.zeros(9)
        hold[1:3] = self._prev_gimbal  # gimbal stays where it was, throttle 0, RCS off
        state = self._post_touch_state
        start_xy = self.data.qpos[0:2].copy()
        max_tilt = math.degrees(quat.tilt_angle(state[dyn.QUAT]))
        t = self.t
        rest_needed = int(round(self.rest_hold / self.sim_dt))
        rest_steps = 0
        steps = 0
        for steps in range(1, int(round(self.settle_time / self.sim_dt)) + 1):
            wind, fext = self.disturbance.step(t, self.sim_dt, self._rng)
            state = self._advance(state, hold, wind, fext)
            t += self.sim_dt
            max_tilt = max(max_tilt, math.degrees(quat.tilt_angle(state[dyn.QUAT])))
            moving = (
                np.linalg.norm(state[dyn.VEL]) > 0.02 or np.linalg.norm(state[dyn.OMEGA]) > 0.05
            )
            rest_steps = 0 if moving else rest_steps + 1
            if rest_steps >= rest_needed:
                break
        at_rest = rest_steps >= rest_needed
        final_tilt = math.degrees(quat.tilt_angle(state[dyn.QUAT]))
        return {
            "stands": bool(at_rest and final_tilt <= self.stand_tilt_deg),
            "at_rest": at_rest,
            "final_tilt_deg": final_tilt,
            "max_tilt_deg": max_tilt,
            "settle_s": steps * self.sim_dt,
            "slide_m": float(np.linalg.norm(self.data.qpos[0:2] - start_xy)),
        }

    def step(self, action: np.ndarray):
        obs, reward, terminated, truncated, info = super().step(action)
        if info.get("reason") == "touchdown" and self.settle is not None:
            info["touchdown_ok"] = info["success"]
            info["stands"] = self.settle["stands"]
            info["success"] = info["touchdown_ok"] and info["stands"]
            info["settle"] = dict(self.settle)
        return obs, reward, terminated, truncated, info
