"""Canted RCS fan-array wrapper.

Sits in front of any controller and adds the three jobs the side-mounted
canted fan ring can do, on top of the inner controller's throttle/gimbal:

  1. **Roll** (rcs_mz) — a body-z PID, same regulator as RollPIDWrapper but
     emitting a physical torque instead of a normalized vane deflection.
     Unlike the vane, this authority does NOT vanish at low throttle.
  2. **Direct lateral translation** (rcs_fx, rcs_fy) — a horizontal
     position/velocity PD that pushes the vehicle toward the pad *without
     tilting*.  This is the high-value channel: the gimbal can only move
     sideways by first pitching over, which is slow exactly when a divert
     demands a large late lateral move.  The fan ring gives an immediate
     lateral force while the body stays upright.
  3. **Pitch/yaw assist** (rcs_mx, rcs_my) — OPTIONAL (gain defaults to 0).
     The gimbal already owns pitch/yaw with far more authority, so this is
     only a marginal low-throttle / saturation aid.  Left off by default so
     its effect can be isolated and measured before being trusted.

The desired lateral force is computed in the world frame (regulate
position/velocity to the pad at the origin) and rotated into the body
frame, because the simulator applies rcs_fx/fy along the body axes.

Use case::

    from rocketsim.controllers import LandingActuatorAwareWaypointPID, RcsWrapper
    base = LandingActuatorAwareWaypointPID(vehicle, env.world)
    ctrl = RcsWrapper(base, vehicle, env.world)

When the vehicle has no RCS array (Vehicle.rcs_B is None) the extra Command
channels are ignored by the simulator, so the wrapper is safe to leave on.
"""

from __future__ import annotations

import numpy as np

from .. import dynamics as dyn
from .. import quaternion as quat
from ..dynamics import Command
from ..vehicle import Environment, Vehicle


class RcsWrapper:
    """Wrap a controller and inject the RCS fan-array wrench on its output.

    Parameters
    ----------
    inner : callable
        Existing controller; called as ``inner(t, state) -> Command``.
    vehicle, env : Vehicle, Environment
        Used only for default gain sizing / API symmetry.
    kp_roll, kd_roll, ki_roll : float
        Roll PID gains (N·m per rad, per rad/s, per rad·s).  Output is
        clamped to ``roll_torque_clamp`` (N·m).
    kp_pos, kd_pos : float
        Lateral PD gains: N per m of pad offset, N per m/s of horizontal
        speed.  The desired world force is clamped to ``force_clamp`` (N).
    kp_att, kd_att : float
        OPTIONAL pitch/yaw-assist gains (N·m per rad, per rad/s).  Default
        0 — the gimbal already handles attitude; enable to study the
        low-throttle assist.  Clamped to ``att_torque_clamp`` (N·m).
    target_roll : float
        Desired body-z heading (rad), default 0 (pad-aligned).
    integral_clamp : float
        Anti-windup limit on the roll integral term (rad·s).
    """

    def __init__(
        self,
        inner,
        vehicle: Vehicle,
        env: Environment,
        kp_roll: float = 6.0,
        kd_roll: float = 1.0,
        ki_roll: float = 2.0,
        roll_torque_clamp: float = 1.3,
        kp_pos: float = 0.6,
        kd_pos: float = 1.6,
        force_clamp: float = 6.0,
        kp_att: float = 0.0,
        kd_att: float = 0.0,
        att_torque_clamp: float = 0.4,
        target_roll: float = 0.0,
        integral_clamp: float = 0.5,
    ):
        self.inner = inner
        self.vehicle = vehicle
        self.env = env
        self.kp_roll = float(kp_roll)
        self.kd_roll = float(kd_roll)
        self.ki_roll = float(ki_roll)
        self.roll_torque_clamp = float(roll_torque_clamp)
        self.kp_pos = float(kp_pos)
        self.kd_pos = float(kd_pos)
        self.force_clamp = float(force_clamp)
        self.kp_att = float(kp_att)
        self.kd_att = float(kd_att)
        self.att_torque_clamp = float(att_torque_clamp)
        self.target_roll = float(target_roll)
        self.integral_clamp = float(integral_clamp)
        self._roll_int = 0.0
        self._last_t = 0.0

    def reset(self) -> None:
        self._roll_int = 0.0
        self._last_t = 0.0

    def __call__(self, t: float, state: np.ndarray) -> Command:
        cmd = self.inner(t, state)

        q = state[dyn.QUAT]
        omega = state[dyn.OMEGA]
        pos = state[dyn.POS]
        vel = state[dyn.VEL]

        # --- Roll PID -> rcs_mz (N·m) ---
        # Angle about the body z-axis (the long axis), not an Euler angle:
        # quat_to_euler()[0] is the tilt about x, which is not what a
        # body-z torque controls.
        roll = quat.twist_about_z(q)
        roll_err = quat.wrap_pi(self.target_roll - roll)
        omega_z = float(omega[2])
        dt = max(t - self._last_t, 0.0)
        self._last_t = t
        self._roll_int = float(
            np.clip(
                self._roll_int + roll_err * dt,
                -self.integral_clamp,
                self.integral_clamp,
            )
        )
        rcs_mz = float(
            np.clip(
                self.kp_roll * roll_err
                - self.kd_roll * omega_z
                + self.ki_roll * self._roll_int,
                -self.roll_torque_clamp,
                self.roll_torque_clamp,
            )
        )

        # --- Lateral PD -> rcs_fx, rcs_fy (N, body frame) ---
        # Regulate horizontal position + velocity to the pad (origin) in
        # the world frame, then rotate into the body frame the fans push
        # along.  Vertical component is dropped (main EDF owns it).
        f_world = np.array(
            [
                -self.kp_pos * pos[0] - self.kd_pos * vel[0],
                -self.kp_pos * pos[1] - self.kd_pos * vel[1],
                0.0,
            ]
        )
        horiz = np.linalg.norm(f_world[:2])
        if horiz > self.force_clamp:
            f_world[:2] *= self.force_clamp / horiz
        f_body = quat.quat_to_rotmat(q).T @ f_world  # world -> body

        # --- Optional pitch/yaw assist -> rcs_mx, rcs_my (N·m) ---
        rcs_mx = rcs_my = 0.0
        if self.kp_att != 0.0 or self.kd_att != 0.0:
            # Body-x/y tilt of the body-z axis away from world-up, used as a
            # small-angle attitude error; damp with the body x/y gyro rates.
            body_z_world = quat.quat_rotate(q, np.array([0.0, 0.0, 1.0]))
            # Tilt error expressed in the body frame (x,y components).
            tilt_world = np.array([body_z_world[0], body_z_world[1], 0.0])
            tilt_body = quat.quat_to_rotmat(q).T @ tilt_world
            rcs_mx = float(
                np.clip(
                    -self.kp_att * tilt_body[1] - self.kd_att * float(omega[0]),
                    -self.att_torque_clamp,
                    self.att_torque_clamp,
                )
            )
            rcs_my = float(
                np.clip(
                    self.kp_att * tilt_body[0] - self.kd_att * float(omega[1]),
                    -self.att_torque_clamp,
                    self.att_torque_clamp,
                )
            )

        return Command(
            throttle=cmd.throttle,
            gimbal_x=cmd.gimbal_x,
            gimbal_y=cmd.gimbal_y,
            roll_cmd=cmd.roll_cmd,  # harmless if a vane is also present
            rcs_fx=float(f_body[0]),
            rcs_fy=float(f_body[1]),
            rcs_mz=rcs_mz,
            rcs_mx=rcs_mx,
            rcs_my=rcs_my,
        )
