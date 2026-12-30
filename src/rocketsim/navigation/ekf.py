"""EKF state estimator over a realistic IMU + position-fix + baro suite.

This is the "proper" Navigation layer the project was missing: instead of
low-pass filtering a full-state measurement (which assumes velocity and
attitude are directly sensed), it reconstructs the full 14-state estimate
from what a real flight computer actually has — an IMU plus an intermittent
position fix and a barometer.

Architecture (cascaded, as in real drone firmware — AHRS feeds the position
filter rather than one monolithic 16-state MEKF):

  1. Attitude AHRS (Mahony complementary): integrate the bias-corrected gyro,
     correct drift toward the accelerometer's "up" reference, and estimate the
     gyro bias.  Outputs quaternion + bias-corrected body rate.
  2. Position/velocity KF (6 states [pos, vel]): predict with the world-frame
     acceleration (accelerometer rotated by the AHRS attitude, minus gravity),
     correct with the position fix and barometer.
  3. Thrust: estimated from the body-z specific force × mass (the controller
     only uses it as a hover feed-forward, so a coarse estimate suffices).

Consumes ``SensorReading`` bundles (see navigation/sensors.py).  Outputs the
same flat 14-state vector the controllers already expect, so it is a drop-in
replacement for LowPassStateEstimator on the realistic-sensor path.

Simplifications (v1, documented for honesty):
  * IMU sampled at the control rate (not the finer sim rate).
  * Accelerometer bias is not explicitly estimated — the position fix corrects
    the resulting velocity drift instead.
  * Mahony leveling trusts the accelerometer as "up", which is only exact at
    low specific-force-vs-gravity mismatch; a low correction gain limits the
    error during thrust transients.
"""

from __future__ import annotations

import numpy as np

from .. import dynamics as dyn
from .. import quaternion as quat
from .sensors import SensorReading

_G = 9.80665
_GRAVITY_UP = np.array([0.0, 0.0, _G])  # specific force at hover, world frame


def _quat_from_two_vectors(v_from: np.ndarray, v_to: np.ndarray) -> np.ndarray:
    """Shortest-arc quaternion rotating v_from onto v_to (both 3-vectors)."""
    a = v_from / (np.linalg.norm(v_from) + 1e-12)
    b = v_to / (np.linalg.norm(v_to) + 1e-12)
    d = float(np.dot(a, b))
    if d > 0.999999:
        return np.array([1.0, 0.0, 0.0, 0.0])
    if d < -0.999999:
        # 180°: pick any orthogonal axis.
        axis = np.cross(a, np.array([1.0, 0.0, 0.0]))
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, np.array([0.0, 1.0, 0.0]))
        axis = axis / np.linalg.norm(axis)
        return quat.quat_normalize(np.array([0.0, *axis]))
    axis = np.cross(a, b)
    w = 1.0 + d
    return quat.quat_normalize(np.array([w, axis[0], axis[1], axis[2]]))


class EkfStateEstimator:
    """Cascaded AHRS + position/velocity KF over the realistic sensor suite.

    Parameters
    ----------
    mass : float
        Vehicle mass, for the body-z thrust estimate.
    mahony_kp, mahony_ki : float
        Accelerometer-leveling proportional gain and gyro-bias integral gain.
    gps_noise, baro_noise : float
        Measurement std (m) for the KF updates; should match the sensor suite.
    accel_noise : float
        Process-noise driver for the [pos,vel] KF (m/s^2).
    """

    def __init__(
        self,
        mass: float = 2.5,
        mahony_kp: float = 0.1,
        mahony_ki: float = 0.03,
        gps_noise: float = 0.10,
        baro_noise: float = 0.12,
        accel_noise: float = 0.25,
    ):
        self.mass = float(mass)
        self.mahony_kp = float(mahony_kp)
        self.mahony_ki = float(mahony_ki)
        self.r_gps = float(gps_noise) ** 2
        self.r_baro = float(baro_noise) ** 2
        self.accel_var = float(accel_noise) ** 2

        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.gyro_bias = np.zeros(3)
        self.pv = np.zeros(6)  # [pos(3), vel(3)]
        self.P = np.eye(6)
        self._omega = np.zeros(3)
        self._thrust = 0.0
        self._initialized = False

    # -- initialization --------------------------------------------------
    def reset(self, reading: SensorReading) -> np.ndarray:
        # Attitude from accelerometer leveling: the specific force points along
        # world-up at hover, so rotate body-up onto the measured direction.
        f = np.asarray(reading.accel_body, dtype=float)
        if np.linalg.norm(f) > 1e-6:
            # The accelerometer's "up" direction in body is f/|f|.  The world
            # frame requires R(q)·(that) = world-up, so q rotates the measured
            # up direction onto +z (shortest arc -> zero yaw).
            self.q = _quat_from_two_vectors(f, np.array([0.0, 0.0, 1.0]))
        else:
            self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.gyro_bias = np.zeros(3)
        pos0 = (
            np.asarray(reading.gps_pos, dtype=float)
            if reading.gps_pos is not None
            else np.zeros(3)
        )
        if reading.baro_alt is not None:
            pos0[2] = reading.baro_alt
        self.pv = np.concatenate([pos0, np.zeros(3)])
        self.P = np.diag([0.5, 0.5, 0.5, 1.0, 1.0, 1.0])
        self._omega = np.zeros(3)
        self._thrust = max(0.0, self.mass * float(f[2]))
        self._initialized = True
        return self.state()

    # -- per-step update -------------------------------------------------
    def update(self, reading: SensorReading, dt: float | None = None) -> np.ndarray:
        if not self._initialized:
            return self.reset(reading)
        dt = float(reading.dt if dt is None else dt)
        accel = np.asarray(reading.accel_body, dtype=float)
        gyro = np.asarray(reading.gyro_body, dtype=float)

        # --- 1. Attitude AHRS (Mahony) ---
        R = quat.quat_to_rotmat(self.q)  # body -> world
        # Expected specific-force ("up") direction in the body frame.
        up_body_expected = R.T @ np.array([0.0, 0.0, 1.0])
        fmag = np.linalg.norm(accel)
        omega_corr = np.zeros(3)
        if fmag > 1e-6:
            up_body_meas = accel / fmag
            err = np.cross(up_body_meas, up_body_expected)  # body frame
            # Trust the accelerometer as "up" only when its magnitude is near
            # g.  During thrust transients / gimballing the specific force
            # tilts and would otherwise drag the attitude off — so the gyro
            # carries the short-term attitude and the accel only corrects slow
            # drift, gated by how close |f| is to gravity.
            trust = np.exp(-((fmag - _G) / (0.8 * _G)) ** 2)
            omega_corr = self.mahony_kp * trust * err
            self.gyro_bias = self.gyro_bias - self.mahony_ki * trust * err * dt
        omega = gyro - self.gyro_bias
        self._omega = omega
        omega_used = omega + omega_corr
        # Integrate quaternion (body rate).
        qdot = quat.quat_derivative(self.q, omega_used)
        self.q = quat.quat_normalize(self.q + qdot * dt)

        # --- 2. Position/velocity KF ---
        R = quat.quat_to_rotmat(self.q)
        a_world = R @ accel - _GRAVITY_UP  # remove gravity from specific force
        # Predict.
        F = np.eye(6)
        F[0:3, 3:6] = np.eye(3) * dt
        self.pv = F @ self.pv
        self.pv[0:3] += 0.5 * a_world * dt * dt
        self.pv[3:6] += a_world * dt
        # Process noise from accel uncertainty (white-accel kinematic model).
        q_acc = self.accel_var
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Qp = np.zeros((6, 6))
        Qp[0:3, 0:3] = np.eye(3) * (dt4 / 4.0) * q_acc
        Qp[0:3, 3:6] = np.eye(3) * (dt3 / 2.0) * q_acc
        Qp[3:6, 0:3] = np.eye(3) * (dt3 / 2.0) * q_acc
        Qp[3:6, 3:6] = np.eye(3) * dt2 * q_acc
        self.P = F @ self.P @ F.T + Qp

        # Update — position fix (GPS / mocap).
        if reading.gps_pos is not None:
            self._kf_update(np.arange(3), np.asarray(reading.gps_pos), self.r_gps)
        # Update — barometer (altitude only).
        if reading.baro_alt is not None:
            self._kf_update(np.array([2]), np.array([reading.baro_alt]), self.r_baro)

        # --- 3. Thrust estimate from body-z specific force ---
        self._thrust = max(0.0, self.mass * float(accel[2]))
        return self.state()

    def _kf_update(self, idx: np.ndarray, z: np.ndarray, r: float) -> None:
        """Standard linear KF correction on position components ``idx``."""
        H = np.zeros((len(idx), 6))
        for i, j in enumerate(idx):
            H[i, j] = 1.0
        Rm = np.eye(len(idx)) * r
        y = z - H @ self.pv
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        self.pv = self.pv + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P

    # -- output ----------------------------------------------------------
    def state(self) -> np.ndarray:
        s = np.zeros(dyn.STATE_DIM)
        s[dyn.POS] = self.pv[0:3]
        s[dyn.VEL] = self.pv[3:6]
        s[dyn.QUAT] = quat.quat_normalize(self.q)
        s[dyn.OMEGA] = self._omega
        s[dyn.THRUST] = self._thrust
        return s
