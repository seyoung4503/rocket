"""Coupled error-state EKF (MEKF/ESKF) navigation estimator.

Unlike the cascaded EkfStateEstimator (separate Mahony AHRS + position KF,
which leans on the accelerometer as an "up" reference and is therefore
corrupted by thrust-vector gimballing), this estimator couples position,
velocity, attitude and the IMU biases into ONE 15-state error filter with a
single covariance.  Attitude is then corrected by the *position-fix and
magnetometer residuals* through the covariance cross-terms — the
accelerometer is used only to propagate, never as an attitude reference — so
gimballing no longer drags the attitude estimate off.

Error state (15):  [δp(3), δv(3), δθ(3), δb_g(3), δb_a(3)]
Nominal state:     p, v, quaternion q, gyro bias b_g, accel bias b_a
Convention:        q_true = q_nom ⊗ δq,  R(δθ) ≈ I + [δθ]×
                   (Solà, "Quaternion kinematics for the error-state KF").

Sensors fused: IMU (propagation), position fix (GPS/mocap), barometer,
magnetometer (heading).  The magnetometer is what makes rotation about the
vertical (heading / roll-about-thrust-axis) observable — position alone
cannot see it.  When the reading carries a GPS Doppler velocity
(``SensorReading.gps_vel``) it is fused too, as a direct measurement of v.
"""

from __future__ import annotations

import numpy as np

from .. import dynamics as dyn
from .. import quaternion as quat
from .ekf import _quat_from_two_vectors
from .sensors import SensorReading

_G = 9.80665
_G_VEC = np.array([0.0, 0.0, -_G])  # gravity acceleration, world frame


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
    )


class CoupledEkfStateEstimator:
    """15-state coupled error-state EKF over IMU + GPS + baro + magnetometer."""

    def __init__(
        self,
        mass: float = 2.5,
        # Defaults below are the Optuna-tuned Q/R (.tuning/mekf.db, 2026-06-06,
        # objective = mean + 2*min over moderate/hard/divert/divert_hard).
        # The measurement-noise values are the *filter's belief* (the true
        # sensor noise is 0.10/0.12/0.03); the tune inflated R ~3x (r_scale
        # 2.99) — the filter does better trusting the sensors a bit less.
        gps_noise: float = 0.30,
        baro_noise: float = 0.36,
        mag_noise: float = 0.09,
        # Belief for the GPS Doppler velocity (true sensor noise 0.10 m/s),
        # inflated by the same ~3x as the other measurements.  Only used when
        # the reading carries a velocity.
        gps_vel_noise: float = 0.30,
        mag_ref: tuple = (1.0, 0.0, 0.0),
        sigma_acc: float = 0.679,  # accel process driver (m/s^2)
        sigma_gyro: float = 0.0133,  # gyro process driver (rad/s)
        sigma_bg: float = 0.00408,  # gyro-bias random walk
        sigma_ba: float = 0.179,  # accel-bias random walk
    ):
        self.mass = float(mass)
        self.r_gps = float(gps_noise) ** 2
        self.r_baro = float(baro_noise) ** 2
        self.r_mag = float(mag_noise) ** 2
        self.r_gps_vel = float(gps_vel_noise) ** 2
        self.mag_ref = np.asarray(mag_ref, dtype=float)
        self.mag_ref = self.mag_ref / (np.linalg.norm(self.mag_ref) + 1e-12)
        self.sig_acc = float(sigma_acc)
        self.sig_gyro = float(sigma_gyro)
        self.sig_bg = float(sigma_bg)
        self.sig_ba = float(sigma_ba)

        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        self.P = np.eye(15)
        self._omega = np.zeros(3)
        self._thrust = 0.0
        self._initialized = False

    # -- initialization --------------------------------------------------
    def reset(self, reading: SensorReading) -> np.ndarray:
        f = np.asarray(reading.accel_body, dtype=float)
        if np.linalg.norm(f) > 1e-6:
            self.q = _quat_from_two_vectors(f, np.array([0.0, 0.0, 1.0]))
        else:
            self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        self.v = np.zeros(3)
        self.p = (
            np.asarray(reading.gps_pos, dtype=float)
            if reading.gps_pos is not None
            else np.zeros(3)
        )
        if reading.baro_alt is not None:
            self.p[2] = reading.baro_alt
        if reading.gps_vel is not None:
            self.v = np.asarray(reading.gps_vel, dtype=float).copy()
        self.P = np.diag(
            [0.5, 0.5, 0.5,        # pos
             1.0, 1.0, 1.0,        # vel
             0.2, 0.2, 0.4,        # attitude (rad^2; heading least known)
             0.01, 0.01, 0.01,     # gyro bias
             0.1, 0.1, 0.1]        # accel bias
        )
        self._omega = np.zeros(3)
        self._thrust = max(0.0, self.mass * float(f[2]))
        self._initialized = True
        # Let the magnetometer pull heading in on the first reading.
        if reading.mag_body is not None:
            self._update_mag(np.asarray(reading.mag_body, dtype=float))
        return self.state()

    # -- per-step --------------------------------------------------------
    def update(self, reading: SensorReading, dt: float | None = None) -> np.ndarray:
        if not self._initialized:
            return self.reset(reading)
        dt = float(reading.dt if dt is None else dt)
        accel = np.asarray(reading.accel_body, dtype=float)
        gyro = np.asarray(reading.gyro_body, dtype=float)

        # --- Nominal propagation (strapdown) ---
        a_body = accel - self.ba
        w_body = gyro - self.bg
        self._omega = w_body
        R = quat.quat_to_rotmat(self.q)
        a_world = R @ a_body + _G_VEC
        self.p = self.p + self.v * dt + 0.5 * a_world * dt * dt
        self.v = self.v + a_world * dt
        dq = quat.quat_normalize(
            np.array([1.0, 0.5 * w_body[0] * dt, 0.5 * w_body[1] * dt,
                      0.5 * w_body[2] * dt])
        )
        self.q = quat.quat_normalize(quat.quat_mult(self.q, dq))
        self._thrust = max(0.0, self.mass * float(a_body[2]))

        # --- Error-state transition F = I + A·dt ---
        A = np.zeros((15, 15))
        A[0:3, 3:6] = np.eye(3)
        A[3:6, 6:9] = -R @ _skew(a_body)
        A[3:6, 12:15] = -R
        A[6:9, 6:9] = -_skew(w_body)
        A[6:9, 9:12] = -np.eye(3)
        F = np.eye(15) + A * dt

        # Process noise.
        Q = np.zeros(15)
        Q[3:6] = (self.sig_acc ** 2) * dt * dt
        Q[6:9] = (self.sig_gyro ** 2) * dt * dt
        Q[9:12] = (self.sig_bg ** 2) * dt
        Q[12:15] = (self.sig_ba ** 2) * dt
        self.P = F @ self.P @ F.T + np.diag(Q)

        # --- Measurement updates ---
        if reading.gps_pos is not None:
            H = np.zeros((3, 15)); H[:, 0:3] = np.eye(3)
            self._update(H, np.asarray(reading.gps_pos) - self.p, self.r_gps * np.eye(3))
        if reading.gps_vel is not None:
            H = np.zeros((3, 15)); H[:, 3:6] = np.eye(3)
            self._update(H, np.asarray(reading.gps_vel) - self.v, self.r_gps_vel * np.eye(3))
        if reading.baro_alt is not None:
            H = np.zeros((1, 15)); H[0, 2] = 1.0
            self._update(H, np.array([reading.baro_alt - self.p[2]]), np.array([[self.r_baro]]))
        if reading.mag_body is not None:
            self._update_mag(np.asarray(reading.mag_body, dtype=float))

        return self.state()

    def _update_mag(self, mag_meas: np.ndarray) -> None:
        R = quat.quat_to_rotmat(self.q)
        n_body = R.T @ self.mag_ref  # predicted field dir in body
        H = np.zeros((3, 15))
        H[:, 6:9] = _skew(n_body)  # ∂(R^T n)/∂δθ under q_nom ⊗ δq
        self._update(H, mag_meas - n_body, self.r_mag * np.eye(3))

    def _update(self, H: np.ndarray, y: np.ndarray, Rm: np.ndarray) -> None:
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ y
        # Inject error state into the nominal state.
        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        dth = dx[6:9]
        dq = quat.quat_normalize(np.array([1.0, 0.5 * dth[0], 0.5 * dth[1], 0.5 * dth[2]]))
        self.q = quat.quat_normalize(quat.quat_mult(self.q, dq))
        self.bg = self.bg + dx[9:12]
        self.ba = self.ba + dx[12:15]
        self.P = (np.eye(15) - K @ H) @ self.P

    # -- output ----------------------------------------------------------
    def state(self) -> np.ndarray:
        s = np.zeros(dyn.STATE_DIM)
        s[dyn.POS] = self.p
        s[dyn.VEL] = self.v
        s[dyn.QUAT] = quat.quat_normalize(self.q)
        s[dyn.OMEGA] = self._omega
        s[dyn.THRUST] = self._thrust
        return s
