"""Simple sensor models for GNC experiments.

The landing env already has a noisy measurement path. This module makes that
idea reusable outside the env, so controller/evaluator code can distinguish
true state, raw measurement and estimated state explicitly.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .. import dynamics as dyn
from .. import quaternion as quat


@dataclass
class SensorNoise:
    """Measurement standard deviations used by the simple sensor model."""

    pos: float = 0.05
    vel: float = 0.20
    omega: float = 0.08
    attitude_deg: float = 1.5
    scale: float = 1.0


class SensorModel:
    """Noisy full-state measurement model.

    This intentionally mirrors ``LandingEnv._measure``. It is not a real IMU
    mechanization yet; it is a small transition step that lets us test whether
    a controller improves when it consumes an estimated state instead of raw
    noisy measurements.
    """

    def __init__(self, noise: SensorNoise | None = None):
        self.noise = noise or SensorNoise()

    def measure(self, true_state: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        s = np.asarray(true_state, dtype=float).copy()
        k = self.noise.scale
        if k <= 0.0:
            return s

        s[dyn.POS] += rng.normal(0.0, self.noise.pos * k, 3)
        s[dyn.VEL] += rng.normal(0.0, self.noise.vel * k, 3)
        s[dyn.OMEGA] += rng.normal(0.0, self.noise.omega * k, 3)

        a = rng.normal(0.0, np.deg2rad(self.noise.attitude_deg) * k, 3)
        dq = quat.quat_normalize(np.array([1.0, a[0] / 2, a[1] / 2, a[2] / 2]))
        s[dyn.QUAT] = quat.quat_normalize(quat.quat_mult(s[dyn.QUAT], dq))
        return s


# ---------------------------------------------------------------------------
# Realistic sensor suite — IMU + intermittent position fix + barometer.
#
# Unlike SensorModel above (which measures the FULL state directly), this
# models what a real flight computer actually has:
#   * IMU at the control rate: body-frame specific force (accelerometer) and
#     angular rate (gyro), each with a per-episode constant bias plus a slow
#     random walk plus white noise.  Velocity and attitude are NOT measured —
#     they must be reconstructed by the estimator (the whole point of the EKF).
#   * A position fix (GPS / motion-capture / vision) at a low rate.
#   * A barometer / range finder giving altitude at a moderate rate.
#   * Optionally (``gps_velocity``) the velocity the GPS receiver reports with
#     each fix.  A receiver derives it from the Doppler shift of the carrier,
#     independently of the position solution, so it is a direct velocity
#     measurement and needs no extra part on the vehicle.
# ---------------------------------------------------------------------------


@dataclass
class ImuGpsBaroConfig:
    accel_noise: float = 0.25  # m/s^2, white noise std on specific force
    gyro_noise: float = 0.02  # rad/s, white noise std on angular rate
    accel_bias_std: float = 0.15  # m/s^2, per-episode constant accel bias
    gyro_bias_std: float = 0.015  # rad/s, per-episode constant gyro bias
    accel_bias_walk: float = 0.02  # m/s^2 per sqrt(s) bias random walk
    gyro_bias_walk: float = 0.002  # rad/s per sqrt(s)
    gps_noise: float = 0.10  # m, position-fix std (per axis)
    gps_hz: float = 5.0  # position-fix rate
    # GPS Doppler velocity, delivered with each position fix.  Off by default
    # so the position-only suite (2026-06 results) is unchanged.
    gps_velocity: bool = False
    gps_vel_noise: float = 0.10  # m/s, velocity std (per axis)
    baro_noise: float = 0.12  # m, altitude std
    baro_hz: float = 10.0  # altitude rate
    mag_noise: float = 0.03  # unit-vector std on the magnetometer reading
    # World-frame reference field direction the magnetometer points at
    # ("north", with a bit of dip), used to observe heading.
    mag_ref: tuple = (1.0, 0.0, 0.0)


@dataclass
class SensorReading:
    """One control-step bundle of what the flight computer can observe."""

    accel_body: np.ndarray  # (3,) specific force, body frame (m/s^2)
    gyro_body: np.ndarray  # (3,) angular rate, body frame (rad/s)
    gps_pos: np.ndarray | None  # (3,) world position fix, or None this step
    baro_alt: float | None  # altitude, or None this step
    dt: float
    mag_body: np.ndarray | None = None  # (3,) unit mag-field dir in body
    gps_vel: np.ndarray | None = None  # (3,) world velocity with the fix, or None


class RealisticSensorSuite:
    """Turn the true state + true world acceleration into realistic readings.

    The env feeds the *clean* specific force / angular rate / position each
    control step (the accelerometer specific force is obtained from the
    velocity finite-difference + gravity, so no force-model duplication).
    This class adds bias + noise and gates the GPS / baro by their rates.
    """

    def __init__(self, config: ImuGpsBaroConfig | None = None):
        self.config = config or ImuGpsBaroConfig()
        self.accel_bias = np.zeros(3)
        self.gyro_bias = np.zeros(3)
        self._last_gps_t = -np.inf
        self._last_baro_t = -np.inf
        self._vel_rng: np.random.Generator | None = None

    def reset(self, rng: np.random.Generator) -> None:
        c = self.config
        self.accel_bias = rng.normal(0.0, c.accel_bias_std, 3)
        self.gyro_bias = rng.normal(0.0, c.gyro_bias_std, 3)
        self._last_gps_t = -np.inf
        self._last_baro_t = -np.inf
        # The velocity noise comes from its own stream, spawned off the episode
        # generator without drawing from it.  Wind, IMU, position-fix, baro and
        # magnetometer noise therefore stay identical for a given seed whether
        # or not the velocity measurement is on (paired comparisons).
        self._vel_rng = rng.spawn(1)[0] if c.gps_velocity else None

    def sample(
        self,
        t: float,
        accel_body_true: np.ndarray,
        gyro_body_true: np.ndarray,
        pos_true: np.ndarray,
        dt: float,
        rng: np.random.Generator,
        mag_body_true: np.ndarray | None = None,
        vel_true: np.ndarray | None = None,
    ) -> SensorReading:
        c = self.config
        # Bias random walk (per sqrt(dt)).
        sdt = np.sqrt(max(dt, 1e-6))
        self.accel_bias = self.accel_bias + rng.normal(0.0, c.accel_bias_walk * sdt, 3)
        self.gyro_bias = self.gyro_bias + rng.normal(0.0, c.gyro_bias_walk * sdt, 3)

        accel = (
            np.asarray(accel_body_true, dtype=float)
            + self.accel_bias
            + rng.normal(0.0, c.accel_noise, 3)
        )
        gyro = (
            np.asarray(gyro_body_true, dtype=float)
            + self.gyro_bias
            + rng.normal(0.0, c.gyro_noise, 3)
        )

        gps_pos = None
        gps_vel = None
        if t - self._last_gps_t >= 1.0 / c.gps_hz - 1e-9:
            self._last_gps_t = t
            gps_pos = np.asarray(pos_true, dtype=float) + rng.normal(
                0.0, c.gps_noise, 3
            )
            if c.gps_velocity:
                if vel_true is None or self._vel_rng is None:
                    raise ValueError(
                        "gps_velocity is on: call reset() first and pass vel_true"
                    )
                gps_vel = np.asarray(vel_true, dtype=float) + self._vel_rng.normal(
                    0.0, c.gps_vel_noise, 3
                )

        baro_alt = None
        if t - self._last_baro_t >= 1.0 / c.baro_hz - 1e-9:
            self._last_baro_t = t
            baro_alt = float(pos_true[2] + rng.normal(0.0, c.baro_noise))

        mag = None
        if mag_body_true is not None:
            m = np.asarray(mag_body_true, dtype=float)
            m = m + rng.normal(0.0, c.mag_noise, 3)
            mag = m / (np.linalg.norm(m) + 1e-12)

        return SensorReading(
            accel_body=accel, gyro_body=gyro, gps_pos=gps_pos,
            baro_alt=baro_alt, dt=dt, mag_body=mag, gps_vel=gps_vel,
        )
