"""Sanity checks for the realistic-sensor EKF navigation estimator."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from rocketsim import dynamics as dyn  # noqa: E402
from rocketsim import quaternion as quat  # noqa: E402
from rocketsim.navigation import (  # noqa: E402
    CoupledEkfStateEstimator,
    EkfStateEstimator,
)
from rocketsim.navigation.sensors import (  # noqa: E402
    ImuGpsBaroConfig,
    RealisticSensorSuite,
    SensorReading,
)

_G = 9.80665


def _att_err_deg(qt, qe):
    qc = np.array([qt[0], -qt[1], -qt[2], -qt[3]])
    qr = quat.quat_mult(qc, qe)
    return np.degrees(2 * np.arccos(min(1.0, abs(qr[0]))))


def _static_reading(qt, gps=None, baro=None, dt=0.02):
    """Accelerometer reading of a vehicle at rest with attitude qt."""
    accel = quat.quat_to_rotmat(qt).T @ np.array([0.0, 0.0, _G])
    return SensorReading(
        accel_body=accel, gyro_body=np.zeros(3), gps_pos=gps, baro_alt=baro, dt=dt
    )


def test_ekf_initial_alignment_levels_to_truth():
    """Reset from a single static accelerometer reading recovers tilt."""
    ang = np.radians(15.0)
    qt = quat.quat_normalize(np.array([np.cos(ang / 2), np.sin(ang / 2), 0.0, 0.0]))
    ekf = EkfStateEstimator(mass=2.5)
    ekf.reset(_static_reading(qt, gps=np.zeros(3), baro=0.0))
    assert _att_err_deg(qt, ekf.state()[dyn.QUAT]) < 1.0


def test_ekf_static_attitude_stays_locked():
    """A stationary tilted vehicle keeps a small attitude error over time."""
    ang = np.radians(10.0)
    qt = quat.quat_normalize(np.array([np.cos(ang / 2), 0.0, np.sin(ang / 2), 0.0]))
    ekf = EkfStateEstimator(mass=2.5)
    ekf.reset(_static_reading(qt, gps=np.zeros(3), baro=0.0))
    for _ in range(200):
        ekf.update(_static_reading(qt))
    assert _att_err_deg(qt, ekf.state()[dyn.QUAT]) < 2.0


def test_ekf_position_update_pulls_toward_fix():
    """A position fix offset from the estimate moves the estimate toward it."""
    ekf = EkfStateEstimator(mass=2.5)
    ekf.reset(_static_reading(np.array([1.0, 0.0, 0.0, 0.0]), gps=np.zeros(3), baro=0.0))
    target = np.array([2.0, -1.0, 5.0])
    for _ in range(50):
        ekf.update(_static_reading(np.array([1.0, 0.0, 0.0, 0.0]), gps=target, baro=target[2]))
    assert np.linalg.norm(ekf.state()[dyn.POS] - target) < 0.5


def test_ekf_outputs_full_state_vector():
    """The estimate is a valid 14-state vector with a unit quaternion."""
    ekf = EkfStateEstimator(mass=2.5)
    s = ekf.reset(_static_reading(np.array([1.0, 0.0, 0.0, 0.0]), gps=np.zeros(3), baro=0.0))
    assert s.shape == (dyn.STATE_DIM,)
    assert abs(np.linalg.norm(s[dyn.QUAT]) - 1.0) < 1e-6


def _mekf_reading(qt, gps=None, baro=None, dt=0.02, mag_ref=(1.0, 0.0, 0.0)):
    R = quat.quat_to_rotmat(qt)
    accel = R.T @ np.array([0.0, 0.0, _G])
    mag = R.T @ np.array(mag_ref)
    return SensorReading(
        accel_body=accel, gyro_body=np.zeros(3), gps_pos=gps, baro_alt=baro,
        dt=dt, mag_body=mag,
    )


def test_coupled_ekf_initial_alignment():
    ang = np.radians(12.0)
    qt = quat.quat_normalize(np.array([np.cos(ang / 2), np.sin(ang / 2), 0.0, 0.0]))
    ekf = CoupledEkfStateEstimator(mass=2.5)
    ekf.reset(_mekf_reading(qt, gps=np.zeros(3), baro=0.0))
    assert _att_err_deg(qt, ekf.state()[dyn.QUAT]) < 2.0


def test_coupled_ekf_magnetometer_fixes_heading():
    """A pure-yaw attitude (invisible to the accelerometer) is recovered by
    the magnetometer over a few static updates."""
    yaw = np.radians(40.0)
    qt = quat.quat_normalize(np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]))
    ekf = CoupledEkfStateEstimator(mass=2.5)
    ekf.reset(_mekf_reading(qt, gps=np.zeros(3), baro=0.0))
    for _ in range(100):
        ekf.update(_mekf_reading(qt))
    assert _att_err_deg(qt, ekf.state()[dyn.QUAT]) < 5.0


def test_coupled_ekf_outputs_full_state_vector():
    ekf = CoupledEkfStateEstimator(mass=2.5)
    s = ekf.reset(_mekf_reading(np.array([1.0, 0.0, 0.0, 0.0]), gps=np.zeros(3), baro=0.0))
    assert s.shape == (dyn.STATE_DIM,)
    assert abs(np.linalg.norm(s[dyn.QUAT]) - 1.0) < 1e-6


def _suite_readings(gps_velocity, seed=3, steps=60, dt=0.02):
    """Run the sensor suite on a fixed trajectory; return the readings plus one
    draw from the episode generator taken afterwards (its stream position)."""
    rng = np.random.default_rng(seed)
    suite = RealisticSensorSuite(ImuGpsBaroConfig(gps_velocity=gps_velocity))
    suite.reset(rng)
    vel = np.array([0.4, -0.2, -1.0])
    out = []
    for k in range(steps):
        t = k * dt
        out.append(
            suite.sample(
                t, np.array([0.0, 0.0, _G]), np.zeros(3), vel * t, dt, rng,
                mag_body_true=np.array([1.0, 0.0, 0.0]), vel_true=vel,
            )
        )
    return out, vel, rng.normal()


def test_gps_velocity_is_off_by_default_and_comes_with_the_fix():
    off, _, _ = _suite_readings(False)
    assert all(r.gps_vel is None for r in off)
    on, vel, _ = _suite_readings(True)
    for r in on:
        assert (r.gps_vel is None) == (r.gps_pos is None)
    got = np.array([r.gps_vel for r in on if r.gps_vel is not None])
    assert len(got) == 6  # 5 Hz over 1.2 s
    assert np.all(np.abs(got - vel) < 0.5) and np.abs(got - vel).max() > 1e-3


def test_gps_velocity_leaves_the_other_noise_untouched():
    """Same seed -> identical IMU / position / baro / mag noise, and the episode
    generator ends at the same place, with or without the velocity."""
    off, _, tail_off = _suite_readings(False)
    on, _, tail_on = _suite_readings(True)
    assert tail_off == tail_on
    for a, b in zip(off, on):
        assert np.array_equal(a.accel_body, b.accel_body)
        assert np.array_equal(a.gyro_body, b.gyro_body)
        assert np.array_equal(a.mag_body, b.mag_body)
        assert a.baro_alt == b.baro_alt
        assert (a.gps_pos is None) == (b.gps_pos is None)
        if a.gps_pos is not None:
            assert np.array_equal(a.gps_pos, b.gps_pos)


def _coast_velocity_error(with_velocity, seed=0, steps=150, dt=0.02):
    """Level vehicle drifting at constant velocity with a biased accelerometer;
    return the velocity error of the estimate at the end."""
    rng = np.random.default_rng(seed)
    q = np.array([1.0, 0.0, 0.0, 0.0])
    vel = np.array([0.5, -0.3, 0.0])
    bias = np.array([0.15, -0.15, 0.0])
    ekf = CoupledEkfStateEstimator(mass=2.5)

    def reading(k):
        fix = k % 10 == 0  # 5 Hz
        pos = vel * (k * dt)
        return SensorReading(
            accel_body=np.array([0.0, 0.0, _G]) + bias + rng.normal(0.0, 0.25, 3),
            gyro_body=rng.normal(0.0, 0.02, 3),
            gps_pos=pos + rng.normal(0.0, 0.10, 3) if fix else None,
            baro_alt=None, dt=dt, mag_body=np.array([1.0, 0.0, 0.0]),
            gps_vel=(vel + rng.normal(0.0, 0.10, 3)) if (fix and with_velocity) else None,
        )

    ekf.reset(reading(0))
    for k in range(1, steps):
        ekf.update(reading(k))
    return float(np.linalg.norm(ekf.state()[dyn.VEL] - vel))


def test_coupled_ekf_velocity_fix_tightens_velocity():
    """Fusing the GPS velocity gives a smaller velocity error than position
    fixes alone (averaged over seeds)."""
    without = np.mean([_coast_velocity_error(False, seed=s) for s in range(8)])
    with_v = np.mean([_coast_velocity_error(True, seed=s) for s in range(8)])
    assert with_v < 0.15
    assert with_v < 0.7 * without


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print(f"ok  {name}")
    print("all tests passed")
