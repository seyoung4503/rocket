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
from rocketsim.navigation.sensors import SensorReading  # noqa: E402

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


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print(f"ok  {name}")
    print("all tests passed")
