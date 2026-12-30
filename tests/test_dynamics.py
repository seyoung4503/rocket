"""Sanity checks for the 6-DOF dynamics."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from rocketsim import dynamics as dyn  # noqa: E402
from rocketsim import quaternion as quat  # noqa: E402
from rocketsim.vehicle import (  # noqa: E402
    Environment,
    Vehicle,
    edf_testbed,
    make_canted_quad,
)


def _rcs_vehicle(fan_max: float = 3.0) -> Vehicle:
    """edf testbed fitted with the default canted RCS quad."""
    pos, dirs = make_canted_quad()
    v = edf_testbed()
    v.rcs_fan_positions = pos
    v.rcs_fan_dirs = dirs
    v.rcs_fan_max = fan_max
    v._build_rcs_allocation()
    return v


def _rcs_cmd(throttle=0.0, rcs_fx=0.0, rcs_fy=0.0, rcs_mz=0.0,
             rcs_mx=0.0, rcs_my=0.0):
    return np.array([throttle, 0.0, 0.0, 0.0, rcs_fx, rcs_fy,
                     rcs_mz, rcs_mx, rcs_my])


def test_quaternion_rotation_identity():
    v = np.array([1.0, 2.0, 3.0])
    out = quat.quat_rotate(np.array([1.0, 0, 0, 0]), v)
    assert np.allclose(out, v)


def test_freefall_no_thrust():
    v, env = edf_testbed(), Environment()
    s = dyn.initial_state(position=(0, 0, 100))
    cmd = np.array([0.0, 0.0, 0.0])
    for _ in range(500):  # 1 s at dt=0.002
        s = dyn.rk4_step(s, cmd, 0.002, v, env)
    # z ≈ 100 - 0.5 g t^2 ; vz ≈ -g t
    assert s[dyn.VEL][2] < -9.0
    assert s[dyn.POS][2] < 100.0


def test_hover_thrust_zero_net_accel():
    v, env = edf_testbed(), Environment()
    hover_throttle = v.mass * env.gravity / v.max_thrust
    s = dyn.initial_state(thrust=v.mass * env.gravity)  # already spooled up
    cmd = np.array([hover_throttle, 0.0, 0.0])
    d = dyn.state_derivative(s, cmd, v, env)
    assert np.allclose(d[dyn.VEL], 0.0, atol=1e-6)


def test_gimbal_produces_pitch_torque():
    v, env = edf_testbed(), Environment()
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    # positive gimbal_x should give negative torque about body x (per model)
    cmd = np.array([0.5, np.deg2rad(5.0), 0.0])
    d = dyn.state_derivative(s, cmd, v, env)
    ang_accel = d[dyn.OMEGA]
    assert ang_accel[0] < 0.0
    assert abs(ang_accel[1]) < 1e-9
    assert abs(ang_accel[2]) < 1e-9


def test_quaternion_stays_unit():
    v, env = edf_testbed(), Environment()
    s = dyn.initial_state(omega=(0.5, -0.3, 0.2), thrust=20.0)
    cmd = np.array([0.5, 0.05, -0.03])
    for _ in range(1000):
        s = dyn.rk4_step(s, cmd, 0.002, v, env)
    assert abs(np.linalg.norm(s[dyn.QUAT]) - 1.0) < 1e-6


def test_edf_roll_off_means_zero_body_z_torque():
    """Default vehicle has no EDF roll physics; body-z torque is zero
    regardless of gimbal command."""
    v, env = edf_testbed(), Environment()
    assert v.edf_roll_coeff == 0.0
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    hover = v.mass * env.gravity / v.max_thrust
    cmd = np.array([hover, 0.1, 0.05])  # nonzero gimbals
    d = dyn.state_derivative(s, cmd, v, env)
    # OMEGA derivative z component should be zero.
    assert abs(d[dyn.OMEGA][2]) < 1e-9


def test_edf_roll_on_produces_reaction_torque():
    """With edf_roll_coeff > 0 the body experiences a roll torque
    proportional to thrust, even with zero gimbal."""
    v, env = edf_testbed(), Environment()
    v.edf_roll_coeff = 0.012
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    hover = v.mass * env.gravity / v.max_thrust
    cmd = np.array([hover, 0.0, 0.0])
    d = dyn.state_derivative(s, cmd, v, env)
    # Expected body-z angular acceleration: -roll_coeff * thrust / I_zz.
    expected = -0.012 * v.mass * env.gravity / v.inertia[2, 2]
    assert np.isclose(d[dyn.OMEGA][2], expected, rtol=1e-6)


def test_edf_fan_gyro_couples_yaw_and_pitch():
    """With fan_inertia and fan_omega_max set, a pitch rate couples
    into a yaw torque (gyroscopic precession)."""
    v, env = edf_testbed(), Environment()
    v.edf_fan_inertia = 1e-4
    v.edf_fan_omega_max = 4000.0
    # Start with a pitch rate (about body x) and zero everything else.
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    s[dyn.OMEGA] = np.array([0.5, 0.0, 0.0])  # rad/s about body x
    hover = v.mass * env.gravity / v.max_thrust
    cmd = np.array([hover, 0.0, 0.0])
    d = dyn.state_derivative(s, cmd, v, env)
    # tau_gyro = -omega × H = -(omega_x, 0, 0) × (0, 0, H_z) = (0, omega_x*H_z, 0)
    # So omega_y dot is positive when omega_x is positive and H_z > 0.
    assert d[dyn.OMEGA][1] > 0.0


def test_edf_vane_roll_torque_proportional_to_thrust_and_cmd():
    """With edf_vane_torque_max>0 and a roll_cmd in the 4th cmd slot,
    the body-z torque equals roll_cmd * vane_max * (thrust / Tmax)."""
    v, env = edf_testbed(), Environment()
    v.edf_vane_torque_max = 0.5  # N·m at full thrust
    s = dyn.initial_state(thrust=v.mass * env.gravity)  # hover thrust
    hover = v.mass * env.gravity / v.max_thrust
    # Positive roll command at hover thrust.
    cmd4 = np.array([hover, 0.0, 0.0, 0.6])  # 4-element: include roll_cmd
    d = dyn.state_derivative(s, cmd4, v, env)
    expected_tau = 0.6 * 0.5 * (s[dyn.THRUST] / v.max_thrust)
    expected_alpha = expected_tau / v.inertia[2, 2]
    assert np.isclose(d[dyn.OMEGA][2], expected_alpha, rtol=1e-6)


def test_edf_vane_backward_compatible_with_3element_cmd():
    """When the caller still uses a 3-element command array (no
    roll_cmd), the vane code path stays a no-op even if
    edf_vane_torque_max is set."""
    v, env = edf_testbed(), Environment()
    v.edf_vane_torque_max = 0.5
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    hover = v.mass * env.gravity / v.max_thrust
    cmd3 = np.array([hover, 0.0, 0.0])  # legacy 3-element
    d = dyn.state_derivative(s, cmd3, v, env)
    assert abs(d[dyn.OMEGA][2]) < 1e-9


def test_edf_vane_cancels_edf_roll_reaction_at_hover():
    """The whole point of the vane: when paired with edf_roll_coeff
    and a roll_cmd chosen to exactly counter the reaction torque,
    the net body-z torque cancels and omega_z stays still."""
    v, env = edf_testbed(), Environment()
    v.edf_roll_coeff = 0.012      # reaction torque
    v.edf_vane_torque_max = 0.5    # vane authority
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    hover = v.mass * env.gravity / v.max_thrust
    # Required roll_cmd to cancel:
    #   -roll_coeff * thrust + roll_cmd * vane_max * (thrust/Tmax) = 0
    #   roll_cmd = roll_coeff * Tmax / vane_max
    roll_cmd = v.edf_roll_coeff * v.max_thrust / v.edf_vane_torque_max
    cmd4 = np.array([hover, 0.0, 0.0, roll_cmd])
    d = dyn.state_derivative(s, cmd4, v, env)
    assert abs(d[dyn.OMEGA][2]) < 1e-9


def test_rcs_lateral_force_works_at_zero_throttle():
    """The whole point of the fan array vs the vane: it produces a
    lateral body-frame force even with the main EDF at zero thrust."""
    v, env = _rcs_vehicle(), Environment()
    s = dyn.initial_state(thrust=0.0)  # main engine off
    d = dyn.state_derivative(s, _rcs_cmd(throttle=0.0, rcs_fx=2.0), v, env)
    # Upright + thrust 0: only gravity (z) and the RCS lateral force.
    assert d[dyn.VEL][0] > 0.5  # real +x acceleration, no main thrust
    assert np.isclose(d[dyn.VEL][2], -env.gravity, atol=0.2)  # ~freefall in z


def test_rcs_disabled_vehicle_ignores_lateral_force():
    """A vehicle without the array sees no effect from the RCS channels."""
    v, env = edf_testbed(), Environment()
    assert v.rcs_B is None
    s = dyn.initial_state(thrust=0.0)
    d = dyn.state_derivative(s, _rcs_cmd(rcs_fx=2.0, rcs_mz=0.5), v, env)
    assert abs(d[dyn.VEL][0]) < 1e-9
    assert abs(d[dyn.OMEGA][2]) < 1e-9


def test_rcs_roll_torque_at_zero_throttle():
    """RCS roll (rcs_mz) is throttle-independent — unlike the vane,
    which produces nothing at zero thrust.  Pure Mz is exactly in the
    array's span, so the realized torque matches the request."""
    v, env = _rcs_vehicle(), Environment()
    s = dyn.initial_state(thrust=0.0)
    d = dyn.state_derivative(s, _rcs_cmd(rcs_mz=0.3), v, env)
    expected = 0.3 / v.inertia[2, 2]  # tau_z / I_zz
    assert np.isclose(d[dyn.OMEGA][2], expected, rtol=1e-3)
    # The symmetric roll mode is *clean*: no parasitic pitch/yaw and no
    # lateral force leak (this is the must-have channel, fully decoupled).
    assert abs(d[dyn.OMEGA][0]) < 1e-6
    assert abs(d[dyn.OMEGA][1]) < 1e-6
    assert abs(d[dyn.VEL][0]) < 1e-6
    assert abs(d[dyn.VEL][1]) < 1e-6


def test_rcs_backward_compatible_with_short_cmd():
    """A 4-element command on an RCS vehicle is a no-op for the array."""
    v, env = _rcs_vehicle(), Environment()
    s = dyn.initial_state(thrust=v.mass * env.gravity)
    cmd4 = np.array([0.5, 0.0, 0.0, 0.0])
    d = dyn.state_derivative(s, cmd4, v, env)
    assert abs(d[dyn.OMEGA][2]) < 1e-9
    assert abs(d[dyn.VEL][0]) < 1e-9


def test_rcs_authority_saturates():
    """A wrench beyond the fans' capacity clamps to the achievable max
    rather than scaling linearly with the request."""
    v, env = _rcs_vehicle(fan_max=3.0), Environment()
    s = dyn.initial_state(thrust=0.0)
    # 100 N·m is ~75x the array's roll authority -> must saturate.
    d = dyn.state_derivative(s, _rcs_cmd(rcs_mz=100.0), v, env)
    realized_tau = d[dyn.OMEGA][2] * v.inertia[2, 2]
    # Max roll torque ~ 4 * r * cos(cant) * fan_max = 4*0.12*cos20°*3.
    max_tau = 4 * 0.12 * np.cos(np.deg2rad(20.0)) * 3.0
    assert realized_tau < 1.05 * max_tau  # clamped, not 100 N·m
    assert realized_tau > 0.5 * max_tau   # still uses real authority


def test_rcs_lateral_force_dominates_commanded_axis():
    """A +x force command realizes force mostly on +x with little leak
    onto +y.  (With only 4 fans the lateral command does couple into
    some roll/pitch torque — that's the physical 4-DOF limit — but the
    *force* axis itself stays clean, so the controller can treat x and y
    lateral RCS independently.)"""
    v, env = _rcs_vehicle(), Environment()
    s = dyn.initial_state(thrust=0.0)
    d = dyn.state_derivative(s, _rcs_cmd(rcs_fx=2.0), v, env)
    fx = v.mass * d[dyn.VEL][0]
    fy = v.mass * d[dyn.VEL][1]
    assert fx > 0.5                # realizes a real fraction of the 2 N ask
    assert abs(fx) > 5.0 * abs(fy)  # +x command barely leaks into +y



def _axis_quat(axis, deg):
    a = np.deg2rad(deg) / 2.0
    ax = np.asarray(axis, dtype=float)
    ax = ax / np.linalg.norm(ax)
    return np.array([np.cos(a), *(np.sin(a) * ax)])


def test_twist_about_z_reads_long_axis_rotation_only():
    """twist_about_z = how far the body has turned about its long (z)
    axis.  Tilting about x or y must not show up in it."""
    assert abs(quat.twist_about_z(_axis_quat([0, 0, 1], 30)) - np.deg2rad(30)) < 1e-12
    assert abs(quat.twist_about_z(_axis_quat([1, 0, 0], 5))) < 1e-12
    assert abs(quat.twist_about_z(_axis_quat([0, 1, 0], 5))) < 1e-12
    # turned 30 deg about z, then tilted 5 deg about the body's own x
    q = quat.quat_mult(_axis_quat([0, 0, 1], 30), _axis_quat([1, 0, 0], 5))
    assert abs(quat.twist_about_z(q) - np.deg2rad(30)) < 1e-12
    # 190 deg is reported the short way round, and -q is the same attitude
    assert abs(quat.twist_about_z(_axis_quat([0, 0, 1], 190)) - np.deg2rad(-170)) < 1e-12
    assert abs(quat.twist_about_z(-q) - np.deg2rad(30)) < 1e-12
    assert abs(quat.wrap_pi(np.deg2rad(350)) - np.deg2rad(-10)) < 1e-12


def test_roll_controllers_act_on_heading_not_on_tilt():
    """The roll loops (side fans and exhaust vane) must push back when
    the body has turned about its long axis and stay quiet when it is
    only tilted.  (Before 2026-12-29 they read the tilt about x.)"""
    from rocketsim.controllers import RcsWrapper, RollPIDWrapper
    from rocketsim.dynamics import Command

    v, env = _rcs_vehicle(), Environment()
    inner = lambda t, s: Command(throttle=0.6, gimbal_x=0.0, gimbal_y=0.0)  # noqa: E731

    def outputs(q):
        s = dyn.initial_state(thrust=v.mass * env.gravity)
        s[dyn.QUAT] = q
        rcs = RcsWrapper(inner, v, env)(0.0, s).rcs_mz
        vane = RollPIDWrapper(inner, v, env)(0.0, s).roll_cmd
        return rcs, vane

    rcs, vane = outputs(_axis_quat([0, 0, 1], 10))   # turned +10 deg
    assert abs(rcs - (-6.0 * np.deg2rad(10))) < 1e-9  # kp_roll * error
    assert vane < -0.5
    for axis in ([1, 0, 0], [0, 1, 0]):               # tilted only
        rcs, vane = outputs(_axis_quat(axis, 5))
        assert abs(rcs) < 1e-12 and abs(vane) < 1e-12


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print(f"ok  {name}")
    print("all tests passed")
