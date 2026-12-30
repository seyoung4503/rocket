"""Vehicle and environment configuration.

Body frame: z = thrust axis pointing toward the nose ("up" when upright),
x = forward, y = left. The engine (gimbaled EDF) sits at the tail, a distance
``engine_offset`` below the center of gravity along -z.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Vehicle:
    # Mass properties
    mass: float = 2.5  # kg  (small EDF testbed)
    inertia: np.ndarray = field(
        # Slender body: large about x/y (pitch/yaw), small about z (roll).
        default_factory=lambda: np.diag([0.12, 0.12, 0.004])
    )

    # Propulsion (EDF)
    max_thrust: float = 40.0  # N  (~4 kgf, thrust-to-weight ~1.6)
    thrust_time_constant: float = 0.08  # s, first-order spool-up lag
    engine_offset: float = 0.45  # m, distance from CG to gimbal pivot along -z
    gimbal_limit: float = np.deg2rad(12.0)  # rad, max deflection per axis
    gimbal_rate_limit: float = np.deg2rad(200.0)  # rad/s, actuator slew rate

    # Aerodynamics (simple quadratic drag opposing airspeed)
    drag_coeff: float = 0.5
    ref_area: float = 0.0079  # m^2, ~10 cm diameter tube (axial)
    side_area: float = 0.045  # m^2, ~10 cm dia x 45 cm body (catches crosswind)

    # Constant thrust/CG misalignment, modeled as a fixed gimbal bias (rad).
    # The controller does NOT know about this -> a steady torque disturbance.
    thrust_misalign: np.ndarray = field(default_factory=lambda: np.zeros(2))

    # ─── EDF roll physics (opt-in, default disabled) ─────────────────
    # The standard simulator has zero body-z torque because cross(r_engine,
    # f_thrust_body) is identically zero on its z component.  A real EDF
    # produces *significant* roll torque from the spinning fan that we want
    # to optionally model.  See docs/2026-05-29_2108_v1_edf_roll_physics_*.
    #
    # When edf_roll_coeff > 0 the simulator applies a body-z reaction
    # torque proportional to instantaneous thrust:
    #     tau_react = -edf_roll_coeff * thrust  (N·m, body-z component)
    # Typical small EDF: roll_coeff ~ 0.012 (so 24.5 N hover -> 0.29 N·m).
    # The reaction sign is opposite to fan spin direction; pick the
    # convention so the body rotates "backwards" relative to thrust.
    edf_roll_coeff: float = 0.0
    # When edf_fan_inertia > 0 the simulator also models gyroscopic
    # precession from the spinning fan, with fan angular speed scaled by
    # current thrust:  omega_fan = edf_fan_omega_max * sqrt(thrust / Tmax).
    # The gyroscopic torque coupling is  -omega_body × H_fan_body
    # (body frame), where H_fan_body = (0, 0, I_fan * omega_fan).
    edf_fan_inertia: float = 0.0  # kg·m^2
    edf_fan_omega_max: float = 0.0  # rad/s at full thrust

    # ─── Exhaust vane roll control (opt-in active actuator) ────────
    # V-2-style mechanical vanes in the EDF exhaust flow create a
    # body-z torque proportional to the commanded roll deflection and
    # the current thrust (because vane authority comes from the
    # exhaust momentum flux).  When set > 0, the simulator interprets
    # a fourth Command channel `roll_cmd` (clipped to [-1, 1]) as
    #     tau_z_vane = roll_cmd * edf_vane_torque_max * (thrust / max_thrust)
    # 0.5 N·m at full thrust is a reasonable starting estimate for
    # four small vanes in a 90 mm EDF exhaust.
    edf_vane_torque_max: float = 0.0  # N·m at full thrust

    # ─── Side-mounted canted RCS fan array (opt-in active actuator) ──
    # A ring of small ducted fans on radial booms, each canted, giving a
    # control wrench that is INDEPENDENT of the main thrust (unlike the
    # exhaust vane, whose authority ∝ thrust and dies at low throttle).
    #
    # Geometry is given as N boom-tip positions and N unit thrust
    # directions in the body frame.  ``__post_init__`` precomputes the
    # 6×N allocation matrix
    #     rcs_B[:, i] = [ d_i ; p_i × d_i ]          (force; torque)
    # mapping per-fan thrusts -> body wrench [Fx,Fy,Fz,Mx,My,Mz].  With N
    # fans the array spans an N-dimensional subspace of the 6-DOF wrench;
    # a canted quad (see ``make_canted_quad``) most usefully reaches
    # {Fx, Fy, Mz} strongly and {Mx, My} weakly.  The dynamics allocates a
    # desired wrench onto the fans by least squares and clamps each fan to
    # ±rcs_fan_max (or [0, rcs_fan_max] if not reversible), so authority
    # limits and the "can't do all 6 at once" coupling emerge physically.
    # Disabled (no-op) when rcs_fan_positions is None.
    rcs_fan_positions: np.ndarray | None = None  # (N,3) body-frame, m
    rcs_fan_dirs: np.ndarray | None = None  # (N,3) body-frame unit vectors
    rcs_fan_max: float = 0.0  # N, per-fan max thrust
    rcs_reversible: bool = True  # fans can spin both ways (bidirectional)

    def __post_init__(self) -> None:
        self.thrust_misalign = np.asarray(self.thrust_misalign, dtype=float)
        self.inertia = np.asarray(self.inertia, dtype=float)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self._build_rcs_allocation()

    def _build_rcs_allocation(self) -> None:
        """Precompute the 6×N RCS thrust→wrench matrix (None if disabled)."""
        if self.rcs_fan_positions is None:
            self.rcs_B = None
            return
        p = np.asarray(self.rcs_fan_positions, dtype=float)
        d = np.asarray(self.rcs_fan_dirs, dtype=float)
        d = d / np.linalg.norm(d, axis=1, keepdims=True)
        self.rcs_fan_positions = p
        self.rcs_fan_dirs = d
        # Column i = [force; torque] produced by a unit thrust on fan i.
        force = d.T  # (3, N)
        torque = np.cross(p, d).T  # (3, N)
        self.rcs_B = np.vstack([force, torque])  # (6, N)
        # Allocation targets the rows we actively command: Fx,Fy,Mx,My,Mz
        # (wrench indices 0,1,3,4,5).  Fz (row 2) is left free so the fans
        # don't waste authority cancelling a harmless vertical component.
        # Mx,My are commanded as 0 by default, which makes the least-squares
        # solution *minimize* parasitic pitch/yaw while serving Fx,Fy,Mz.
        self.rcs_sel = np.array([0, 1, 3, 4, 5])
        self.rcs_B_pinv = np.linalg.pinv(self.rcs_B[self.rcs_sel])  # (N, 5)


@dataclass
class Environment:
    gravity: float = 9.80665  # m/s^2
    air_density: float = 1.225  # kg/m^3 (sea level)


# Convenience factory for the EDF hover testbed used in the early phase.
def edf_testbed() -> Vehicle:
    return Vehicle()


def make_canted_quad(
    radius: float = 0.12,
    cant_deg: float = 20.0,
    z_offset: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Geometry for a 4-fan canted RCS ring.

    Four booms at 0/90/180/270° azimuth, length ``radius`` from the body
    z-axis, sitting ``z_offset`` above the CG.  Each fan's thrust is
    *mostly tangential* (so a differential gives a body-z roll couple Mz
    and a net gives lateral force Fx/Fy) with a ``cant_deg`` tilt toward
    +z, so differential axial thrust across opposite fans yields a weak
    pitch/yaw torque (Mx/My) — the "attitude assist" comes for free from
    that cant.  Returns (positions (4,3), thrust_dirs (4,3)).

    Per fan k at azimuth φ:  position = (r cosφ, r sinφ, z_offset).
    Tangential unit vector t = (-sinφ, cosφ, 0); the thrust direction is
    cos(cant)·t + sin(cant)·ẑ.  Alternating the tangential sign would
    cancel roll, so all four share the same tangential sense — the mixer
    drives differential/common modes from there.
    """
    beta = np.deg2rad(cant_deg)
    azis = np.deg2rad([0.0, 90.0, 180.0, 270.0])
    positions = np.array(
        [[radius * np.cos(a), radius * np.sin(a), z_offset] for a in azis]
    )
    dirs = np.array(
        [
            np.cos(beta) * np.array([-np.sin(a), np.cos(a), 0.0])
            + np.sin(beta) * np.array([0.0, 0.0, 1.0])
            for a in azis
        ]
    )
    return positions, dirs
