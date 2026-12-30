"""EDF landing testbed -- first-cut CAD model, built inside FreeCAD.

Run headless (geometry, mass properties, checks, STEP):
    /Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd cad/build_vehicle.py
Run in the FreeCAD window (same, plus colours, saved views, document left open):
    /Applications/FreeCAD.app/Contents/MacOS/FreeCAD cad/build_vehicle.py

Units: mm and kg.  Frame: +z = nose, z = 0 at the gimbal pivot, x / y = the two
gimbal axes.  The simulator's ``engine_offset`` is the height of the centre of
gravity above z = 0.

EVERY PART BELOW IS A PLACEHOLDER: sizes and weights are typical values for the
part classes named in docs/hardware.md (90 mm EDF, 6S 5000 mAh, 10 cm tube,
...), not measurements of parts that were bought.  Replace the numbers in
``P`` (and the shapes, when a vendor STEP file exists) as real parts are
chosen, then re-run.

Geometry taken from the simulator so the two stay comparable:
    feet 0.25 m from the axis, 0.10 m below the pivot   (assets/rocket.xml)
    side fans 0.12 m from the axis, canted 20 deg, at the CG height
                                                        (vehicle.make_canted_quad)
    gimbal travel +-12 deg per axis                     (vehicle.gimbal_limit)
"""

from __future__ import annotations

import json
import math
import os

import FreeCAD as App
import Part

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "model")
os.makedirs(OUT, exist_ok=True)

# --------------------------------------------------------------------------
# Parameters (mm, kg)
# --------------------------------------------------------------------------
P = dict(
    # body tube: carbon, 100 mm outside, 1 mm wall
    tube_od=100.0, tube_wall=1.0, tube_z0=125.0, tube_len=720.0, tube_mass=0.35,
    nose_h=120.0, nose_wall=1.5, nose_mass=0.06,
    # main fan: 90 mm EDF with motor
    edf_od=100.0, edf_id=92.0, edf_len=90.0,
    edf_shroud_mass=0.14, edf_motor_mass=0.29, edf_rotor_mass=0.09,
    # 2-axis gimbal
    gimbal_limit_deg=12.0,
    inner_ring_od=112.0, outer_ring_id=128.0, outer_ring_od=144.0, ring_h=16.0,
    inner_ring_mass=0.030, outer_ring_mass=0.045, yoke_mass=0.075,
    servo=(40.0, 20.0, 38.0), servo_mass=0.060,
    # power
    battery=(48.0, 50.0, 155.0), battery_mass=0.78, battery_z0=667.5,
    esc=(40.0, 20.0, 85.0), esc_mass=0.16, esc_z0=141.0,
    # avionics
    fc_board=(66.0, 12.0, 97.0), fc_mass=0.045, fc_z0=535.0,   # STM32F407G-DISC1
    bec_rx=(45.0, 10.0, 25.0), bec_rx_mass=0.040,
    gps=(25.0, 25.0, 8.0), gps_mass=0.020,
    harness_mass=0.080,
    # plates inside the tube
    thrust_plate_mass=0.060, plate_mass=0.035,
    # legs
    leg_count=4, leg_azimuth0_deg=float(os.environ.get("LEG_AZ0", 45.0)),
    foot_radius=250.0, foot_below_pivot=100.0, leg_attach_z=150.0,
    leg_tube_od=10.0, leg_tube_id=8.0, foot_ball_r=15.0,
    leg_tube_mass=0.0135, leg_foot_mass=0.017, leg_bracket_mass=0.0195,
    # side fan ring (4 small ducted fans)
    rcs_radius=120.0, rcs_cant_deg=20.0,
    rcs_fan_od=44.0, rcs_fan_id=40.0, rcs_fan_len=45.0,
    rcs_fan_mass=0.050, rcs_esc_mass=0.012, rcs_boom_mass=0.008,
    rcs_clamp_mass=0.120,   # clamp ring + the ring's wiring
)

# What-if layouts (used by cad/layout_model.py, which wraps this script as a
# function):  LAYOUT_OVERRIDES='{"battery_z0": 240}' replaces values of P for
# this run, and LAYOUT_OUT names the file the numbers go to.  Such a run
# writes numbers only -- no meshes, no document, nothing in cad/model/ changes.
for _k, _v in json.loads(os.environ.get("LAYOUT_OVERRIDES") or "{}").items():
    if _k not in P:
        raise KeyError(f"unknown layout parameter: {_k}")
    P[_k] = tuple(_v) if isinstance(P[_k], tuple) else _v
LAYOUT_OUT = os.environ.get("LAYOUT_OUT")

# What the simulator assumes (src/rocketsim/vehicle.py, envs/landing_env.py)
SIM = dict(
    mass_no_rcs=2.5, mass_with_rcs=2.9, engine_offset=0.45,
    inertia_no_rcs=(0.12, 0.12, 0.004),
    inertia_with_rcs=(0.12288, 0.12288, 0.00976),
    max_thrust=40.0, foot_radius=0.25, foot_below_pivot=0.10,
)

COLORS = dict(
    structure=(0.82, 0.84, 0.87), edf=(0.10, 0.40, 0.72), gimbal=(0.95, 0.60, 0.10),
    servo=(0.15, 0.15, 0.17), power=(0.85, 0.20, 0.20), avionics=(0.15, 0.60, 0.35),
    legs=(0.30, 0.33, 0.36), rcs=(0.50, 0.30, 0.70),
)


# --------------------------------------------------------------------------
# Shape helpers
# --------------------------------------------------------------------------
def cyl(r, h, z0=0.0, x=0.0, y=0.0):
    return Part.makeCylinder(r, h, V(x, y, z0))


def ring(ro, ri, h, z0=0.0):
    return cyl(ro, h, z0).cut(cyl(ri, h, z0))


def box(lx, ly, lz, cx=0.0, cy=0.0, z0=0.0):
    return Part.makeBox(lx, ly, lz, V(cx - lx / 2, cy - ly / 2, z0))


def rod(p0, p1, ro, ri=0.0):
    """Round bar or tube from p0 to p1."""
    d = p1.sub(p0)
    s = Part.makeCylinder(ro, d.Length, p0, d)
    if ri > 0:
        s = s.cut(Part.makeCylinder(ri, d.Length, p0, d))
    return s


def half_ellipsoid(rx, rz):
    s = Part.makeSphere(1.0, V(0, 0, 0), V(0, 0, 1), 0, 90, 360)
    m = App.Matrix()
    m.scale(rx, rx, rz)
    return s.transformGeometry(m)


def spun(shape, deg):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(0, 0, 1), deg)
    return s


# --------------------------------------------------------------------------
# Pieces.  A piece = named list of (solid, mass); pieces are what the
# interference check compares and what shows up in the model tree.
# --------------------------------------------------------------------------
class Piece:
    def __init__(self, name, group, solids, note=""):
        self.name, self.group, self.note = name, group, note
        self.solids = solids  # list of (shape, mass_kg)

    @property
    def mass(self):
        return sum(m for _, m in self.solids)

    @property
    def shape(self):
        shapes = [s for s, _ in self.solids]
        return shapes[0] if len(shapes) == 1 else Part.makeCompound(shapes)

    def moved(self, fn):
        return Piece(self.name, self.group, [(fn(s), m) for s, m in self.solids], self.note)


def build_main():
    """Everything except the side fan ring (which sits at the CG height)."""
    p = P
    pcs = []
    r_o = p["tube_od"] / 2
    r_i = r_o - p["tube_wall"]
    z0, z1 = p["tube_z0"], p["tube_z0"] + p["tube_len"]

    # ---- structure
    pcs.append(Piece("Body_tube", "structure",
                     [(ring(r_o, r_i, p["tube_len"], z0), p["tube_mass"])],
                     "carbon tube 100 x 1 x 720"))
    nose = half_ellipsoid(r_o, p["nose_h"]).cut(
        half_ellipsoid(r_o - p["nose_wall"], p["nose_h"] - p["nose_wall"]))
    nose.translate(V(0, 0, z1))
    pcs.append(Piece("Nose", "structure", [(nose, p["nose_mass"])], "printed shell"))
    rp = r_i - 0.1
    wire_hole = cyl(7, 2000, -100, -40, 0)
    thrust_plate = cyl(rp, 6, z0).cut(cyl(20, 6, z0)).cut(wire_hole)
    pcs.append(Piece("Thrust_plate", "structure",
                     [(thrust_plate, p["thrust_plate_mass"])], "6 mm plate"))
    for name, z in (("Avionics_plate", p["fc_z0"] - 15.0), ("Battery_plate", p["battery_z0"] - 7.5),
                    ("Top_plate", z1 - 4)):
        pcs.append(Piece(name, "structure",
                         [(cyl(rp, 4, z).cut(wire_hole), p["plate_mass"])], "4 mm plate"))

    # ---- main fan (moves with the inner gimbal ring)
    L = p["edf_len"]
    shroud = ring(p["edf_od"] / 2, p["edf_id"] / 2, L, -L / 2)
    vane = box(25.8, 2.5, 35, 33.0, 0, -40)
    solids = [(shroud, p["edf_shroud_mass"] * 0.8)]
    for k in range(5):
        solids.append((spun(vane, 72 * k + 18), p["edf_shroud_mass"] * 0.04))
    pcs.append(Piece("EDF_shroud", "edf", solids, "90 mm fan housing + stator"))
    pcs.append(Piece("EDF_motor", "edf", [(cyl(20, 63, -55), p["edf_motor_mass"])],
                     "inrunner motor"))
    rotor = cyl(44, 20, 8)
    spinner = Part.makeCone(20, 4, 17, V(0, 0, 28))
    pcs.append(Piece("EDF_rotor", "edf",
                     [(rotor, p["edf_rotor_mass"] * 0.85), (spinner, p["edf_rotor_mass"] * 0.15)],
                     "12-blade rotor (drawn as a disc)"))

    # ---- gimbal: inner ring turns about y inside the outer ring,
    #      outer ring turns about x on the fixed yoke
    h = p["ring_h"]
    inner = ring(p["inner_ring_od"] / 2, p["edf_od"] / 2, h, -h / 2)
    pin_y = [rod(V(0, s * p["inner_ring_od"] / 2, 0), V(0, s * p["outer_ring_id"] / 2, 0), 3)
             for s in (1, -1)]
    pcs.append(Piece("Gimbal_inner_ring", "gimbal",
                     [(inner, p["inner_ring_mass"] * 0.9)] + [(s, p["inner_ring_mass"] * 0.05) for s in pin_y],
                     "clamps the fan, pivots about y"))
    outer = ring(p["outer_ring_od"] / 2, p["outer_ring_id"] / 2, h, -h / 2)
    pin_x = [rod(V(s * p["outer_ring_od"] / 2, 0, 0), V(s * 82.0, 0, 0), 3) for s in (1, -1)]
    pcs.append(Piece("Gimbal_outer_ring", "gimbal",
                     [(outer, p["outer_ring_mass"] * 0.9)] + [(s, p["outer_ring_mass"] * 0.05) for s in pin_x],
                     "pivots about x"))
    struts = [box(8, 12, 129, s * 86.0, 0, -10) for s in (1, -1)]
    beam = box(180, 24, 6, 0, 0, z0 - 6)
    pcs.append(Piece("Gimbal_yoke", "gimbal",
                     [(struts[0], p["yoke_mass"] * 0.27), (struts[1], p["yoke_mass"] * 0.27),
                      (beam, p["yoke_mass"] * 0.46)],
                     "fixed frame under the tube"))
    sx, sy, sz = p["servo"]
    pcs.append(Piece("Servo_outer_axis", "servo",
                     [(box(sy, sx, sz, 90 + sy / 2, 0, 10), p["servo_mass"])],
                     "on the yoke, drives the outer ring"))
    pcs.append(Piece("Servo_inner_axis", "servo",
                     [(box(sx, sy, sz, 0, p["outer_ring_od"] / 2 + 2 + sy / 2, -8), p["servo_mass"])],
                     "on the outer ring, drives the inner ring"))

    # ---- power
    bx, by, bz = p["battery"]
    pcs.append(Piece("Battery_6S_5000", "power", [(box(bx, by, bz, 0, 0, p["battery_z0"]), p["battery_mass"])],
                     "6S 5000 mAh LiPo"))
    ex, ey, ez = p["esc"]
    pcs.append(Piece("ESC_120A", "power", [(box(ex, ey, ez, 0, 0, p["esc_z0"]), p["esc_mass"])],
                     "main fan speed controller"))

    # ---- avionics
    fx, fy, fz = p["fc_board"]
    pcs.append(Piece("Flight_controller", "avionics", [(box(fx, fy, fz, 0, 15, p["fc_z0"]), p["fc_mass"])],
                     "STM32F407G-DISC1 board"))
    qx, qy, qz = p["bec_rx"]
    pcs.append(Piece("BEC_receiver", "avionics", [(box(qx, qy, qz, 0, -20, p["fc_z0"] + 5.0), p["bec_rx_mass"])],
                     "5 V regulator + radio"))
    gx, gy, gz = p["gps"]
    pcs.append(Piece("GPS", "avionics", [(box(gx, gy, gz, 0, 0, z1 + 1), p["gps_mass"])],
                     "GPS module under the nose"))
    pcs.append(Piece("Wire_harness", "avionics", [(cyl(5, p["tube_len"] - 20.0, 135, -40, 0), p["harness_mass"])],
                     "wiring, drawn as one bundle"))

    # ---- legs
    n = p["leg_count"]
    foot = V(p["foot_radius"], 0, -p["foot_below_pivot"] + p["foot_ball_r"])
    start = V(r_o + 18, 0, p["leg_attach_z"])
    axis = foot.sub(start)
    axis.normalize()
    tube_end = foot.sub(axis.multiply(p["foot_ball_r"] + 1))
    leg_tube = rod(start, tube_end, p["leg_tube_od"] / 2, p["leg_tube_id"] / 2)
    ball = Part.makeSphere(p["foot_ball_r"], foot)
    bracket = box(18, 20, 30, r_o + 9, 0, p["leg_attach_z"] - 15)
    for k in range(n):
        az = p["leg_azimuth0_deg"] + 360.0 * k / n
        pcs.append(Piece(f"Leg_{k + 1}", "legs",
                         [(spun(leg_tube, az), p["leg_tube_mass"]),
                          (spun(ball, az), p["leg_foot_mass"]),
                          (spun(bracket, az), p["leg_bracket_mass"])],
                         "carbon tube 10 x 1 + foot ball + bracket"))
    return pcs


def build_rcs(z_ring):
    p = P
    pcs = []
    r_o = p["tube_od"] / 2
    clamp = ring(r_o + 6, r_o, 20, z_ring - 10)
    pcs.append(Piece("RCS_clamp_ring", "rcs", [(clamp, p["rcs_clamp_mass"])],
                     "ring that holds the four booms (+ wiring)"))
    beta = math.radians(p["rcs_cant_deg"])
    L = p["rcs_fan_len"]
    for k in range(4):
        az = 90.0 * k
        a = math.radians(az)
        pos = V(p["rcs_radius"] * math.cos(a), p["rcs_radius"] * math.sin(a), z_ring)
        t = V(-math.sin(a), math.cos(a), 0)
        d = t.multiply(math.cos(beta)).add(V(0, 0, math.sin(beta)))
        duct = ring(p["rcs_fan_od"] / 2, p["rcs_fan_id"] / 2, L, -L / 2)
        motor = cyl(10, 28, -14)
        vanes = [spun(box(9.8, 1.5, 10, 14.9, 0, -5), 120 * j) for j in range(3)]
        place = App.Placement(pos, App.Rotation(V(0, 0, 1), d))
        solids = []
        for s, m in [(duct, 0.40), (motor, 0.54)] + [(v, 0.02) for v in vanes]:
            s = s.copy()
            s.Placement = place
            solids.append((s, p["rcs_fan_mass"] * m))
        boom = rod(V((r_o + 6) * math.cos(a), (r_o + 6) * math.sin(a), z_ring),
                   V((p["rcs_radius"] - p["rcs_fan_od"] / 2) * math.cos(a),
                     (p["rcs_radius"] - p["rcs_fan_od"] / 2) * math.sin(a), z_ring), 4, 3)
        esc = spun(box(25, 12, 6, 78, 0, z_ring + 4), az)
        solids += [(boom, p["rcs_boom_mass"]), (esc, p["rcs_esc_mass"])]
        pcs.append(Piece(f"RCS_fan_{k + 1}", "rcs", solids,
                         "40 mm side fan, canted 20 deg, + boom + small ESC"))
    return pcs


# --------------------------------------------------------------------------
# Mass properties
# --------------------------------------------------------------------------
def mass_properties(pieces):
    """Total mass (kg), centre of gravity (mm) and inertia about it (kg m^2)."""
    items = []
    for pc in pieces:
        for shape, mass in pc.solids:
            vol = sum(s.Volume for s in shape.Solids)
            for s in shape.Solids:
                m = mass * s.Volume / vol
                c = s.CenterOfMass
                J = s.MatrixOfInertia  # about the solid's own centre, density 1
                rho = m / s.Volume
                I = [[J.A11 * rho, J.A12 * rho, J.A13 * rho],
                     [J.A21 * rho, J.A22 * rho, J.A23 * rho],
                     [J.A31 * rho, J.A32 * rho, J.A33 * rho]]
                items.append((m, (c.x, c.y, c.z), I))
    M = sum(m for m, _, _ in items)
    cg = [sum(m * c[i] for m, c, _ in items) / M for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for m, c, Ic in items:
        d = [c[i] - cg[i] for i in range(3)]
        d2 = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += Ic[i][j] + m * ((d2 if i == j else 0.0) - d[i] * d[j])
    I = [[x * 1e-6 for x in row] for row in I]  # kg mm^2 -> kg m^2
    return M, cg, I


# --------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------
def overlaps(pieces_a, pieces_b=None, tol=1.0):
    """Pairs of pieces whose solids share more than ``tol`` mm^3."""
    out = []
    same = pieces_b is None
    pieces_b = pieces_a if same else pieces_b
    for i, a in enumerate(pieces_a):
        sa = a.shape
        for j, b in enumerate(pieces_b):
            if same and j <= i:
                continue
            sb = b.shape
            if not sa.BoundBox.intersect(sb.BoundBox):
                continue
            vol = sa.common(sb).Volume
            if vol > tol:
                out.append((a.name, b.name, round(vol, 1)))
    return out


def gimbal_sweep(main):
    """Tilt the fan to the corners of its travel and look for contact."""
    lim = P["gimbal_limit_deg"]
    inner_names = {"EDF_shroud", "EDF_motor", "EDF_rotor", "Gimbal_inner_ring"}
    outer_names = {"Gimbal_outer_ring", "Servo_inner_axis"}
    inner = [pc for pc in main if pc.name in inner_names]
    outer = [pc for pc in main if pc.name in outer_names]
    fixed = [pc for pc in main if pc.name not in inner_names | outer_names]
    worst = dict(clearance=1e9, pair=None, lowest_z=1e9, hits=[])
    for ax in (-lim, 0.0, lim):
        for ay in (-lim, 0.0, lim):
            def tilt_inner(s):
                s = s.copy()
                s.rotate(V(0, 0, 0), V(0, 1, 0), ay)
                s.rotate(V(0, 0, 0), V(1, 0, 0), ax)
                return s

            def tilt_outer(s):
                s = s.copy()
                s.rotate(V(0, 0, 0), V(1, 0, 0), ax)
                return s

            mi = [pc.moved(tilt_inner) for pc in inner]
            mo = [pc.moved(tilt_outer) for pc in outer]
            for a, b, vol in overlaps(mi, mo) + overlaps(mi + mo, fixed):
                worst["hits"].append((ax, ay, a, b, vol))
            for a in mi + mo:
                sa = a.shape
                worst["lowest_z"] = min(worst["lowest_z"], sa.BoundBox.ZMin)
                others = fixed + (mo if a in mi else [])
                for b in others:
                    if a.name == "Gimbal_outer_ring" and b.name == "Gimbal_yoke":
                        continue  # joined by the pivot pins
                    if a.name == "Gimbal_inner_ring" and b.name == "Gimbal_outer_ring":
                        continue
                    dist = sa.distToShape(b.shape)[0]
                    if dist < worst["clearance"]:
                        worst["clearance"], worst["pair"] = dist, (a.name, b.name, ax, ay)
    return worst


# --------------------------------------------------------------------------
# Build
# --------------------------------------------------------------------------
def main():
    main_pcs = build_main()
    m0, cg0, I0 = mass_properties(main_pcs)
    z_ring = round(cg0[2])
    rcs_pcs = build_rcs(z_ring)
    all_pcs = main_pcs + rcs_pcs
    m1, cg1, I1 = mass_properties(all_pcs)

    static_hits = overlaps(all_pcs)
    sweep = gimbal_sweep(main_pcs)

    p = P
    ground_z = -p["foot_below_pivot"]
    n = p["leg_count"]
    inradius = p["foot_radius"] * math.cos(math.pi / n)
    cg_h = cg1[2] - ground_z
    lateral = math.hypot(cg1[0], cg1[1])
    fan_area = math.pi * ((p["edf_id"] / 2) ** 2 - 20.0 ** 2)
    intake_gap = (p["tube_z0"] - 6) - p["edf_len"] / 2
    side_area = 2 * math.pi * (p["edf_od"] / 2) * intake_gap
    weight = m1 * 9.80665

    report = dict(
        note="placeholder parts: class-typical sizes and weights, not measured",
        leg_azimuth0_deg=p["leg_azimuth0_deg"],
        cad=dict(
            mass_no_rcs=round(m0, 3), mass_with_rcs=round(m1, 3),
            cg_above_pivot_no_rcs_m=round(cg0[2] / 1000, 4),
            cg_above_pivot_with_rcs_m=round(cg1[2] / 1000, 4),
            cg_off_axis_mm=[round(cg1[0], 2), round(cg1[1], 2)],
            inertia_no_rcs=[round(I0[i][i], 5) for i in range(3)],
            inertia_with_rcs=[round(I1[i][i], 5) for i in range(3)],
            products_with_rcs=dict(Ixy=round(I1[0][1], 6), Ixz=round(I1[0][2], 6), Iyz=round(I1[1][2], 6)),
        ),
        # unrounded, SI units, for the simulator (cad/layout_model.py)
        model=dict(
            mass_no_rcs=m0, mass_with_rcs=m1,
            cg_m_no_rcs=[c / 1000 for c in cg0], cg_m_with_rcs=[c / 1000 for c in cg1],
            inertia_no_rcs=I0, inertia_with_rcs=I1,
        ),
        sim=SIM,
        derived=dict(
            thrust_to_weight=round(SIM["max_thrust"] / weight, 3),
            thrust_line_offset_deg=round(math.degrees(math.atan2(lateral, cg1[2])), 3),
            cg_height_above_ground_m=round(cg_h / 1000, 4),
            static_tip_angle_deg=round(math.degrees(math.atan2(inradius, cg_h)), 2),
            overall_height_m=round((p["tube_z0"] + p["tube_len"] + p["nose_h"] - ground_z) / 1000, 3),
            rcs_ring_z_mm=z_ring,
            intake_gap_mm=round(intake_gap, 1),
            intake_side_area_over_fan_area=round(side_area / fan_area, 2),
            fan_exit_above_ground_mm=round(-p["edf_len"] / 2 - ground_z, 1),
        ),
        checks=dict(
            static_overlaps=static_hits,
            gimbal_overlaps=sweep["hits"],
            gimbal_min_clearance_mm=round(sweep["clearance"], 2),
            gimbal_min_clearance_between=sweep["pair"],
            gimbal_lowest_point_above_ground_mm=round(sweep["lowest_z"] - ground_z, 1),
        ),
        parts=[dict(name=pc.name, group=pc.group, mass_kg=round(pc.mass, 4), note=pc.note)
               for pc in all_pcs],
    )
    if LAYOUT_OUT:
        with open(LAYOUT_OUT, "w") as f:
            json.dump(report, f, indent=2, ensure_ascii=False)
        return  # a what-if layout: numbers only
    suffix = "" if p["leg_azimuth0_deg"] == 45.0 else f"_legaz{p['leg_azimuth0_deg']:g}"
    with open(os.path.join(OUT, f"mass_properties{suffix}.json"), "w") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    print(json.dumps({k: report[k] for k in ("cad", "derived", "checks")}, indent=2))
    if suffix:
        return  # a what-if run: numbers only
    export_meshes(all_pcs)
    if os.environ.get("NO_DOCUMENT"):
        return  # numbers + meshes only; leaves the saved FreeCAD document alone

    # ---- FreeCAD document
    doc = App.newDocument("EDF_Testbed")
    rocket = doc.addObject("App::Part", "Rocket")
    rocket.Label = "EDF testbed (placeholder parts)"
    groups = {}
    labels = dict(structure="Structure", edf="Main fan (EDF)", gimbal="Gimbal", servo="Servos",
                  power="Power", avionics="Avionics", legs="Legs", rcs="Side fan ring (RCS)")
    objs = []
    for pc in all_pcs:
        if pc.group not in groups:
            g = doc.addObject("App::Part", "G_" + pc.group)
            g.Label = labels[pc.group]
            rocket.addObject(g)
            groups[pc.group] = g
        o = doc.addObject("Part::Feature", pc.name)
        o.Shape = pc.shape
        o.Label = pc.name
        groups[pc.group].addObject(o)
        objs.append((o, pc))

    sheet = doc.addObject("Spreadsheet::Sheet", "BOM")
    for col, text in zip("ABCD", ("part", "group", "mass [kg]", "note (placeholder values)")):
        sheet.set(f"{col}1", text)
    for row, pc in enumerate(all_pcs, start=2):
        sheet.set(f"A{row}", pc.name)
        sheet.set(f"B{row}", labels[pc.group])
        sheet.set(f"C{row}", f"{pc.mass:.4f}")
        sheet.set(f"D{row}", pc.note)
    row = len(all_pcs) + 3
    for k, v in (("total mass [kg]", m1), ("CG above gimbal pivot [mm]", cg1[2]),
                 ("Ixx [kg m2]", I1[0][0]), ("Iyy [kg m2]", I1[1][1]), ("Izz [kg m2]", I1[2][2])):
        sheet.set(f"A{row}", k)
        sheet.set(f"C{row}", f"{v:.5f}")
        row += 1
    doc.recompute()

    if App.GuiUp:
        import FreeCADGui as Gui
        for o, pc in objs:
            vo = o.ViewObject
            vo.ShapeColor = COLORS[pc.group]
            vo.LineColor = (0.1, 0.1, 0.1)
            if pc.name in ("Body_tube", "Nose"):
                vo.Transparency = 75
        Gui.updateGui()

    doc.saveAs(os.path.join(OUT, "edf_testbed.FCStd"))
    import Import
    Import.export([rocket], os.path.join(OUT, "edf_testbed.step"))
    print("saved", os.path.join(OUT, "edf_testbed.FCStd"))

    if App.GuiUp:
        save_views(doc, {pc.name: o for o, pc in objs})


def export_meshes(pieces):
    """One STL per colour group, for the web viewer and (later) MuJoCo."""
    import MeshPart

    mdir = os.path.join(OUT, "mesh")
    os.makedirs(mdir, exist_ok=True)
    sets = {}
    for pc in pieces:
        key = "shell" if pc.name in ("Body_tube", "Nose") else pc.group
        sets.setdefault(key, []).extend(s for s, _ in pc.solids)
    for key, shapes in sets.items():
        mesh = MeshPart.meshFromShape(Shape=Part.makeCompound(shapes), LinearDeflection=0.2,
                                      AngularDeflection=0.2, Relative=False)
        mesh.write(os.path.join(mdir, key + ".stl"))


def save_views(doc, by_name):
    """Save a few pictures of the model from the FreeCAD 3D view."""
    import FreeCADGui as Gui

    shots = os.path.join(OUT, "views")
    os.makedirs(shots, exist_ok=True)
    view = Gui.getDocument(doc.Name).ActiveView
    viewer = view.getViewer()
    log = []

    def look(direction, up=V(0, 0, 1)):
        # setViewDirection() is animated and does nothing from a start-up
        # script, so the camera orientation is set directly.
        d = V(direction)
        d.normalize()
        zc = d.negative()
        xc = up.cross(zc)
        xc.normalize()
        yc = zc.cross(xc)
        m = App.Matrix(xc.x, yc.x, zc.x, 0, xc.y, yc.y, zc.y, 0, xc.z, yc.z, zc.z, 0, 0, 0, 0, 1)
        view.setCameraOrientation(App.Rotation(m))

    def shot(name, direction, only=None, size=(1400, 1800)):
        try:
            look(direction)
            Gui.Selection.clearSelection()
            if only:
                for n in only:
                    Gui.Selection.addSelection(by_name[n])
                Gui.SendMsgToActiveView("ViewSelection")
                Gui.Selection.clearSelection()
            else:
                view.fitAll()
            Gui.updateGui()
            view.saveImage(os.path.join(shots, name + ".png"), size[0], size[1], "White")
            log.append(name + " ok")
        except Exception as e:  # keep going: the model itself is already saved
            log.append(f"{name} FAILED {type(e).__name__}: {e}")

    view.setCameraType("Perspective")
    viewer.setEnabledNaviCube(False)
    shot("whole_iso", V(-1.0, 1.4, -0.45))
    shot("whole_side", V(0.0, 1.0, 0.0))
    lower = ["EDF_shroud", "Gimbal_outer_ring", "Gimbal_yoke", "Servo_outer_axis",
             "Servo_inner_axis", "Thrust_plate", "ESC_120A"]
    shot("gimbal_closeup", V(-1.0, 1.3, -0.25), only=lower, size=(1600, 1400))
    shot("from_below", V(-0.5, 0.7, 1.0), size=(1600, 1400))
    upper = ["Battery_6S_5000", "Flight_controller", "GPS", "RCS_fan_1", "RCS_fan_3", "Top_plate"]
    shot("upper_closeup", V(-1.0, 1.3, -0.4), only=upper, size=(1600, 1400))
    viewer.setEnabledNaviCube(True)
    look(V(-1.0, 1.4, -0.45))
    view.fitAll()
    Gui.updateGui()
    with open(os.path.join(shots, "done.txt"), "w") as f:
        f.write("\n".join(log) + "\n")


main()
