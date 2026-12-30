"""Parts layout -> vehicle model, as a function.

    import layout_model as lm
    m = lm.vehicle_model()                      # the layout as drawn
    m = lm.vehicle_model(battery_z0=240.0)      # any key of P in build_vehicle.py
    m["mass"], m["cg_height"], m["inertia"], m["tilt_accel_max"], m["fits"]
    lm.sim_overrides(m)                         # what the simulator needs

One path: the numbers come from the same FreeCAD script that draws the model
(cad/build_vehicle.py, run headless with the given values replacing those in
its parameter table ``P``).  The first call for a layout takes ~10 s; results
are cached in cad/model/layouts/ and the cache is dropped automatically when
build_vehicle.py changes.

Command line (prints the layout as drawn next to the changed one):
    python cad/layout_model.py battery_z0=240
    python cad/layout_model.py battery_z0=240 --sim-json out/layout_low.json

Units out: kg, m, kg m^2, rad/s^2, degrees.  (``P`` itself is in mm and kg.)
Runs with any Python 3; needs FreeCAD installed, not importable.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "build_vehicle.py")
CACHE = os.path.join(HERE, "model", "layouts")
FREECADCMD = os.environ.get(
    "FREECADCMD", "/Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd")
G = 9.80665


def _report(overrides: dict) -> dict:
    """Run build_vehicle.py headless for this layout (cached)."""
    with open(SCRIPT, "rb") as f:
        script_hash = hashlib.sha1(f.read()).hexdigest()
    key = hashlib.sha1(
        (json.dumps(overrides, sort_keys=True) + script_hash).encode()).hexdigest()[:16]
    path = os.path.join(CACHE, key + ".json")
    if not os.path.exists(path):
        os.makedirs(CACHE, exist_ok=True)
        fd, tmp = tempfile.mkstemp(suffix=".json", dir=CACHE)
        os.close(fd)
        env = dict(os.environ, LAYOUT_OVERRIDES=json.dumps(overrides), LAYOUT_OUT=tmp)
        run = subprocess.run([FREECADCMD, SCRIPT], env=env, capture_output=True, text=True)
        if os.path.getsize(tmp) == 0:
            os.remove(tmp)
            raise RuntimeError("build_vehicle.py failed for %r:\n%s"
                               % (overrides, (run.stdout + run.stderr)[-2000:]))
        os.replace(tmp, path)
    with open(path) as f:
        return json.load(f)


def vehicle_model(**overrides) -> dict:
    """Vehicle model for a parts layout.

    ``overrides`` replace entries of ``P`` in build_vehicle.py (mm, kg), e.g.
    ``battery_z0=240.0`` or ``battery_mass=0.5``.  Returns the whole vehicle
    (side-fan ring included):

        mass             kg
        cg_height        m, centre of gravity above the gimbal pivot
                         (= the simulator's ``engine_offset``, the lever arm)
        cg_off_axis      m, how far the CG sits from the thrust axis
        inertia          [Ixx, Iyy, Izz] kg m^2 about the CG
        thrust_to_weight max thrust / weight
        tilt_accel_max   rad/s^2 the gimbal can give at hover thrust, full
                         deflection: lever * weight * sin(limit) / tilt inertia
        cg_above_ground, static_tip_angle   standing on its legs
        fits             True when no parts overlap, also with the fan
                         tilted to the corners of its travel
        overlaps         the overlapping pairs when it does not fit
        report           everything build_vehicle.py computed
    """
    r = _report(overrides)
    mdl, sim, drv, chk = r["model"], r["sim"], r["derived"], r["checks"]
    mass = mdl["mass_with_rcs"]
    cg = mdl["cg_m_with_rcs"]
    I = mdl["inertia_with_rcs"]
    inertia = [I[0][0], I[1][1], I[2][2]]
    limit = math.radians(12.0)  # vehicle.gimbal_limit
    overlaps = [list(h) for h in chk["static_overlaps"]] + [list(h) for h in chk["gimbal_overlaps"]]
    return dict(
        overrides=dict(overrides),
        mass=mass,
        cg_height=cg[2],
        cg_off_axis=math.hypot(cg[0], cg[1]),
        inertia=inertia,
        thrust_to_weight=sim["max_thrust"] / (mass * G),
        tilt_accel_max=cg[2] * mass * G * math.sin(limit) / (0.5 * (inertia[0] + inertia[1])),
        cg_above_ground=drv["cg_height_above_ground_m"],
        static_tip_angle=drv["static_tip_angle_deg"],
        fits=not overlaps,
        overlaps=overlaps,
        report=r,
    )


def sim_assumed() -> dict:
    """The same numbers for what the simulator assumes today (vehicle.py +
    the 0.4 kg side-fan ring added in envs/landing_env.py)."""
    sim = vehicle_model()["report"]["sim"]
    mass, lever, inertia = sim["mass_with_rcs"], sim["engine_offset"], list(sim["inertia_with_rcs"])
    cg_h = lever + sim["foot_below_pivot"]
    return dict(
        overrides={}, mass=mass, cg_height=lever, cg_off_axis=0.0, inertia=inertia,
        thrust_to_weight=sim["max_thrust"] / (mass * G),
        tilt_accel_max=lever * mass * G * math.sin(math.radians(12.0)) / inertia[0],
        cg_above_ground=cg_h,
        static_tip_angle=math.degrees(math.atan2(sim["foot_radius"] * math.cos(math.pi / 4), cg_h)),
        fits=None, overlaps=[], report=None,
    )


def sim_overrides(model: dict) -> dict:
    """Values to hand to the simulator for this layout.

    The side-fan ring is already inside these numbers, so the environment
    must not add its own 0.4 kg ring on top (``rcs_array_mass=0``).  The
    simulator keeps the CG on the thrust axis and the inertia diagonal, so
    ``cg_off_axis`` and the products of inertia are not passed on.
    """
    return dict(mass=model["mass"], inertia=list(model["inertia"]),
                engine_offset=model["cg_height"], rcs_array_mass=0.0)


ROWS = (
    ("mass [kg]", lambda m: f"{m['mass']:.3f}"),
    ("CG above gimbal pivot [m]", lambda m: f"{m['cg_height']:.3f}"),
    ("tilt inertia Ixx [kg m2]", lambda m: f"{m['inertia'][0]:.4f}"),
    ("roll inertia Izz [kg m2]", lambda m: f"{m['inertia'][2]:.5f}"),
    ("max tilt accel [rad/s2]", lambda m: f"{m['tilt_accel_max']:.2f}"),
    ("thrust / weight", lambda m: f"{m['thrust_to_weight']:.2f}"),
    ("static tip angle [deg]", lambda m: f"{m['static_tip_angle']:.1f}"),
    ("parts fit", lambda m: "-" if m["fits"] is None else ("yes" if m["fits"] else f"NO ({len(m['overlaps'])})")),
)


def table(columns: dict) -> str:
    """Plain-text table, one column per named model."""
    names = list(columns)
    w0 = max(len(label) for label, _ in ROWS)
    cells = [[fmt(columns[n]) for n in names] for _, fmt in ROWS]
    widths = [max(len(n), *(len(row[i]) for row in cells)) for i, n in enumerate(names)]
    lines = ["  ".join([" " * w0] + [n.rjust(w) for n, w in zip(names, widths)])]
    for (label, _), row in zip(ROWS, cells):
        lines.append("  ".join([label.ljust(w0)] + [c.rjust(w) for c, w in zip(row, widths)]))
    return "\n".join(lines)


def _parse(args):
    overrides, sim_json = {}, None
    it = iter(args)
    for a in it:
        if a == "--sim-json":
            sim_json = next(it)
            continue
        k, v = a.split("=", 1)
        overrides[k] = json.loads(v)
    return overrides, sim_json


if __name__ == "__main__":
    ovr, out = _parse(sys.argv[1:])
    cols = {"simulator today": sim_assumed(), "as drawn": vehicle_model()}
    if ovr:
        cols["changed"] = vehicle_model(**ovr)
    print(table(cols))
    last = cols["changed" if ovr else "as drawn"]
    for pair in last["overlaps"]:
        print("overlap:", pair)
    if out:
        with open(out, "w") as f:
            json.dump(dict(layout=ovr, **sim_overrides(last)), f, indent=2)
        print("wrote", out)
