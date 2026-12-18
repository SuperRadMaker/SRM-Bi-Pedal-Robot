"""Masses, centres of mass, inertias and meshes of the biped, straight from the CAD, for the sim.

Run it with the CAD's own Python (build123d lives there), from anywhere:

    .venv/Scripts/python panel/sim/export_cad.py      # the venv from cad/README.md (.venv/bin/python on macOS/Linux)
    ... export_cad.py --cad path/to/cad              # if the CAD folder is somewhere else

It poses the robot at zero (standing straight), splits it into the seven bodies the sim moves
(the body, and thigh, shin and foot of each leg), and writes:

    sim/cad_export.json   per body: mass, centre of mass, inertia tensor, and where its joint is
    sim/meshes/*.stl      every part, in its body's frame, for drawing (the sim collides with boxes)

Masses are worked out the way cad/build.py's report does them: servos 10.5 g each (horn and
lead included), the battery, boards and parts at their listed masses, printed parts from their
volume at P.PRINT_DENSITY. Horns and screws are in the servo mass. Every part is taken as
uniformly dense for its inertia.

Units in the JSON: metres, kilograms, kg m^2. Frame: X forward, Y left, Z up, floor at Z = 0,
the robot's centreline at Y = 0 (the CAD's own frame, mm turned into m).
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_CAD = HERE.parent.parent / "cad"


def cad_folder(arg):
    for p in ([Path(arg)] if arg else []) + [DEFAULT_CAD]:
        if (p / "assembly.py").exists():
            return p.resolve()
    sys.exit("Can't find the CAD folder (assembly.py). Pass --cad <folder>.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cad", help="the biped/cad folder")
    ap.add_argument("--out", default=str(HERE), help="where cad_export.json and meshes/ go (default: here)")
    ap.add_argument("--mesh-tol", type=float, default=0.15, help="STL tolerance, mm (default 0.15)")
    args = ap.parse_args()

    cad = cad_folder(args.cad)
    sys.path.insert(0, str(cad))
    from build123d import Compound, Pos, export_stl
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    import params as P
    import parts
    from assembly import robot

    out = Path(args.out)
    meshes = out / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    for old in meshes.glob("*.stl"):
        old.unlink()

    # joint origins in the robot frame, mm. The right leg is the left one mirrored through XZ.
    def joints(side):
        s = 1 if side == "L" else -1
        return {
            "hip": (P.HIP_FORE, s * P.Y_OFF, P.HIP_Z),
            "knee": (P.HIP_FORE, s * P.Y_OFF, P.HIP_Z + parts.Z_KNEE),
            "ankle": (P.HIP_FORE, s * (P.Y_OFF + P.Y_A), P.HIP_Z + parts.Z_ANKLE),
        }

    # each body's frame sits on the joint that moves it; the body's own frame is the robot frame
    origin = {"body": (0.0, 0.0, 0.0)}
    for side in "LR":
        j = joints(side)
        origin[f"{side}_thigh"] = j["hip"]
        origin[f"{side}_shin"] = j["knee"]
        origin[f"{side}_foot"] = j["ankle"]

    fixed = {"battery": P.BATTERY_MASS, "esp32": P.ESP32_MASS, "boost": P.BOOST_MASS,
             "protoboard": P.BOARD_MASS, "mpu": P.MPU[2], "servo_header": P.SERVO_HEADER[2],
             "capacitor": P.CAP[2], "switch": P.SWITCH_MASS}

    groups = {g: {"mass": 0.0, "parts": [], "mc": [0.0, 0.0, 0.0], "items": []} for g in origin}
    for name, solid, colour, group in robot():
        base = name.split("_", 1)[-1]
        g = groups[group]
        o = origin[group]
        mesh = f"{name}.stl"
        export_stl(Pos(-o[0], -o[1], -o[2]) * solid, str(meshes / mesh),
                   tolerance=args.mesh_tol, angular_tolerance=0.4)
        g["parts"].append({"name": name, "mesh": mesh, "rgb": [round(c, 3) for c in colour]})
        if base.endswith(("horn", "screws")):
            continue                      # in the servo's 10.5 g
        if base.endswith("servo"):
            m = P.SG_MASS
        elif name in fixed:
            m = fixed[name]
        else:
            m = solid.volume / 1000 * P.PRINT_DENSITY
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid.wrapped, props)
        vol = props.Mass()                # mm^3
        c = props.CentreOfMass()
        mat = props.MatrixOfInertia()     # about the centre of mass, for density 1, mm^5
        k = m / vol                       # g per mm^3
        inertia = [[mat.Value(r + 1, q + 1) * k for q in range(3)] for r in range(3)]   # g mm^2
        g["items"].append((m, (c.X(), c.Y(), c.Z()), inertia))
        g["mass"] += m

    report = {"units": "m, kg, kg m^2; robot frame X forward, Y left, Z up, floor Z = 0",
              "source": str(cad), "bodies": {}}
    total, total_mc = 0.0, [0.0, 0.0, 0.0]
    for gname, g in groups.items():
        m = g["mass"]
        com = [sum(it[0] * it[1][a] for it in g["items"]) / m for a in range(3)]
        # parallel axis: I = sum(I_i + m_i (|d|^2 E - d d^T)), all about the body's centre of mass
        I = [[0.0] * 3 for _ in range(3)]
        for mi, ci, Ii in g["items"]:
            d = [ci[a] - com[a] for a in range(3)]
            dd = sum(x * x for x in d)
            for r in range(3):
                for q in range(3):
                    I[r][q] += Ii[r][q] + mi * ((dd if r == q else 0.0) - d[r] * d[q])
        o = origin[gname]
        report["bodies"][gname] = {
            "mass_kg": round(m / 1000, 6),
            "frame_origin_m": [round(v / 1000, 6) for v in o],
            "com_m": [round((com[a] - o[a]) / 1000, 6) for a in range(3)],   # in the body's frame
            "com_robot_m": [round(com[a] / 1000, 6) for a in range(3)],
            # g mm^2 -> kg m^2 is 1e-9: full tensor xx yy zz xy xz yz, about the centre of mass
            "inertia_kgm2": [round(I[0][0] * 1e-9, 12), round(I[1][1] * 1e-9, 12), round(I[2][2] * 1e-9, 12),
                             round(I[0][1] * 1e-9, 12), round(I[0][2] * 1e-9, 12), round(I[1][2] * 1e-9, 12)],
            "parts": g["parts"],
        }
        total += m
        total_mc = [total_mc[a] + m * com[a] for a in range(3)]

    # collision boxes: the feet from the foot plate itself, the rest from their parts' outlines
    for gname, g in groups.items():
        lo, hi = [1e9] * 3, [-1e9] * 3
        for name, solid, _, group in robot():
            if group != gname or name.split("_", 1)[-1].endswith(("horn", "screws")):
                continue
            if gname.endswith("foot") and not name.endswith("foot"):
                continue                  # the sole only, not the uprights' horn
            b = solid.bounding_box()
            lo = [min(lo[0], b.min.X), min(lo[1], b.min.Y), min(lo[2], b.min.Z)]
            hi = [max(hi[0], b.max.X), max(hi[1], b.max.Y), max(hi[2], b.max.Z)]
        o = origin[gname]
        report["bodies"][gname]["box_m"] = {
            "centre": [round(((lo[a] + hi[a]) / 2 - o[a]) / 1000, 6) for a in range(3)],
            "half": [round((hi[a] - lo[a]) / 2000, 6) for a in range(3)],
        }

    # the sole: just the plate, so the sim stands on the same 80 x 41 mm the robot does
    for side in "LR":
        s = 1 if side == "L" else -1
        o = origin[f"{side}_foot"]
        y0, y1 = sorted((s * (P.Y_OFF + P.FOOT_Y0), s * (P.Y_OFF + P.FOOT_Y1)))
        report["bodies"][f"{side}_foot"]["sole_m"] = {
            "centre": [round(((P.FOOT_X0 + P.FOOT_X1) / 2 + P.HIP_FORE - o[0]) / 1000, 6),
                       round(((y0 + y1) / 2 - o[1]) / 1000, 6),
                       round((P.FOOT_T / 2 - o[2]) / 1000, 6)],
            "half": [round((P.FOOT_X1 - P.FOOT_X0) / 2000, 6), round((y1 - y0) / 2000, 6),
                     round(P.FOOT_T / 2000, 6)],
            "corner_radius_m": P.FOOT_R / 1000,
        }

    zt = P.DECK_Z1 + P.RISER_CLEAR + P.RISER_T + P.BOARD_LIFT + P.BOARD[2]
    (ux, uy), (_, _, uh), _ = P.MPU
    report["imu_m"] = [round(-ux / 1000, 6), round(-uy / 1000, 6),    # turned with the body (P.BODY_TURN)
                       round((zt + 2.5 + uh / 2) / 1000, 6)]
    report["total_mass_kg"] = round(total / 1000, 6)
    report["com_m"] = [round(total_mc[a] / total / 1000, 6) for a in range(3)]
    report["joints"] = {
        "hip": "thigh turns about -Y by the hip angle (hip + swings it forward)",
        "knee": "shin turns about +Y by the knee angle, relative to the thigh (knee + folds it back)",
        "ankle": "foot turns about +X on the left, -X on the right (ankle + rolls the sole outward)",
    }
    (out / "cad_export.json").write_text(json.dumps(report, indent=1))

    print(f"CAD: {cad}")
    print(f"{'body':10s} {'mass g':>7s}   centre of mass (mm, robot frame)")
    for gname, b in report["bodies"].items():
        c = b["com_robot_m"]
        print(f"{gname:10s} {b['mass_kg'] * 1000:7.1f}   {c[0] * 1000:+7.1f} {c[1] * 1000:+7.1f} {c[2] * 1000:7.1f}"
              f"   {len(b['parts'])} meshes")
    c = report["com_m"]
    print(f"{'TOTAL':10s} {total:7.1f}   {c[0] * 1000:+7.1f} {c[1] * 1000:+7.1f} {c[2] * 1000:7.1f}")
    print(f"wrote {out / 'cad_export.json'} and {len(list(meshes.glob('*.stl')))} meshes")


if __name__ == "__main__":
    main()
