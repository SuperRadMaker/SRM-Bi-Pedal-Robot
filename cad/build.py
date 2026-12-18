"""Build everything: print STLs, STEP files, render meshes, and a verification report.

    .venv/Scripts/python cad/build.py            # full build
    .venv/Scripts/python cad/build.py --check    # verification report only
"""
import json
import sys
from pathlib import Path

from build123d import Color, Compound, Plane, Pos, Rot, export_step, export_stl

import params as P
import parts
from assembly import leg_items, robot
from sg90 import horn, servo

OUT = Path(__file__).resolve().parent.parent / "out"
TOL = 0.05   # mm^3, below this an overlap is numerical noise


# ---------------------------------------------------------------- helpers
def _bb(s):
    b = s.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)


def _bb_hit(a, b):
    return all(a[i] < b[i + 3] and b[i] < a[i + 3] for i in range(3))


def overlap(a, b):
    if not _bb_hit(_bb(a), _bb(b)):
        return 0.0
    c = a & b
    if c is None:
        return 0.0
    try:
        return sum(s.volume for s in c.solids())
    except Exception:
        return 0.0


def collisions(items, moving, fixed):
    hits = []
    mov = [(n, s) for n, s, _, g in items if g in moving]
    fix = [(n, s) for n, s, _, g in items if g in fixed]
    for na, a in mov:
        for nb, b in fix:
            v = overlap(a, b)
            if v > TOL:
                hits.append((na, nb, round(v, 2)))
    return hits


def on_bed(s):
    return Pos(0, 0, -s.bounding_box().min.Z) * s


# shin vertical and foot flat on a planted leg means knee == hip
POSES = {
    "stand": dict(),
    "stride": dict(left=(20, 20, 0), right=(-20, -20, 0), stance="L"),
    "swing": dict(left=(-10, -10, 13), right=(22, 22, -13), stance="L"),
}


# ------------------------------------------------------------ verification
def check_pose(**kw):
    items = robot(payload=False, **kw)
    hits = []
    for i, (na, a, _, ga) in enumerate(items):
        for nb, b, _, gb in items[i + 1:]:
            v = overlap(a, b)
            if v > TOL:
                hits.append((na, nb, round(v, 2)))
    return hits


def check_neutral():
    items = robot()
    hits = []
    for i, (na, a, _, _) in enumerate(items):
        for nb, b, _, _ in items[i + 1:]:
            v = overlap(a, b)
            if v > TOL:
                hits.append((na, nb, round(v, 2)))
    return hits


STEP = 2     # degrees between sweep samples


def sweep(joint, lo, hi, step=STEP):
    """Collision-free range of one left-leg joint, the others at zero."""
    idx = {"hip": 0, "knee": 1, "ankle": 2}[joint]
    moving, fixed = {
        "hip": ({"L_thigh", "L_shin", "L_foot"}, {"body"}),
        "knee": ({"L_shin", "L_foot"}, {"L_thigh", "body"}),
        "ankle": ({"L_foot"}, {"L_shin", "L_thigh", "body"}),
    }[joint]
    free, first_hit = [], {}
    for a in range(lo, hi + 1, step):
        pose = [0, 0, 0]
        pose[idx] = a
        items = [it for it in robot(left=tuple(pose), payload=False) if not it[0].startswith("R_")]
        # the hip servo belongs to the deck, the knee/ankle servos to the shin
        hits = collisions(items, moving, fixed)
        if hits:
            first_hit[a] = hits[0]
        else:
            free.append(a)
    lo_free = max([a for a in first_hit if a < 0], default=None)
    hi_free = min([a for a in first_hit if a > 0], default=None)
    return free, (lo_free, first_hit.get(lo_free)), (hi_free, first_hit.get(hi_free))


def check_feet(roll=25):
    """Left foot against the whole right leg at the ankle extremes a gait can reach:
    feet parallel (right = -left) or one foot rolled while the other is neutral."""
    hits = []
    for al, ar in ((roll, -roll), (-roll, roll), (roll, 0), (-roll, 0), (0, roll), (0, -roll)):
        items = robot(left=(0, 0, al), right=(0, 0, ar), payload=False)
        h = collisions(items, {"L_foot", "L_shin"}, {"R_foot", "R_shin", "R_thigh"})
        if h:
            hits.append(((al, ar), h[0]))
    return hits


def check_paths():
    """Slide each sub-assembly along its install direction and look for anything in the way.
    The flexible lead is left off the servo here; the window notches are what let it through."""
    leg, _ = leg_items(servo_kind="servo_bare")
    solid = {n: s for n, s, _, _ in leg}
    tests = [
        ("hip servo into bracket", ["hip_servo"], ["hip_bracket"], (0, 1, 0), 30),
        ("thigh onto hip horn", ["thigh"], ["hip_bracket", "hip_servo", "hip_horn"], (0, 0, -1), 16),
        ("knee servo into shin", ["knee_servo"], ["shin"], (0, 1, 0), 30),
        ("shin into thigh", ["shin", "knee_servo", "knee_horn"], ["thigh"], (0, 0, -1), 16),
        ("ankle servo into shin", ["ankle_servo"], ["shin"], (-1, 0, 0), 30),
        ("foot onto ankle horn", ["foot"], ["shin", "ankle_servo", "ankle_horn"], (0, 0, -1), 16),
    ]
    out = []
    for label, moving, fixed, d, dist in tests:
        hit = None
        for k in range(1, dist + 1, 1):
            for m in moving:
                moved = Pos(d[0] * k, d[1] * k, d[2] * k) * solid[m]
                for f in fixed:
                    v = overlap(moved, solid[f])
                    if v > TOL and hit is None:
                        hit = (k, m, f, round(v, 2))
        out.append((label, hit))
    return out


def check_mounts():
    """Every hip bracket screw must land on an open peg hole in the deck."""
    from geom import cyl_z
    d = Rot(0, 0, P.BODY_TURN) * parts.deck()
    bad = []
    hip = Pos(P.HIP_FORE, P.Y_OFF, P.HIP_Z) * parts.hip_bracket().mirror(Plane.YZ)
    for x, y in P.MOUNT_POINTS:
        for sgn in (-1, 1):
            pin = cyl_z(x, sgn * y, P.DECK_Z0 - 1, P.DECK_Z1 + 1, P.PEG_D / 2 - 0.1)
            if overlap(pin, d) > TOL:
                bad.append((x, sgn * y))
        # and on the bracket's own screw hole
        if overlap(cyl_z(x, y, P.DECK_Z0 - P.BRACKET_T, P.DECK_Z0, P.PIVOT_PILOT_D / 2 - 0.1), hip) > TOL:
            bad.append((x, y, "bracket"))
    return bad


def check_riser():
    """Facts about the riser that the pairwise overlap check does not state."""
    from geom import cyl_z
    out = []
    items = robot()
    solid = {n: s for n, s, _, _ in items}
    posts = parts.riser_posts_xy()
    pins = [overlap(cyl_z(x, y, P.DECK_Z0 - 1, P.DECK_Z1 + 1, P.PEG_D / 2 - 0.1), solid["deck"])
            for x, y in posts]
    out.append("posts                    " + ("all 4 on open peg holes" if max(pins) < TOL
                                              else f"BLOCKED {pins}"))
    gap = _bb(solid["riser_tray"])[2] - _bb(solid["battery"])[5]
    out.append(f"battery top to tray      {gap:+.1f} mm with the battery flat on the deck")
    x0, x1 = -P.BATTERY_X - P.BATTERY[0] / 2, -P.BATTERY_X + P.BATTERY[0] / 2
    under = [(x, s * y) for x, y in P.MOUNT_POINTS for s in (-1, 1)
             if x0 < x < x1 and y < P.BATTERY[1] / 2]
    out.append(f"hip bracket screws under the battery: {under}")
    for kind, h in (("countersunk, sunk flush", 0.0), ("button head", 1.65),
                    ("pan head", 2.4), ("socket cap", 3.0)):
        out.append(f"  {kind:24s} battery top to tray {gap - h:+.2f} mm")
    pins = [overlap(cyl_z(x, y, P.DECK_Z0 - 1, P.DECK_Z1 + 1, P.PEG_D / 2 - 0.1), solid["deck"])
            for x, y in parts.battery_frame_pegs()]
    out.append("battery frame nubs       " + ("all 4 on open peg holes" if max(pins) < TOL
                                              else f"BLOCKED {pins}"))
    fb, bb = _bb(solid["battery_frame"]), _bb(solid["battery"])
    out.append(f"battery frame            {P.BATT_FIT} mm per side round the battery, "
               f"{P.BATT_FENCE_H:.0f} mm tall, {_bb(solid['riser_tray'])[2] - fb[5]:.1f} mm under the tray")
    nub = _bb(solid["riser_post_1"])[2] - P.DECK_Z0
    out.append(f"post nub                 {P.RISER_NUB_D} in a {P.PEG_D} hole, tip {nub:.1f} mm "
               f"short of the deck underside")
    into = P.RISER_SCREW[1] - P.RISER_WASHER[1] - P.RISER_T
    out.append(f"tray screws              4 x M2x{P.RISER_SCREW[1]:.0f} into a {P.RISER_HOLE_D} hole "
               f"{P.RISER_HOLE_L:.2f} deep: {into:.1f} mm in, {P.RISER_HOLE_L - into:.2f} mm spare, "
               f"{P.RISER_CLEAR - P.RISER_HOLE_L:.2f} mm solid above the nub")
    return out


def mass_report():
    items = robot()
    rows, m_tot, mx, my, mz = [], 0.0, 0.0, 0.0, 0.0
    fixed = {"battery": P.BATTERY_MASS, "esp32": P.ESP32_MASS, "boost": P.BOOST_MASS,
             "protoboard": P.BOARD_MASS, "mpu": P.MPU[2], "servo_header": P.SERVO_HEADER[2],
             "capacitor": P.CAP[2], "switch": P.SWITCH_MASS}
    for name, s, _, _ in items:
        base = name.split("_", 1)[-1]
        if base.endswith(("horn", "screws")):
            continue                      # counted in the servo mass
        if base.endswith("servo"):
            m = P.SG_MASS
        elif name in fixed:
            m = fixed[name]
        else:
            m = s.volume / 1000 * P.PRINT_DENSITY
        c = s.center()
        rows.append((name, round(m, 1)))
        m_tot += m
        mx, my, mz = mx + m * c.X, my + m * c.Y, mz + m * c.Z
    return rows, m_tot, (mx / m_tot, my / m_tot, mz / m_tot)


def report():
    lines = []
    w = lines.append
    w("== key dimensions (mm) ==")
    w(f"hip axis height      {P.HIP_Z:.1f}")
    w(f"knee axis height     {P.HIP_Z - P.LT:.1f}")
    w(f"ankle axis height    {P.HIP_Z - P.LT - P.LS:.1f}")
    w(f"thigh / shin length  {P.LT:.1f} / {P.LS:.1f}")
    w(f"deck top             {P.DECK_Z1:.1f}   deck {P.DECK_X1 - P.DECK_X0:.0f} x {2 * P.DECK_HALF_W:.0f}")
    w(f"ankle roll axis Y    +/-{P.Y_OFF + P.Y_A:.2f}")
    w(f"foot                 {P.FOOT_X1 - P.FOOT_X0:.0f} x {P.FOOT_W:.0f}, "
      f"Y {P.Y_OFF + P.FOOT_Y0:.1f}..{P.Y_OFF + P.FOOT_Y1:.1f}")
    w(f"overall width        {2 * (P.Y_OFF + P.Y_PL_OUT1):.1f}")

    w("\n== neutral-pose interference ==")
    hits = check_neutral()
    w("none" if not hits else "\n".join(f"  {a} x {b}: {v} mm^3" for a, b, v in hits))

    w(f"\n== joint ranges (left leg, collision-free, {STEP} degree steps) ==")
    for joint, lo, hi in (("hip", -90, 90), ("knee", -90, 90), ("ankle", -44, 44)):
        free, lo_hit, hi_hit = sweep(joint, lo, hi)
        lo_lim = (lo_hit[0] + STEP) if lo_hit[0] is not None else lo
        hi_lim = (hi_hit[0] - STEP) if hi_hit[0] is not None else hi
        w(f"{joint:6s} {lo_lim:+d} .. {hi_lim:+d}"
          f"   stops: {lo_hit[1][:2] if lo_hit[1] else '-'} / {hi_hit[1][:2] if hi_hit[1] else '-'}")

    w("\n== gait poses, every pair of solids ==")
    for name, kw in POSES.items():
        if name != "stand":
            h = check_pose(**kw)
            lift = min(_bb(s)[2] for n, s, _, _ in robot(payload=False, **kw) if n == "R_foot")
            low = min(_bb(s)[2] for _, s, _, _ in robot(payload=False, **kw))
            w(f"{name:7s} " + ("none" if not h else "; ".join(f"{a} x {b}: {v}" for a, b, v in h))
              + f"   lowest point {low:+.1f}, right foot clears the floor by {lift:.1f}")

    w("\n== install paths (first obstruction, mm of travel) ==")
    for label, hit in check_paths():
        w(f"{label:24s} " + ("clear" if hit is None else f"BLOCKED at {hit[0]} mm: {hit[1]} x {hit[2]}"))
    bad = check_mounts()
    w("hip bracket screw holes  " + ("all 8 on open peg holes" if not bad else f"BLOCKED {bad}"))

    w("\n== foot to opposite leg at +/-25 degrees ankle roll ==")
    fh = check_feet()
    w("none" if not fh else "\n".join(f"  {p}: {h}" for p, h in fh))

    w("\n== riser ==")
    for line in check_riser():
        w(line)

    rows, m, com = mass_report()
    w("\n== mass (g) ==")
    for n, v in rows:
        w(f"  {n:16s} {v:6.1f}")
    w(f"  {'TOTAL':16s} {m:6.1f}")
    w(f"centre of mass       X {com[0]:+.1f}  Y {com[1]:+.1f}  Z {com[2]:.1f}")
    foot_cx = (P.FOOT_X0 + P.FOOT_X1) / 2 + P.HIP_FORE
    w(f"foot centre X        {foot_cx:+.1f}  (foot spans {P.FOOT_X0 + P.HIP_FORE:+.1f}..{P.FOOT_X1 + P.HIP_FORE:+.1f})")

    # static numbers for the ankle-roll weight shift
    import math
    d = P.Y_OFF + P.Y_A                         # ankle axis from the centreline
    h = com[2] - (P.HIP_Z - P.LT - P.LS)        # CoM above the ankle axis
    inner = d - (P.Y_OFF + P.FOOT_Y0)           # ankle axis to the foot's inner edge
    w("\n== ankle-roll weight shift (static) ==")
    w(f"CoM is {d:.1f} inboard of and {h:.1f} above the stance ankle axis")
    for margin in (0, 5):
        need = d - inner + margin
        # lateral offset after leaning by a: d*cos(a) - h*sin(a) = d - need
        a = next(x / 10 for x in range(0, 450)
                 if d * math.cos(math.radians(x / 10)) - h * math.sin(math.radians(x / 10)) <= d - need)
        w(f"lean to put CoM {margin} mm inside the stance foot edge: {a:.1f} deg")
    w(f"stance ankle holding torque, worst case (no lean): {m / 1000 * d / 10:.2f} kg.cm "
      f"(SG90 stall 1.8 at 4.8 V)")
    return "\n".join(lines)


# ------------------------------------------------------------------ export
PLATE_GAP = 6.0   # between parts on the combined plate


def plate_layout(printed, gap=PLATE_GAP):
    """Arrange every part in three rows, corner of the plate at the origin.
    Returns [(name, solid)]. The thigh appears twice, a printed horn six times."""
    def turned(name):
        return Rot(0, 0, 90) * on_bed(printed[name])

    rows = [
        # the two feet share a column beside the deck
        [("deck", turned("deck")), [("foot_L", on_bed(printed["foot_L"])),
                                    ("foot_R", on_bed(printed["foot_R"]))]],
        [("thigh_1", on_bed(printed["thigh"])), ("thigh_2", on_bed(printed["thigh"])),
         ("hip_L", turned("hip_L")), ("hip_R", turned("hip_R"))],
        [("shin_L", on_bed(printed["shin_L"])), ("shin_R", on_bed(printed["shin_R"]))]
        + ([[(f"horn_{2 * c + r + 1}", on_bed(printed["horn"])) for r in range(2)]
            for c in range(3)] if "horn" in printed else []),
    ]
    placed, y = [], 0.0
    for row in rows:
        x, row_h = 0.0, 0.0
        for cell in row:
            column = cell if isinstance(cell, list) else [cell]
            cy, col_w = y, 0.0
            for name, s in column:
                b = s.bounding_box()
                placed.append((name, Pos(x - b.min.X, cy - b.min.Y, 0) * s))
                cy += b.size.Y + gap
                col_w = max(col_w, b.size.X)
            x += col_w + gap
            row_h = max(row_h, cy - gap - y)
        y += row_h + gap
    return placed


def export_all():
    stl, step, mesh = OUT / "stl", OUT / "step", OUT / "render"
    for d in (stl, step, mesh):
        d.mkdir(parents=True, exist_ok=True)

    printed = {
        "deck": parts.deck(),
        "hip_L": Rot(180, 0, 0) * parts.hip_bracket(),     # top plate on the bed
        "hip_R": Rot(180, 0, 0) * parts.hip_bracket().mirror(Plane.XZ),
        "thigh": Rot(0, -90, 0) * parts.thigh(),           # lying on a side face
        "shin_L": parts.shin(),
        "shin_R": parts.shin().mirror(Plane.XZ),
        "foot_L": parts.foot(),
        "foot_R": parts.foot().mirror(Plane.XZ),
    }
    if P.PRINTED_HORN:
        printed["horn"] = Rot(180, 0, 0) * parts.printed_horn()   # outer face on the bed
        printed["spline_test"] = parts.spline_test()
    printed["riser_tray"] = parts.riser_tray()
    printed["riser_post"] = Rot(180, 0, 0) * parts.riser_post()      # nub up
    printed["battery_frame"] = Rot(180, 0, 0) * parts.battery_frame()  # nubs up
    for name, s in printed.items():
        s = on_bed(s)
        export_stl(s, str(stl / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.2)
        export_step(s, str(step / f"{name}.step"))
    export_step(servo(), str(step / "sg90.step"))
    export_step(horn(), str(step / "sg90_horn_single.step"))
    if P.PRINTED_HORN:
        h = on_bed(printed["horn"])
        b = h.bounding_box()
        six = [Pos(c * (b.size.X + 4) - b.min.X, r * (b.size.Y + 4) - b.min.Y, 0) * h
               for c in range(3) for r in range(2)]
        export_stl(Compound(children=six), str(stl / "horns_x6.stl"),
                   tolerance=0.01, angular_tolerance=0.1)

    # the riser on its own plate: tray and four posts
    tray, post = printed["riser_tray"], on_bed(printed["riser_post"])
    tb, pd = tray.bounding_box(), P.RISER_POST_D
    riser = [("riser_tray", Pos(-tb.min.X, -tb.min.Y, 0) * tray)] + [
        (f"riser_post_{i + 1}", Pos(pd / 2 + i * (pd + 6), tb.size.Y + 6 + pd / 2, 0) * post)
        for i in range(4)]
    export_stl(Compound(children=[s for _, s in riser]), str(stl / "riser_set.stl"),
               tolerance=0.02, angular_tolerance=0.2)

    # one plate with the whole robot on it, every part in its print orientation
    plate = plate_layout({k: v for k, v in printed.items() if k != "spline_test" and not k.startswith(("riser", "battery"))})
    export_stl(Compound(children=[s for _, s in plate]), str(stl / "biped_all_parts.stl"),
               tolerance=0.02, angular_tolerance=0.2)
    d = mesh / "plate"
    d.mkdir(exist_ok=True)
    for old in d.glob("*.stl"):
        old.unlink()
    manifest = {}
    for name, s in plate:
        export_stl(s, str(d / f"{name}.stl"), tolerance=0.05, angular_tolerance=0.3)
        manifest[name] = ((0.90, 0.38, 0.05) if name[:4] in ("thig", "foot")
                          else (0.05, 0.50, 0.55) if name.startswith("horn")
                          else (0.62, 0.64, 0.67))
    (d / "colours.json").write_text(json.dumps(manifest, indent=1))

    for pose, kw in POSES.items():
        d = mesh / pose
        d.mkdir(exist_ok=True)
        items = robot(**kw)
        manifest = {}
        for name, s, colour, _ in items:
            export_stl(s, str(d / f"{name}.stl"), tolerance=0.05, angular_tolerance=0.3)
            manifest[name] = colour
        (d / "colours.json").write_text(json.dumps(manifest, indent=1))
        if pose == "stand":
            kids = []
            for name, s, colour, _ in items:
                s.label, s.color = name, Color(*colour)
                kids.append(s)
            export_step(Compound(label="sg90_biped", children=kids), str(step / "assembly.step"))


if __name__ == "__main__":
    if "--check" not in sys.argv:
        export_all()
    text = report()
    OUT.mkdir(exist_ok=True)
    (OUT / "report.txt").write_text(text + "\n")
    print(text)
