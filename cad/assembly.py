"""Places parts and servos into a full robot, posed by joint angles.

Joint angles are in degrees, zero = standing straight:
  hip   + swings the thigh forward
  knee  + folds the shin back (human-like flexion)
  ankle + rolls the sole to face outward (the body leans over that foot)
"""
from build123d import Location, Plane, Pos, Rot

import params as P
import parts
from geom import about, box, cyl_z, frame
from sg90 import horn, horn_screws, servo

BLUE, WHITE = (0.05, 0.20, 0.70), (0.90, 0.90, 0.86)
ORANGE, GREY, DARK = (0.90, 0.38, 0.05), (0.62, 0.64, 0.67), (0.08, 0.08, 0.10)
LIGHT = (0.80, 0.81, 0.83)
GREEN, SILVER = (0.05, 0.35, 0.18), (0.42, 0.44, 0.48)
TEAL, STEEL = (0.05, 0.50, 0.55), (0.30, 0.31, 0.33)
RISER, BOARD_GREEN = (0.55, 0.22, 0.60), (0.02, 0.22, 0.10)
HORN_COLOUR = TEAL if P.PRINTED_HORN else WHITE

_cache = {}


def _part(name):
    if name not in _cache:
        _cache[name] = {
            "thigh": parts.thigh, "shin": parts.shin, "foot": parts.foot, "deck": parts.deck,
            "hip_bracket": parts.hip_bracket,
            "riser_tray": parts.riser_tray, "riser_post": parts.riser_post,
            "battery_frame": parts.battery_frame,
            # the spline turns with the horn, so the servo body is placed without it
            "servo": lambda: servo(shaft=False),
            "servo_bare": lambda: servo(lead=False, shaft=False),
            "horn": parts.printed_horn if P.PRINTED_HORN else horn,
            "horn_screws": horn_screws,
        }[name]()
    return _cache[name]


def _pitch_servo(z, long_end=-1, kind="servo"):
    """Hip/knee servo, shaft along +Y. long_end is the X direction its long end faces."""
    return frame((0, 0, z), (-long_end, 0, 0), (0, 1, 0)) * _part(kind)


def _ankle_servo(kind="servo"):
    """Shaft toward the heel (-X), short end toward the centreline."""
    return frame((-P.X_B, P.Y_A, parts.Z_ANKLE), (0, -1, 0), (-1, 0, 0)) * _part(kind)


def _horn(origin, arm_dir, axis_dir, what="horn"):
    return frame(origin, arm_dir, axis_dir) * _part(what)


def leg_items(hip=0.0, knee=0.0, ankle=0.0, servo_kind="servo"):
    """Left leg in the leg-local frame. Returns [(name, solid, colour, group)] and
    the Location of the foot relative to its neutral pose."""
    k = servo_kind
    zk, za = parts.Z_KNEE, parts.Z_ANKLE
    t_thigh = about((0, 0, 0), "y", -hip)
    t_shin = t_thigh * about((0, 0, zk), "y", knee)
    t_foot = t_shin * about((0, P.Y_A, za), "x", ankle)
    # (name, moves with, origin, arm direction, shaft direction) for each horn
    horns = [
        ("hip", t_thigh, (0, P.Y_HORN_TOP, 0), (0, 0, -1), (0, 1, 0), "thigh"),
        ("knee", t_thigh, (0, P.Y_HORN_TOP, zk), (0, 0, 1), (0, 1, 0), "thigh"),
        ("ankle", t_foot, (-P.X_B - P.Y_HORN_TOP, P.Y_A, za), (0, 0, -1), (-1, 0, 0), "foot"),
    ]
    items = [
        ("hip_bracket", _part("hip_bracket").mirror(Plane.YZ), GREY, "body"),   # the other side's, turned round
        ("hip_servo", _pitch_servo(0, long_end=1, kind=k), BLUE, "body"),
        ("thigh", t_thigh * _part("thigh"), ORANGE, "thigh"),
        ("shin", t_shin * _part("shin"), GREY, "shin"),
        ("knee_servo", t_shin * _pitch_servo(zk, long_end=1, kind=k), BLUE, "shin"),
        ("ankle_servo", t_shin * _ankle_servo(k), BLUE, "shin"),
        ("foot", t_foot * _part("foot"), ORANGE, "foot"),
    ]
    for joint, t, origin, arm, axis, group in horns:
        items.append((f"{joint}_horn", t * _horn(origin, arm, axis), HORN_COLOUR, group))
        if P.HORN_SCREW_R:
            items.append((f"{joint}_horn_screws", t * _horn(origin, arm, axis, "horn_screws"),
                          STEEL, group))
    return items, t_foot


def payload_items():
    z = P.DECK_Z1
    bx, by, bz = P.BATTERY
    ex, ey, ez = P.ESP32
    mx, my, mz = P.BOOST
    zb = z + P.RISER_CLEAR + P.RISER_T + P.BOARD_LIFT      # protoboard underside
    zt = zb + P.BOARD[2]
    (ux, uy), (ul, uw, uh), _ = P.MPU
    (hx, hy), (hl, hw, hh), _ = P.SERVO_HEADER
    (cx, cy), (cd, ch), _ = P.CAP
    sx, sy, sz = P.SWITCH
    return [
        ("protoboard", box(-P.BOARD[0] / 2, P.BOARD[0] / 2, -P.BOARD[1] / 2, P.BOARD[1] / 2, zb, zt),
         BOARD_GREEN, "body"),
        ("mpu", box(ux - ul / 2, ux + ul / 2, uy - uw / 2, uy + uw / 2, zt + 2.5, zt + 2.5 + uh),
         BLUE, "body"),
        ("servo_header", box(hx - hl / 2, hx + hl / 2, hy - hw / 2, hy + hw / 2, zt, zt + hh),
         DARK, "body"),
        ("capacitor", cyl_z(cx, cy, zt, zt + ch, cd / 2), DARK, "body"),
        ("battery", box(P.BATTERY_X - bx / 2, P.BATTERY_X + bx / 2, -by / 2, by / 2, z, z + bz),
         SILVER, "body"),
        ("esp32", box(P.ESP32_POS[0] - ex / 2, P.ESP32_POS[0] + ex / 2,
                      P.ESP32_POS[1] - ey / 2, P.ESP32_POS[1] + ey / 2,
                      zt + P.ESP32_LIFT, zt + P.ESP32_LIFT + ez),
         GREEN, "body"),
        ("boost", box(P.BOOST_POS[0] - mx / 2, P.BOOST_POS[0] + mx / 2,
                      P.BOOST_POS[1] - my / 2, P.BOOST_POS[1] + my / 2, zt, zt + mz),
         DARK, "body"),
        ("switch", box(-P.BOARD[0] / 2 - P.BOARD_FIT - sx, -P.BOARD[0] / 2 - P.BOARD_FIT, P.SWITCH_Y - sy / 2, P.SWITCH_Y + sy / 2,
                       zb - P.BOARD_LIFT, zb - P.BOARD_LIFT + sz),   # stands on the tray's rim
         DARK, "body"),
    ] + clip_items()


def clip_items():
    """The servo-lead clips over the two front cable notches: a bridge on the deck with a comb of
    fingers standing up, the leads dropping through the notch between them."""
    cl, cw, fh, fw = P.CLIP
    z = P.DECK_Z1
    out = []
    for s, side in ((1, "L"), (-1, "R")):
        x1, x0 = P.DECK_X1, P.DECK_X1 - cl
        y0, y1 = s * P.NOTCH_Y - cw / 2, s * P.NOTCH_Y + cw / 2
        c = box(x0, x1, y0, y1, z, z + 1.5)
        for i in range(P.CLIP_FINGERS):
            y = y0 + fw / 2 + i * (cw - fw) / (P.CLIP_FINGERS - 1)
            c += box(x1 - 3, x1, y - fw / 2, y + fw / 2, z, z + fh)
        out.append((f"cable_clip_{side}", c, RISER, "body"))
    return out


def riser_screws():
    """The four M2x10 that hold the tray to its posts, each with a washer under its head.
    Shanks drawn at 2.0, just inside the 2.2 hole."""
    z_top = P.DECK_Z1 + P.RISER_CLEAR + P.RISER_T
    (hd, hh), (wd, wt) = P.RISER_SCREW_HEAD, P.RISER_WASHER
    out = None
    for x, y in parts.riser_posts_xy():
        s = (cyl_z(x, y, z_top + wt - P.RISER_SCREW[1], z_top + wt, P.RISER_SCREW[0] / 2)
             + cyl_z(x, y, z_top, z_top + wt, wd / 2)
             + cyl_z(x, y, z_top + wt, z_top + wt + hh, hd / 2))
        out = s if out is None else out + s
    return out


def riser_items():
    z = P.DECK_Z1
    items = [(f"riser_post_{i + 1}", Pos(x, y, z) * _part("riser_post"), RISER, "body")
             for i, (x, y) in enumerate(parts.riser_posts_xy())]
    items.append(("riser_tray", Pos(0, 0, z + P.RISER_CLEAR) * _part("riser_tray"), RISER, "body"))
    items.append(("riser_screws", riser_screws(), STEEL, "body"))
    items.append(("battery_frame", Pos(0, 0, z) * _part("battery_frame"), RISER, "body"))
    return items


def robot(left=(0, 0, 0), right=(0, 0, 0), stance=None, payload=True):
    """Whole robot in the robot frame. Returns [(name, solid, colour, group)].

    stance="L" or "R" re-seats the robot so that foot is flat on the floor.
    """
    place = Pos(P.HIP_FORE, P.Y_OFF, P.HIP_Z)
    items = [("deck", _part("deck"), LIGHT, "body")] + riser_items()
    if payload:
        items += payload_items()
    items = [(n, Rot(0, 0, P.BODY_TURN) * s, c, g) for n, s, c, g in items]     # the USB end to the back
    feet = {}
    for side, pose in (("L", left), ("R", right)):
        leg, t_foot = leg_items(*pose)
        for name, solid, colour, group in leg:
            solid = place * solid
            if side == "R":
                solid = solid.mirror(Plane.XZ)
            items.append((f"{side}_{name}", solid, colour, f"{side}_{group}" if group != "body" else group))
        feet[side] = place * t_foot * place.inverse()
    if stance:
        t = feet[stance]
        if stance == "R":
            # the right leg is a mirror image: reflect its foot transform through XZ
            t = Location(Plane(origin=_mirror_pt(t.position), x_dir=_mirror_vec(t, (1, 0, 0)),
                               z_dir=_mirror_vec(t, (0, 0, 1))))
        inv = t.inverse()
        items = [(n, inv * s, c, g) for n, s, c, g in items]
    return items


def _mirror_pt(v):
    return (v.X, -v.Y, v.Z)


def _mirror_vec(loc, axis):
    """Image of a unit axis under loc, then reflected through the XZ plane (conjugated)."""
    ax = (axis[0], -axis[1], axis[2])
    o = loc * Pos(0, 0, 0)
    p = loc * Pos(*ax)
    d = p.position - o.position
    return (d.X, -d.Y, d.Z)
