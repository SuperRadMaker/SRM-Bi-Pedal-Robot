"""Parametric SG90 micro servo and its single-arm horn.

Canonical frame: origin on the shaft axis at the bottom of the case, shaft
along +Z, long end of the body toward -X.
"""
import math

from build123d import Align, Cylinder, Pos

import params as P
from geom import box, cyl_z, prism_xy

_MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def spline_profile(r_tip, r_root, teeth=P.SPLINE_TEETH):
    """Outline of a serrated spline: points alternate between the tip and root radii."""
    return [((r_tip if i % 2 == 0 else r_root) * math.cos(math.pi * i / teeth),
             (r_tip if i % 2 == 0 else r_root) * math.sin(math.pi * i / teeth))
            for i in range(2 * teeth)]


def servo(lead=True, shaft=True):
    """shaft=False leaves the output spline off. The assembly does that: the spline turns
    with the horn, so it belongs to the horn's side of the joint, and the horn hides it."""
    x0, x1 = -(P.SG_L - P.SG_SHAFT_OFF), P.SG_SHAFT_OFF
    cx = (x0 + x1) / 2
    hw = P.SG_W / 2
    body = box(x0, x1, -hw, hw, 0, P.SG_H)

    tabs = box(cx - P.SG_TAB_SPAN / 2, cx + P.SG_TAB_SPAN / 2, -hw, hw,
               P.SG_TAB_Z, P.SG_TAB_Z + P.SG_TAB_T)
    for s in (-1, 1):
        hx = cx + s * P.SG_HOLE_PITCH / 2
        tabs -= cyl_z(hx, 0, P.SG_TAB_Z - 1, P.SG_TAB_Z + P.SG_TAB_T + 1, P.SG_HOLE_D / 2)
        # the holes are open slots toward the tab tip
        tabs -= box(min(hx, hx + s * 5), max(hx, hx + s * 5), -0.6, 0.6,
                    P.SG_TAB_Z - 1, P.SG_TAB_Z + P.SG_TAB_T + 1)

    top = P.SG_H
    turret = cyl_z(0, 0, top, top + P.SG_TURRET_H, P.SG_TURRET_D / 2)
    bump = cyl_z(-P.SG_BUMP_OFF, 0, top, top + P.SG_TURRET_H, P.SG_BUMP_D / 2)
    web = box(-P.SG_BUMP_OFF, 0, -P.SG_BUMP_D / 2, P.SG_BUMP_D / 2, top, top + P.SG_TURRET_H)
    # lead exits the end face under the shaft, at the seam of the bottom cap
    stub = box(x1, x1 + 4.0, -P.SG_LEAD_W / 2, P.SG_LEAD_W / 2, *P.SG_LEAD_Z)
    part = body + tabs + turret + bump + web
    if shaft:
        z = top + P.SG_TURRET_H
        part += prism_xy(spline_profile(P.SPLINE_OD / 2, P.SPLINE_RD / 2), z, z + P.SG_SHAFT_H)
    return part + stub if lead else part


def horn():
    """Single-arm horn from the servo bag. Origin at the centre of its outer face,
    arm along +X, hub toward -Z."""
    hub = Pos(0, 0, -P.HORN_HUB_H) * Cylinder(P.HORN_HUB_D / 2, P.HORN_HUB_H, align=_MIN)
    lt = P.HORN_ARM_LEN - P.HORN_ARM_W1 / 2
    arm = prism_xy([(0, P.HORN_ARM_W0 / 2), (lt, P.HORN_ARM_W1 / 2),
                    (lt, -P.HORN_ARM_W1 / 2), (0, -P.HORN_ARM_W0 / 2)], -P.HORN_ARM_T, 0)
    tip = cyl_z(lt, 0, -P.HORN_ARM_T, 0, P.HORN_ARM_W1 / 2)
    # spline socket, deep enough to seat on the shaft at HORN_TOP_OFF
    seat = P.HORN_TOP_OFF - P.HORN_HUB_H
    socket = cyl_z(0, 0, -P.HORN_HUB_H - 1, -P.HORN_HUB_H + P.SG_SHAFT_H - seat + 0.2,
                   P.SG_SHAFT_D / 2 + 0.05)
    return hub + arm + tip - socket


def horn_cutter(depth=None, channel=10.0, extra_len=1.0):
    """Recess for the horn. Origin at the mouth of the recess on the shaft axis,
    cutting toward +Z; arm along +X, hub-wide entry channel along -X.
    Also cuts the clearance holes for the horn screws through the plate floor."""
    depth = P.RECESS if depth is None else depth
    c = P.HORN_FIT
    r = P.HORN_HUB_D / 2 + c
    lt = P.HORN_ARM_LEN - P.HORN_ARM_W1 / 2 + extra_len
    w0, w1 = P.HORN_ARM_W0 / 2 + c, P.HORN_ARM_W1 / 2 + c
    z0, z1 = -0.01, depth
    cut = cyl_z(0, 0, z0, z1, r)
    cut += box(-channel, 0, -r, r, z0, z1)
    cut += prism_xy([(0, w0), (lt, w1), (lt, -w1), (0, -w0)], z0, z1)
    cut += cyl_z(lt, 0, z0, z1, w1)
    for x in P.HORN_SCREW_R:
        cut += cyl_z(x, 0, z0, depth + P.PLATE_FLOOR + 1, P.HORN_SCREW_CLEAR_D / 2)
    return cut


def horn_screws():
    """The two screws that hold a printed horn to its plate, in the horn's frame.
    Shanks are drawn at the pilot size, so they sit in the horn without overlapping it."""
    d, h = P.HORN_SCREW_HEAD
    zf = P.PLATE_FLOOR
    out = None
    for x in P.HORN_SCREW_R:
        s = (cyl_z(x, 0, zf - P.HORN_SCREW[1], zf, P.HORN_SCREW_PILOT_D / 2 - 0.05)
             + cyl_z(x, 0, zf, zf + h, d / 2))
        out = s if out is None else out + s
    return out
