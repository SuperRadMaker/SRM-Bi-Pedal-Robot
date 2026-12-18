"""Printed parts. Leg parts are modelled for the LEFT leg in the leg-local
frame (see params.py) in the neutral, straight-leg pose."""
import math
from pathlib import Path

from build123d import Align, Cone, Plane, Pos, RectangleRounded, Rot, extrude

import params as P
from geom import box, cyl_x, cyl_y, cyl_z, frame, prism_xy, prism_xz, prism_yz
from sg90 import horn_cutter, spline_profile

Z_KNEE = -P.LT
Z_ANKLE = -P.LT - P.LS
Z_FOOT_TOP = Z_ANKLE - P.ANKLE_H
Z_FLOOR = Z_FOOT_TOP - P.FOOT_T


def _flip(s):
    """The shin and foot are laid out with the knee servo's long end to the rear,
    like the hip, then turned front to back. That puts the long end forward so
    the knee can fold the shin back a full 90 degrees."""
    return s.mirror(Plane.YZ)


def _pitch_tab_wall(z_axis, z_bot, z_top, front_chamfer_from=None):
    """Tab wall for a hip/knee servo: window for the body, pilots for its two screws."""
    x0, x1 = P.TABW_X0, P.TABW_X1
    pts = [(x0, z_bot), (x1, z_bot), (x1, z_top), (x0, z_top)]
    if front_chamfer_from is not None:
        # 45 degree underside so the unsupported front pad prints without support
        pts = [(x0, z_bot), (front_chamfer_from, z_bot),
               (x1, z_bot + (x1 - front_chamfer_from)), (x1, z_top), (x0, z_top)]
    wall = prism_xz([(x, z + z_axis) for x, z in pts], P.Y_TAB_W0, P.Y_TAB_W1)
    wall -= box(P.WIN_X0, P.WIN_X1, P.Y_TAB_W0 - 1, P.Y_TAB_W1 + 1,
                z_axis - P.WIN_Z, z_axis + P.WIN_Z)
    nd, nw = P.LEAD_NOTCH
    wall -= box(P.WIN_X0 - nd, P.WIN_X1 + nd, P.Y_TAB_W0 - 1, P.Y_TAB_W1 + 1,
                z_axis - nw / 2, z_axis + nw / 2)
    for s in (-1, 1):
        wall -= cyl_y(P.SV_CX + s * P.SG_HOLE_PITCH / 2, z_axis,
                      P.Y_TAB_W0 - 1, P.Y_TAB_W1 + 1, P.SERVO_PILOT_D / 2)
    return wall


def _pitch_pivot_wall(z_axis, z_base):
    """Pivot wall behind a hip/knee servo; the yoke's M3 screw turns in the bore."""
    lo, hi = sorted((z_axis, z_base))
    wall = box(-P.PIV_R, P.PIV_R, P.Y_PIV_W0, P.Y_PIV_W1, lo, hi)
    wall += cyl_y(0, z_axis, P.Y_PIV_W0, P.Y_PIV_W1, P.PIV_R)
    wall -= cyl_y(0, z_axis, P.Y_PIV_W0 - 1, P.Y_PIV_W1 + 1, P.PIVOT_BORE_D / 2)
    return wall


# ------------------------------------------------------------------ thigh
def thigh():
    """H-shaped yoke. The same part serves both legs (turn it 180 degrees about Z).

    Prints lying on a side face (X up) with no supports.
    """
    r = P.PLATE_R

    def plate(y0, y1):
        return (box(-r, r, y0, y1, Z_KNEE, 0)
                + cyl_y(0, 0, y0, y1, r) + cyl_y(0, Z_KNEE, y0, y1, r))

    inner = plate(P.Y_PL_IN0, P.Y_PL_IN1)
    outer = plate(P.Y_PL_OUT0, P.Y_PL_OUT1)
    zm = Z_KNEE / 2
    bridge = box(-r, r, P.Y_PL_IN0, P.Y_PL_OUT1, zm - P.BRIDGE_T / 2, zm + P.BRIDGE_T / 2)
    part = inner + outer + bridge

    for z, arm_dir in ((0, (0, 0, -1)), (Z_KNEE, (0, 0, 1))):
        part -= cyl_y(0, z, P.Y_PL_IN0 - 1, P.Y_PL_IN1 + 1, P.PIVOT_PILOT_D / 2)
        part -= frame((0, P.Y_PL_OUT0, z), arm_dir, (0, 1, 0)) * horn_cutter()
        part -= cyl_y(0, z, P.Y_PL_OUT0 - 1, P.Y_PL_OUT1 + 1, P.HORN_ACCESS_D / 2)
    return part


# ------------------------------------------------------------------- shin
def shin():
    """Holds the knee servo (axis Y) above the ankle servo (axis X).

    Prints as modelled (Z up) with no supports: the two ankle walls stand on
    the bed and the divider bridges between them.
    """
    zk, za = Z_KNEE, Z_ANKLE
    z_div1 = zk - P.WIN_Z            # underside of the knee servo
    z_div0 = z_div1 - P.DIV          # top of the ankle servo window
    z_bot = za - P.WIN_Z - P.STRIP

    part = _pitch_tab_wall(zk, -(P.WIN_Z + P.DIV), P.WIN_Z + P.STRIP,
                           front_chamfer_from=P.ATW_X1)
    part += _pitch_pivot_wall(zk, z_div1)
    part += box(P.ARW_X0, P.ATW_X1, P.Y_PIV_W0, P.Y_TAB_W1, z_div0, z_div1)

    # ankle tab wall: inner top corner is cut back to clear the thigh plate,
    # outer bottom corner is chamfered for roll clearance over the foot
    y0, y1, c = P.ATW_Y0, P.ATW_Y1, P.ANKLE_CHAMFER
    y_step = P.Y_PIV_W0 - 0.25
    z_step = zk - P.PLATE_R - 2.5
    tab = prism_yz([(y0, z_bot), (y1 - c, z_bot), (y1, z_bot + c), (y1, z_div1),
                    (y_step, z_div1), (y_step, z_step), (y0, z_step)], P.ATW_X0, P.ATW_X1)
    tab -= box(P.ATW_X0 - 1, P.ATW_X1 + 1,
               P.Y_A - P.SG_SHAFT_OFF - P.FIT, P.Y_A + (P.SG_L - P.SG_SHAFT_OFF) + P.FIT,
               za - P.WIN_Z, za + P.WIN_Z)
    nd, nw = P.LEAD_NOTCH
    tab -= box(P.ATW_X0 - 1, P.ATW_X1 + 1,
               P.Y_A - P.SG_SHAFT_OFF - P.FIT - nd, P.Y_A + (P.SG_L - P.SG_SHAFT_OFF) + P.FIT + nd,
               za - nw / 2, za + nw / 2)
    for s in (-1, 1):
        tab -= cyl_x(P.AV_CY + s * P.SG_HOLE_PITCH / 2, za,
                     P.ATW_X0 - 1, P.ATW_X1 + 1, P.SERVO_PILOT_D / 2)
    part += tab

    rear = box(P.ARW_X0, P.ARW_X1, P.Y_PIV_W0, P.Y_TAB_W1, z_bot, z_div1)
    rear -= cyl_x(P.Y_A, za, P.ARW_X0 - 1, P.ARW_X1 + 1, P.PIVOT_BORE_D / 2)
    part += rear
    return _flip(part)


# ------------------------------------------------------------------- foot
def foot():
    """Foot plate with a horn upright at the heel and a pivot upright at the toe
    (named front/rear below in the pre-flip layout). Prints flat."""
    za, zt = Z_ANKLE, Z_FOOT_TOP
    w, l = P.FOOT_W, P.FOOT_X1 - P.FOOT_X0
    plate = extrude(Pos(-(P.FOOT_X0 + P.FOOT_X1) / 2, P.FOOT_Y0 + w / 2, Z_FLOOR)
                    * RectangleRounded(l, w, P.FOOT_R), P.FOOT_T)
    ya0, ya1 = P.Y_A - P.UPR_HALF_W, P.Y_A + P.UPR_HALF_W

    def upright(x0, x1):
        return box(x0, x1, ya0, ya1, zt, za) + cyl_x(P.Y_A, za, x0, x1, P.UPR_HALF_W)

    front = upright(P.UPR_F_X0, P.UPR_F_X1)
    front -= frame((P.UPR_F_X0, P.Y_A, za), (0, 0, -1), (1, 0, 0)) * horn_cutter(
        extra_len=min(1.0, P.ANKLE_H - P.HORN_ARM_LEN))
    front -= cyl_x(P.Y_A, za, P.UPR_F_X0 - 1, P.UPR_F_X1 + 1, P.HORN_ACCESS_D / 2)
    rear = upright(P.UPR_R_X0, P.UPR_R_X1)
    rear -= cyl_x(P.Y_A, za, P.UPR_R_X0 - 1, P.UPR_R_X1 + 1, P.PIVOT_PILOT_D / 2)

    g, h = 8.0, 10.0
    heel = [(P.UPR_F_X1, zt), (P.UPR_F_X1 + g, zt), (P.UPR_F_X1, zt + h)]
    if P.HORN_SCREW_R:
        # two ribs on the heel side, with room between them for the horn screws and a driver
        ribs = (prism_xz(heel, P.Y_A - 6.0, P.Y_A - 3.5)
                + prism_xz(heel, P.Y_A + 3.5, P.Y_A + 6.0))
    else:
        ribs = prism_xz(heel, P.Y_A - 1.5, P.Y_A + 1.5)
    ribs += prism_xz([(P.UPR_R_X0, zt), (P.UPR_R_X0, zt + h), (P.UPR_R_X0 - g, zt)],
                     P.Y_A - 1.5, P.Y_A + 1.5)
    return _flip(plate + front + rear + ribs)


# ------------------------------------------------------------------ horns
def printed_horn():
    """3D-printed single-arm horn, a drop-in for the one in the servo bag but stouter, with
    two screw pilots in the arm. Same frame as sg90.horn(): origin at the centre of its outer
    face, arm along +X, hub toward -Z.

    Prints flat on its outer face, hub up, so every layer draws the spline socket in full.

    The hub is HORN_LIFT longer than the stock horn's, so pressed fully on it reaches down to
    0.5 mm above the turret and sits exactly where the plates expect it. The socket runs up to
    HORN_FLOOR below the outer face, so a spline taller than TowerPro's 3.3 mm cannot hold it up.
    """
    t, hh = P.HORN_ARM_T, P.HORN_HUB_H + P.HORN_LIFT
    lt = P.HORN_ARM_LEN - P.HORN_ARM_W1 / 2
    part = cyl_z(0, 0, -hh, 0, P.HORN_HUB_D / 2)
    part += prism_xy([(0, P.HORN_ARM_W0 / 2), (lt, P.HORN_ARM_W1 / 2),
                      (lt, -P.HORN_ARM_W1 / 2), (0, -P.HORN_ARM_W0 / 2)], -t, 0)
    part += cyl_z(lt, 0, -t, 0, P.HORN_ARM_W1 / 2)

    r_tip = P.SPLINE_SOCKET_D / 2
    part -= prism_xy(socket_profile(P.SPLINE_SOCKET_D), -hh - 1, -P.HORN_FLOOR)
    part -= Pos(0, 0, -hh - 0.01) * Cone(r_tip + 0.4, r_tip, 0.4,
                                          align=(Align.CENTER, Align.CENTER, Align.MIN))
    part -= cyl_z(0, 0, -hh - 1, 1, P.HORN_CENTRE_D / 2)
    for x in P.HORN_SCREW_R:
        part -= cyl_z(x, 0, -t - 1, 1, P.HORN_SCREW_PILOT_D / 2)
    return part


def socket_profile(d):
    """Spline socket outline, d across the tooth tips, teeth as deep as the servo's."""
    return spline_profile(d / 2, d / 2 - (P.SPLINE_OD - P.SPLINE_RD) / 2)


def spline_test():
    """Fit test for the horn's spline socket: one socket per size in SPLINE_TEST_D,
    left to right, marked with 1 to 6 dimples on the face that goes toward the servo.
    Prints flat in a few minutes, the same way up as the horns."""
    sizes = P.SPLINE_TEST_D
    pitch, w, t = 10.0, 15.0, P.HORN_HUB_H
    l = pitch * len(sizes)
    part = extrude(Pos(l / 2, w / 2, 0) * RectangleRounded(l, w, 2.0), t)
    for i, d in enumerate(sizes):
        x = pitch * (i + 0.5)
        pts = [(x + px, 5.5 + py) for px, py in socket_profile(d)]
        part -= prism_xy(pts, -1, t + 1)
        for k in range(i + 1):
            part -= cyl_z(x + (k - i / 2) * 1.5, 11.5, t - 0.6, t + 1, 0.5)
    return part


# ------------------------------------------------------------ hip bracket
def hip_bracket():
    """Left hip servo cradle, leg-local. Four posts take M3 screws from the deck.

    Prints upside down (top plate on the bed) with no supports. With P.HIP_BRACKET_STL set, the
    printed mesh in that file (print orientation, top plate on the bed) stands in for it, placed
    so its screws land on P.MOUNT_POINTS.
    """
    if P.HIP_BRACKET_STL:
        return _hip_from_stl(Path(__file__).resolve().parent / P.HIP_BRACKET_STL)
    return _hip_bracket_parametric()


def _hip_from_stl(path):
    from build123d import Mesher
    mesh = Mesher().read(str(path))[0]
    ref = Rot(180, 0, 0) * _hip_bracket_parametric()       # as it prints
    a, b = ref.bounding_box(), mesh.bounding_box()
    x0 = min(-x for x, _ in P.MOUNT_POINTS) + P.HIP_FORE - P.POST / 2 - 0.5      # the top plate's end, before the turn
    mesh = Pos(x0 - b.min.X, a.min.Y - b.min.Y, a.min.Z - b.min.Z) * mesh
    return Rot(180, 0, 0) * mesh


def _hip_bracket_parametric():
    top = P.HIP_DROP
    part = _pitch_tab_wall(0, -(P.WIN_Z + P.STRIP), top)
    part += _pitch_pivot_wall(0, top)
    h = P.POST / 2
    posts = [(x, y - P.Y_OFF) for x in P.MOUNT_X for y in P.MOUNT_Y]
    y0 = min(y for _, y in posts) - h
    part += box(P.MOUNT_X[0] - h - 0.5, P.MOUNT_X[1] + h + 0.5, y0, P.Y_TAB_W1,
                top, top + P.BRACKET_T)
    for x, y in posts:
        part += box(x - h, x + h, y - h, min(y + h, P.Y_TAB_W1), top - P.POST_DEPTH, top)
        part -= cyl_z(x, y, top - P.POST_DEPTH - 1, top + P.BRACKET_T + 1, P.PIVOT_PILOT_D / 2)
    return part


# ------------------------------------------------------------------- deck
def deck():
    """Flat pegboard deck, robot frame. Prints flat."""
    l, w = P.DECK_X1 - P.DECK_X0, 2 * P.DECK_HALF_W
    cx = (P.DECK_X0 + P.DECK_X1) / 2
    plate = extrude(Pos(cx, 0, P.DECK_Z0) * RectangleRounded(l, w, P.DECK_R), P.DECK_T)
    z0, z1 = P.DECK_Z0 - 1, P.DECK_Z1 + 1

    cuts = []      # (x0, x1, y0, y1) openings, used to keep peg holes clear of them
    sx, sy = P.STRAP_SLOT
    y_strap = P.BATTERY[1] / 2 + 1.5 + sy / 2
    for x in P.STRAP_X:
        for s in (-1, 1):
            cuts.append((x - sx / 2, x + sx / 2, s * y_strap - sy / 2, s * y_strap + sy / 2))
    nd, nw = P.NOTCH
    for x0, x1 in ((P.DECK_X0 - 1, P.DECK_X0 + nd), (P.DECK_X1 - nd, P.DECK_X1 + 1)):
        for s in (-1, 1):
            cuts.append((x0, x1, s * P.NOTCH_Y - nw / 2, s * P.NOTCH_Y + nw / 2))
    for x0, x1, y0, y1 in cuts:
        plate -= box(x0, x1, y0, y1, z0, z1)

    m = P.PEG_D / 2 + 1.5
    nx = int((min(-P.DECK_X0, P.DECK_X1) - 5) // P.PEG_PITCH)
    ny = int((P.DECK_HALF_W - 5) // P.PEG_PITCH)
    for i in range(-nx, nx + 1):
        for j in range(-ny, ny + 1):
            x, y = i * P.PEG_PITCH, j * P.PEG_PITCH
            if any(a - m < x < b + m and c - m < y < d + m for a, b, c, d in cuts):
                continue
            plate -= cyl_z(x, y, z0, z1, P.PEG_D / 2)
    return plate


# ------------------------------------------------------------------ riser
def riser_posts_xy():
    return [(sx * P.RISER_POST_X, sy * P.RISER_POST_Y) for sx in (-1, 1) for sy in (-1, 1)]


def riser_post():
    """Riser post, standing on Z = 0. A nub below pushes into a peg hole; a blind 2.2 mm hole
    from the top, 3/4 of the way down, takes the M2 that holds the tray. Print four, upside down
    with the nub up."""
    r, l, c = P.RISER_NUB_D / 2, P.RISER_NUB_L, 0.4
    nub = (cyl_z(0, 0, -l + c, 0, r)
           + Pos(0, 0, -l) * Cone(r - c, r, c, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    top = P.RISER_CLEAR
    post = cyl_z(0, 0, 0, top, P.RISER_POST_D / 2) + nub
    return post - cyl_z(0, 0, top - P.RISER_HOLE_L, top + 1, P.RISER_HOLE_D / 2)


def riser_tray():
    """Protoboard tray, underside at Z = 0, centred on X = Y = 0. Prints as modelled, no
    supports."""
    bx, by, bt = P.BOARD
    ix, iy = bx / 2 + P.BOARD_FIT, by / 2 + P.BOARD_FIT       # inside of the lips
    ox, oy = ix + P.RISER_LIP, iy + P.RISER_LIP
    t, zb = P.RISER_T, P.RISER_T + P.BOARD_LIFT               # floor top, board underside
    z_lip = zb + bt + 0.6
    part = extrude(RectangleRounded(2 * ox, 2 * oy, 3.0), t)

    ear = 5.5
    for x, y in riser_posts_xy():
        s = 1 if y > 0 else -1
        part += box(x - ear, x + ear, min(s * (oy - 4), y), max(s * (oy - 4), y), 0, t)
        part += cyl_z(x, y, 0, t, ear)
        part -= cyl_z(x, y, -1, t + 1, P.RISER_EAR_D / 2)

    # corner pads under the board and lips around it, all cut to the floor's own outline so
    # nothing hangs past it
    pad, run = 6.0, 9.0        # pad size, and how far the lips run from a corner
    outline = extrude(RectangleRounded(2 * ox, 2 * oy, 3.0), z_lip)
    lips = outline - box(-ix, ix, -iy, iy, -1, z_lip + 1)
    pads = outline & box(-ox, ox, -oy, oy, 0, zb)
    for sx in (-1, 1):
        for sy in (-1, 1):
            def corner(dx, dy):
                return box(min(sx * (ox + 1), sx * dx), max(sx * (ox + 1), sx * dx),
                           min(sy * (oy + 1), sy * dy), max(sy * (oy + 1), sy * dy), -1, z_lip + 1)
            part += lips & corner(ix - run, iy - run)
            part += pads & corner(bx / 2 - pad, by / 2 - pad)
    # narrow ledges at the middle of each edge, so pressing a plug in does not bow the board
    for s in (-1, 1):
        part += box(-8, 8, min(s * 23.0, s * iy), max(s * 23.0, s * iy), t - 0.5, zb)
        part += box(min(s * 32.5, s * ix), max(s * 32.5, s * ix), -6, 6, t - 0.5, zb)

    # screw pilots, blind: 2.6 mm of plastic stays between a screw tip and the battery
    r, play = P.BOARD_SCREW_PILOT_D / 2, P.BOARD_HOLE_PLAY
    z0 = zb - 4.4
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * P.BOARD_HOLES[0] / 2, sy * P.BOARD_HOLES[1] / 2
            part -= box(x - r, x + r, y - play, y + play, z0, zb + 1)
            part -= cyl_z(x, y - play, z0, zb + 1, r) + cyl_z(x, y + play, z0, zb + 1, r)

    return part


# ---------------------------------------------------------- battery frame
def _peg_nub(x, y, d=None):
    """Nub hanging below Z = 0 at (x, y), sized to push snugly into a peg hole."""
    r, l, c = (d or P.RISER_NUB_D) / 2, P.RISER_NUB_L, 0.4
    return (cyl_z(x, y, -l + c, 0, r)
            + Pos(x, y, -l) * Cone(r - c, r, c, align=(Align.CENTER, Align.CENTER, Align.MIN)))


def battery_frame_pegs():
    (sx, sy), (fx, fy) = P.BATT_SIDE_PEG, P.BATT_FRONT_PEG
    return [(sx, -sy), (sx, sy), (fx, -fy), (fx, fy)]


def battery_frame():
    """Fence around the battery, robot frame with Z = 0 on the deck top. Four nubs push into peg
    holes. Prints upside down, nubs up; the low middles of the end walls are 20 mm bridges."""
    bx, by, _ = P.BATTERY
    f, w, h = P.BATT_FIT, P.BATT_WALL, P.BATT_FENCE_H
    x0, x1 = P.BATTERY_X - bx / 2 - f, P.BATTERY_X + bx / 2 + f
    y1 = by / 2 + f
    part = box(x0 - w, x1 + w, -y1 - w, y1 + w, 0, h)
    (sx, sy), (fx, fy) = P.BATT_SIDE_PEG, P.BATT_FRONT_PEG
    for s in (-1, 1):
        part += box(sx - 3, sx + 3, min(s * y1, s * sy), max(s * y1, s * sy), 0, h)
        part += cyl_z(sx, s * sy, 0, h, 3)
        part += cyl_z(fx, s * fy, 0, h, 2.4)
    part -= box(x0, x1, -y1, y1, -1, h + 1)
    g = P.BATT_LEAD_GAP
    for xa, xb in ((x0 - w - 1, x0 + 0.01), (x1 - 0.01, x1 + w + 3)):
        part -= box(xa, xb, -g / 2, g / 2, P.BATT_BRIDGE_H, h + 1)
    for x, y in battery_frame_pegs():
        part += _peg_nub(x, y)
    return part

