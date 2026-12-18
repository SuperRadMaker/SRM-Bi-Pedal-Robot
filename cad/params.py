"""All dimensions for the SG90 biped, in millimetres.

Frame: X forward, Y left, Z up. Floor is Z = 0.
"Leg-local" frame: origin on the hip axis at the plane of the pitch servos'
bottom faces, Y increasing outward toward the horn side. Parts are modelled
for the LEFT leg and mirrored for the right.

SG90 values marked A-F are the manufacturer's dimension table
(towerpro.com.tw, SG90): A 30.3, B 22.7, C 27, D 12.2, E 32.3, F 17.
The rest are not in the documentation and are typical measured values.
Adjust any of them to your own servos and horns; every part re-fits.
"""

# ---------------------------------------------------------------- SG90 servo
SG_L = 22.7          # B: body length
SG_W = 12.2          # D: body width
SG_H = 22.7          # bottom of case to top of case (not the turret)
SG_TAB_SPAN = 32.3   # E: tip to tip across the mounting tabs
SG_TAB_T = 2.5       # tab thickness
SG_TAB_Z = 17.0      # F: bottom of case to underside of tabs (KEY mounting datum)
SG_HOLE_PITCH = 27.6 # between the two mounting holes
SG_HOLE_D = 2.0
SG_SHAFT_OFF = 6.0   # shaft axis to the near end of the body
SG_TURRET_D = 11.8
SG_TURRET_H = 4.3    # top of case to top of turret; SG_H + this = C (27.0)
SG_BUMP_D = 5.0      # small idler-gear boss next to the turret
SG_BUMP_OFF = 6.5
SG_SHAFT_D = 4.8     # 21-tooth spline
SG_SHAFT_H = 3.3     # above the turret; C + this = A (30.3)
SG_LEAD_Z = (4.5, 5.7)   # lead exits the shaft-end face this far above the bottom
SG_LEAD_W = 3.6
SG_MASS = 10.5       # g, with lead and horn (bare servo is 9 g)

# Output spline: 21 teeth on every SG90 seen so far, but the diameter varies by maker
# (4.8 to 4.9 is usual), and a printer draws small holes undersize, so the printed socket
# size comes from the spline test (SPLINE_SOCKET_D below), not from these.
SPLINE_TEETH = 21
SPLINE_OD = SG_SHAFT_D   # over the teeth
SPLINE_RD = 4.25         # at the roots

# ------------------------------------------------------------------ horns
# True: 3D-printed horns (parts.printed_horn), screwed to the leg plates.
# False: the single-arm horn from the servo bag. Every part re-fits either way.
PRINTED_HORN = True

if PRINTED_HORN:
    HORN_HUB_D = 8.4
    HORN_HUB_H = 4.0
    HORN_TOP_OFF = 4.5   # turret top to the outer face of the horn, seated
    HORN_ARM_T = 2.5
    HORN_ARM_W0 = 7.0    # arm width at the hub
    HORN_ARM_W1 = 6.0    # arm width at the tip
    HORN_ARM_LEN = 16.5  # shaft axis to the tip of the arm
    HORN_SCREW_R = (8.5, 13.0)   # screws through the plate into the arm, from the shaft axis
else:
    HORN_HUB_D = 7.0
    HORN_HUB_H = 4.0
    HORN_TOP_OFF = 4.5
    HORN_ARM_T = 1.5
    HORN_ARM_W0 = 5.6
    HORN_ARM_W1 = 4.0
    HORN_ARM_LEN = 16.5
    HORN_SCREW_R = ()

# Extra room between each servo and its horn-side plate. The first printed horns rode 2 mm
# high on the spline and the servo plus horn bowed the plates out (2026-11-24), so every
# horn-side plate sits this much further out, and the printed horn's hub is this much longer
# with a deeper socket, so pressed fully on it fills the room. A stock horn just rides high.
HORN_LIFT = 2.0

# Printed spline socket, across the tooth tips as modelled. The spline test said 5.6 on the original
# printer; print spline_test.stl and use your own best fit. The first horns had 4.9 and rode 2 mm high.
SPLINE_SOCKET_D = 5.6
SPLINE_TEST_D = (5.3, 5.4, 5.5, 5.6, 5.7, 5.8)   # one socket each on the test bar
HORN_CENTRE_D = 2.3      # for the short screw from the servo bag that goes into the shaft
HORN_FLOOR = 1.0         # printed horn: solid under the centre screw head; the socket stops here
HORN_SCREW = (2.0, 5.0)  # M2 x 5 self-tapping pan head, two per horn
HORN_SCREW_PILOT_D = 1.6 # in the horn arm
HORN_SCREW_CLEAR_D = 2.4 # in the plate
HORN_SCREW_HEAD = (3.8, 1.4)   # diameter, height

# ------------------------------------------------------------ print/fit
FIT = 0.2            # per-side clearance around a servo body
HORN_FIT = 0.25      # per-side clearance around a horn in its recess
GAP = 0.5            # running clearance between moving faces
RECESS = HORN_ARM_T + 0.1    # horn recess depth
PLATE_FLOOR = 1.4    # plate left over the horn, under the screw heads
HORN_PLATE = RECESS + PLATE_FLOOR   # yoke plate / foot upright on the horn side
SERVO_PILOT_D = 1.6  # for the self-tapping screws supplied with the servo
PIVOT_PILOT_D = 2.7  # M3 threads into this (yoke / foot upright)
PIVOT_BORE_D = 3.3   # M3 runs free in this (cradle wall)
HORN_ACCESS_D = 5.0  # screwdriver / screw head access to the horn screw
LEAD_NOTCH = (1.2, 4.2)  # relief at both ends of a servo window so the lead can pass

WALL = 3.0           # tab walls
PIV_WALL = 4.5       # pivot walls (plate 3 + gap 0.5 + 4.5 = M3x8)
PLATE = 3.0          # yoke plates and foot uprights
STRIP = 2.5          # material left below a servo window
DIV = 2.4            # divider between the knee and ankle servos
PAD = 1.0            # wall margin past the servo tab tips
PIV_R = 7.0          # pivot wall radius
PLATE_R = 6.5        # yoke plate half width / end radius

# ------------------------------------------------------------- leg layout
LT = 40.0            # hip axis to knee axis
LS = SG_W + 2 * FIT + DIV          # knee axis to ankle axis (15.0)
ANKLE_H = 18.0       # ankle axis above the top of the foot plate
FOOT_T = 3.0
HIP_DROP = 8.0       # hip axis below the underside of the hip bracket's top plate
DECK_T = 3.0
LEG_GAP = 38.0       # clear space between the two legs at the centreline
BRIDGE_T = 4.0       # thigh yoke cross bar

# Leg-local Y stations
Y_PIV_W0 = -(GAP + PIV_WALL)       # -5.0  pivot wall
Y_PIV_W1 = -GAP                    # -0.5
Y_PL_IN1 = Y_PIV_W0 - GAP          # -5.5  inner (pivot) yoke plate
Y_PL_IN0 = Y_PL_IN1 - PLATE        # -8.5
Y_TAB_W1 = SG_TAB_Z                # 17.0  tab wall, tabs sit on this face
Y_TAB_W0 = Y_TAB_W1 - WALL         # 14.0
Y_TURRET = SG_H + SG_TURRET_H      # 27.0
Y_HORN_TOP = Y_TURRET + HORN_TOP_OFF + HORN_LIFT   # 33.5
Y_PL_OUT0 = Y_HORN_TOP - RECESS    # 30.9  outer (horn) yoke plate
Y_PL_OUT1 = Y_PL_OUT0 + HORN_PLATE # 34.9

# Pitch servo (hip, knee) footprint in leg-local X, long end pointing back
SV_X0 = -(SG_L - SG_SHAFT_OFF)     # -16.7
SV_X1 = SG_SHAFT_OFF               #   6.0
SV_CX = (SV_X0 + SV_X1) / 2        #  -5.35
WIN_X0 = SV_X0 - FIT
WIN_X1 = SV_X1 + FIT
WIN_Z = SG_W / 2 + FIT             # 6.3
TABW_X0 = SV_CX - SG_TAB_SPAN / 2 - PAD   # -22.5
TABW_X1 = SV_CX + SG_TAB_SPAN / 2 + PAD   #  11.8

# Shin and foot X values below are in their build layout (knee servo long end
# to the rear, ankle shaft forward). parts.py turns both parts front to back,
# so on the robot the knee's long end faces forward and the ankle horn is at
# the heel.
Y_A = Y_PL_IN0 + SG_TAB_SPAN / 2 - (SG_L / 2 - SG_SHAFT_OFF) + PAD   # 3.3 ankle axis
X_B = WIN_X1 - SG_TAB_Z            # -10.8  bottom face of the ankle servo
ATW_X1 = X_B + SG_TAB_Z            # ankle tab wall (front face)
ATW_X0 = ATW_X1 - WALL
ARW_X0 = TABW_X0                   # ankle rear pivot wall
ARW_X1 = ARW_X0 + PIV_WALL
AV_CY = Y_A + (SG_L / 2 - SG_SHAFT_OFF)   # ankle servo body centre
ATW_Y0 = AV_CY - SG_TAB_SPAN / 2 - PAD
ATW_Y1 = AV_CY + SG_TAB_SPAN / 2 + PAD
ANKLE_CHAMFER = 6.0  # outer lower corner of the ankle cradle, for roll range

# Foot (leg-local)
UPR_HALF_W = 7.0
UPR_F_X0 = X_B + Y_PL_OUT0         # front upright (horn side)
UPR_F_X1 = UPR_F_X0 + HORN_PLATE
UPR_R_X1 = ARW_X0 - GAP            # rear upright (pivot side)
UPR_R_X0 = UPR_R_X1 - PLATE
FOOT_X0, FOOT_X1 = -40.0, 40.0   # robot frame (after the flip)
FOOT_GAP = 40.0      # between the two feet
FOOT_W = 41.0
FOOT_R = 6.0

# ------------------------------------------------------- global placement
Y_OFF = LEG_GAP / 2 - Y_PL_IN0     # leg-local Y=0 sits here in the robot frame (11.5)
HIP_Z = FOOT_T + ANKLE_H + LS + LT # 76.0
FOOT_Y0 = FOOT_GAP / 2 - Y_OFF     # foot inner edge, leg-local
FOOT_Y1 = FOOT_Y0 + FOOT_W

# Hip bracket: one per leg, bolts up into the deck's peg holes with 4 x M3x8
BRACKET_T = 2.4                    # top plate
POST = 7.0                         # square screw posts under the top plate
POST_DEPTH = 6.5                   # short enough to clear the swinging yoke
MOUNT_X = (-24.0, 16.0)            # robot frame, on the peg grid (the parametric bracket; see MOUNT_POINTS)
MOUNT_Y = (24.0, 40.0)

# Deck: plain pegboard, M3 clearance holes on an 8 mm grid
DECK_Z0 = HIP_Z + HIP_DROP + BRACKET_T   # 86.4
DECK_Z1 = DECK_Z0 + DECK_T               # 89.4
DECK_X0, DECK_X1 = -40.0, 40.0
DECK_HALF_W = 46.0
DECK_R = 5.0
PEG_D = 3.2
PEG_PITCH = 8.0
STRAP_SLOT = (6.0, 3.0)            # along X, along Y; were for battery zip ties. The battery frame holds
                                   # it now; the slots stay so the deck matches earlier prints
STRAP_X = (-32.0, 25.0)
NOTCH = (7.0, 10.0)                # cable notches: depth in X, width in Y
NOTCH_Y = 32.0

# Riser: a tray over the battery for a 50 x 70 protoboard, on four posts screwed to the deck
RISER_CLEAR = 11.0                 # deck top to the underside of the tray
RISER_T = 3.0                      # tray floor; solid, so nothing sharp faces the battery
RISER_POST_X, RISER_POST_Y = 24.0, 32.0   # +/-, on the peg grid, outboard of the battery
RISER_POST_D = 9.0
RISER_EAR_D = 3.6                  # tray screw holes; 3.3 could print tight enough to thread an M3
RISER_NUB_D = 2.8                  # nub under each post, pushed into a 3.2 peg hole (nub test: 2.8 fits)
RISER_NUB_L = 2.8                  # just short of the deck's thickness, so nothing pokes out below
RISER_HOLE_D = 2.2                 # nub back, hole 0.5 smaller so an M2 is snug,
RISER_HOLE_L = 0.75 * RISER_CLEAR  # and only about 3/4 deep so the nub has solid plastic above it
RISER_SCREW = (2.0, 10.0)          # M2x10 down through the tray into each post
RISER_SCREW_HEAD = (3.8, 1.6)
RISER_WASHER = (5.0, 0.4)          # under the head: the tray's 3.6 holes were sized for M3
# Battery frame: a fence on the deck that holds the battery snugly. A separate part pegged in with
# the riser's nub, so the deck itself does not change.
BATT_FIT = 0.25                    # per side, around the 67.5 x 35.5 battery
BATT_WALL = 2.0
BATT_FENCE_H = 5.0                 # well under the riser tray at 11
BATT_LEAD_GAP = 20.0               # middle of each end wall drops low here, so the leads can leave
BATT_BRIDGE_H = 1.2                # either end and the battery can go in either way round
BATT_SIDE_PEG = (-16.0, 24.0)      # nub positions, +/- Y: beside the battery, clear of the hip
BATT_FRONT_PEG = (32.0, 16.0)      # bracket screws, the boost board and the riser posts

BOARD = (70.0, 50.0, 1.6)          # protoboard, along X, along Y, thick
BOARD_HOLES = (66.0, 46.4)         # its mounting holes (Adafruit 4786: 66 and "~46.4"), dia 2.0
BOARD_LIFT = 4.0                   # under the board, for solder joints and trimmed leads
BOARD_FIT = 0.4                    # per side, between the board edge and the corner lips
BOARD_HOLE_PLAY = 0.4              # the 46.4 is approximate: pilots are slots, +/- this in Y
BOARD_SCREW_PILOT_D = 1.6          # M2 x 5 self-tapping, the same as the horns use
RISER_LIP = 2.0

# ---------------------------------------------------------- payload items
BATTERY = (67.5, 35.5, 10.5)       # along X, along Y, thick
BATTERY_MASS = 40.0                # g (estimate for a 2000 mAh pouch cell)
BATTERY_X = -3.0
ESP32 = (57.0, 28.0, 8.0)          # common 44-pin ESP32-S3 N16R8 dev board
ESP32_MASS = 10.0
ESP32_POS = (4.0, 0.0)             # on the protoboard, centred across it, USB ends toward the front (as built)
ESP32_LIFT = 8.5                   # in female headers
BOARD_MASS = 10.5
# suggested layout of the rest of the protoboard: centre (x, y), size, mass
MPU = ((0.0, -18.0), (21.0, 16.0, 3.0), 2.0)          # GY-521, right edge, pins toward the ESP32 (as built)
SERVO_HEADER = ((2.0, 19.5), (23.0, 5.1, 8.5), 2.0)   # 6 servos x 3 pins, left edge beside the ESP32 (as built)
CAP = ((26.0, 19.5), (10.0, 16.0), 2.0)               # 1000 uF 16 V: diameter, height; front left corner (as built)
BOOST = (16.0, 22.0, 4.0)          # IP5306-type USB-C charge/boost board, along X, along Y, thick
BOOST_MASS = 3.0
BOOST_POS = (27.0, 0.0)            # on the protoboard under the ESP32's USB end, its USB-C at the front edge (as built)
SWITCH = (4.0, 22.0, 10.0)         # slide power switch on the protoboard's rear edge: out from the edge, along Y, tall
SWITCH_Y = -5.0
SWITCH_MASS = 1.0
CLIP = (7.0, 20.0, 9.0, 2.0)       # servo-lead clip over each front cable notch: along X, along Y, finger height, finger width
CLIP_FINGERS = 4
HIP_BRACKET_STL = "hip_thick_L.stl"  # the thicker left hip (print orientation, as printed); '' for the parametric one

# The hip bracket's deck screws (x, y on the left side, robot frame), and how far the legs sit forward of the
# deck's middle. X is forward, and the USB end is the robot's BACK: the MPU's forward (its +Y arrow) points away
# from it, and the ankle horns, at the heels, are on its side. Everything on the body (deck, battery, electronics,
# clips) is laid out above with the USB end at +X, so assembly.py turns it half a turn (BODY_TURN) onto the legs.
# The thicker hip centres its servo between its two outer screws so a nut fits on both, which puts the shaft,
# and the whole leg, 5.35 mm toward the USB end: behind the deck's middle.
BODY_TURN = 180.0
if HIP_BRACKET_STL:
    MOUNT_POINTS = ((24.0, MOUNT_Y[0]), (-16.0, MOUNT_Y[0]), (24.0, MOUNT_Y[1]), (-24.0, MOUNT_Y[1]))
    HIP_FORE = SV_CX - (-24.0 + 24.0) / 2
else:
    MOUNT_POINTS = tuple((-x, y) for x in MOUNT_X for y in MOUNT_Y)
    HIP_FORE = 0.0

PRINT_DENSITY = 0.95               # g/cm^3, PLA at walls-heavy infill
