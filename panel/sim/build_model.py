"""Builds the MuJoCo model of the SG90 biped: sim/biped.xml.

    py -3.13 build_model.py                                   # uses ../biped_calibration.json if it's there
    py -3.13 build_model.py --calibration path/to/biped_calibration.json

Needs nothing but Python. It reads two files:

    cad_export.json            masses, centres of mass, inertias, joint positions and meshes, from the CAD
                               (export_cad.py writes it; run that again whenever the CAD changes)
    biped_calibration.json     the Biped Suite's export: joint ranges, and the trims, gains and directions
                               that turn the sim's joint angles into the pulses this robot needs

The sim works in the firmware's joint angles (radians in MuJoCo, degrees on the robot): 0 is standing
straight, hip + swings the thigh forward, knee + folds the shin back, ankle + rolls the sole outward.
A gait learned here is sent to the robot as "pose lh lk la rh rk ra" in degrees, and the board's
calibration does the rest.

What is measured and what is a guess:
    measured   every mass, centre of mass and inertia (CAD, the same numbers as cad/build.py's report),
               the joint positions and axes, the soles (80 x 41 mm), the IMU's position, the joint ranges
    fitted     how stiff and quick the servos are and how much play the ankles have: SERVO below was
               fitted on 2026-12-07 to four of the robot's own walk recordings (the commanded angles
               replayed in the sim, scored on how well its pitch and roll follow the MPU's). The robot's
               servos are much softer and slower under load than the datasheet: the guesses before
               (kp 1.5, 10.5 rad/s, no play) leaned the body four times further than the robot did.
    guessed    the gearbox's friction and reflected inertia, the sole's friction on the desk. They are in
               SERVO and FLOOR below, and the training environment varies them and the fitted numbers
               (biped_env.py) so a gait doesn't depend on any one of them.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SUITE = os.path.dirname(HERE)
KEYS = ["lh", "lk", "la", "rh", "rk", "ra"]

# the suite firmware's own defaults (firmware/src/servos.cpp), used when there's no calibration yet
FIRMWARE = {
    "lh": {"pin": 4, "dir": -1, "lo": -38, "hi": 60}, "lk": {"pin": 5, "dir": -1, "lo": -38, "hi": 85},
    "la": {"pin": 6, "dir": -1, "lo": -18, "hi": 25}, "rh": {"pin": 7, "dir": 1, "lo": -38, "hi": 60},
    "rk": {"pin": 15, "dir": 1, "lo": -38, "hi": 85}, "ra": {"pin": 16, "dir": 1, "lo": -18, "hi": 25},
}
GAIN_US_PER_DEG = 10.0
FOLD_MAX_DEG = 85.0          # the firmware refuses knee - hip above this (the shin would hit the thigh)

SERVO = {
    "stall_nm": 0.18,        # TowerPro SG90: 1.8 kgf cm at 4.8 V
    "no_load_rad_s": 3.0,    # fitted: the datasheet's 10.5 (0.1 s per 60 degrees) is with no load
    "kp_nm_per_rad": 0.75,   # fitted: full torque about 14 degrees off target (the brackets flex too)
    "armature": 1.0e-4,      # kg m^2, motor inertia through the gearbox: a guess
    "frictionloss_nm": 0.004,
    "ankle_play_deg": 5.0,   # fitted: each ankle rolls this far either way before its servo pushes back
}
SERVO["kv"] = SERVO["stall_nm"] / SERVO["no_load_rad_s"]   # back-EMF: no torque left at full speed
# The robot walks on a silicone mat (always has): grippy, and it resists a foot twisting in place far more
# than a bare desk. Both numbers are guesses: sliding, and torsional in metres (the twisting torque per
# newton on a contact). It was 0.6 and 0.005, PLA on a desk. Gripping harder does not reverse the rock's
# steering levers the way the robot did on 2026-12-09 (walker.py, SIGN_ROCK): the sim is wrong there.
FLOOR = {"friction": 1.0, "torsional": 0.02}   # biped_env.py varies the sliding 0.67 to 1.67

AXES = {"lh": "0 -1 0", "lk": "0 1 0", "la": "1 0 0", "rh": "0 -1 0", "rk": "0 1 0", "ra": "-1 0 0"}
PARENT_CHILD = [("L", "lh", "thigh"), ("L", "lk", "shin"), ("L", "la", "foot"),
                ("R", "rh", "thigh"), ("R", "rk", "shin"), ("R", "ra", "foot")]


def f(v, n=6):
    return " ".join(f"{x:.{n}g}" for x in v) if isinstance(v, (list, tuple)) else f"{v:.{n}g}"


def load_calibration(path):
    """Joint table from the suite's export, or the firmware's defaults."""
    table = {k: dict(FIRMWARE[k], trim=0, gain=GAIN_US_PER_DEG, confirmed=True) for k in KEYS}   # all checked 2026-12-05
    source = "firmware defaults (no biped_calibration.json yet: export one from the suite's Export page)"
    cal = None
    if path and os.path.exists(path):
        with open(path, encoding="utf-8") as fh:
            cal = json.load(fh)
        for j in cal.get("joints", []):
            if j["name"] in table:
                table[j["name"]].update(pin=j["pin"], dir=j["dir"], lo=j["lo_deg"], hi=j["hi_deg"], trim=j["trim_us"],
                                        gain=j["gain_us_per_deg"], confirmed=j["confirmed"])
        source = f"{os.path.basename(path)} ({cal.get('date', 'no date')}, {cal.get('source', '')})"
    return table, source, cal


def build(cad, table, source, cal):
    b = cad["bodies"]
    out = []
    w = out.append
    stand = (cal or {}).get("stand") or {}
    unconfirmed = [k for k in KEYS if not table[k]["confirmed"]]

    w('<mujoco model="sg90_biped">')
    w("  <!-- Written by build_model.py: edit that, not this. -->")
    w(f"  <!-- calibration: {source.replace('--', '-')} -->")
    if unconfirmed:
        w(f"  <!-- directions not confirmed yet on the robot: {' '.join(unconfirmed)} -->")
    w('  <compiler angle="radian" meshdir="meshes" autolimits="true"/>')
    w('  <option timestep="0.002" integrator="implicitfast"/>')
    w("  <visual>")
    w('    <global offwidth="1280" offheight="720" azimuth="140" elevation="-15"/>')
    w('    <headlight ambient="0.35 0.35 0.35" diffuse="0.6 0.6 0.6"/>')
    w('    <quality shadowsize="4096"/>')
    w('    <scale forcewidth="0.01" contactwidth="0.02" contactheight="0.005" framelength="0.05" framewidth="0.003"/>')
    w("  </visual>")
    w("  <statistic center=\"0 0 0.06\" extent=\"0.25\"/>")

    w("  <default>")
    w('    <default class="servo">')
    w(f'      <joint armature="{f(SERVO["armature"])}" frictionloss="{f(SERVO["frictionloss_nm"])}" damping="0"/>')
    w(f'      <position kp="{f(SERVO["kp_nm_per_rad"])}" kv="{f(SERVO["kv"])}" '
      f'forcerange="{f(-SERVO["stall_nm"])} {f(SERVO["stall_nm"])}"/>')
    w("    </default>")
    # robot parts touch the floor; only the soles also touch each other (a foot landing on the other)
    w('    <default class="look"><geom type="mesh" contype="0" conaffinity="0" group="1" density="0"/></default>')
    w('    <default class="hull"><geom type="box" contype="2" conaffinity="1" group="3" rgba="0.9 0.5 0.1 0.25"'
      f' friction="{f(FLOOR["friction"])} {f(FLOOR["torsional"])} 0.0001"/></default>')
    w('    <default class="sole"><geom type="box" contype="6" conaffinity="5" group="3" rgba="0.1 0.6 0.9 0.4"'
      f' friction="{f(FLOOR["friction"])} {f(FLOOR["torsional"])} 0.0001" condim="4"/></default>')
    w("  </default>")

    # assets: one mesh per part, one material per colour
    w("  <asset>")
    w('    <texture name="grid" type="2d" builtin="checker" rgb1="0.16 0.18 0.21" rgb2="0.12 0.13 0.15"'
      ' width="512" height="512" mark="edge" markrgb="0.25 0.27 0.3"/>')
    w('    <material name="grid" texture="grid" texrepeat="20 20" reflectance="0.1"/>')
    w('    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.12 0.14 0.17" rgb2="0.04 0.05 0.06"'
      ' width="512" height="512"/>')
    colours = {}
    for body in b.values():
        for p in body["parts"]:
            key = tuple(p["rgb"])
            if key not in colours:
                colours[key] = f"c{len(colours)}"
                w(f'    <material name="{colours[key]}" rgba="{f(list(key), 3)} 1" specular="0.3" shininess="0.4"/>')
            w(f'    <mesh name="{p["name"]}" file="{p["mesh"]}" scale="0.001 0.001 0.001"/>')
    w("  </asset>")

    def inertial(body, pad):
        i = body["inertia_kgm2"]
        w(f'{pad}<inertial pos="{f(body["com_m"])}" mass="{f(body["mass_kg"])}" fullinertia="{f(i, 8)}"/>')

    def looks(body, pad):
        for p in body["parts"]:
            w(f'{pad}<geom class="look" mesh="{p["name"]}" material="{colours[tuple(p["rgb"])]}"/>')

    def box(name, cls, bx, pad):
        w(f'{pad}<geom name="{name}" class="{cls}" pos="{f(bx["centre"])}" size="{f(bx["half"])}"/>')

    w("  <worldbody>")
    w('    <light name="sun" pos="0.3 -0.4 1.2" dir="-0.3 0.4 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>')
    w('    <geom name="floor" type="plane" size="3 3 0.05" material="grid" contype="1" conaffinity="2"'
      f' friction="{f(FLOOR["friction"])} {f(FLOOR["torsional"])} 0.0001" condim="4"/>')
    w('    <body name="body" pos="0 0 0.0005">')
    w('      <freejoint name="root"/>')
    inertial(b["body"], "      ")
    looks(b["body"], "      ")
    box("body_hull", "hull", b["body"]["box_m"], "      ")
    w(f'      <site name="imu" pos="{f(cad["imu_m"])}" size="0.004" rgba="0.2 0.5 1 1" group="2"/>')
    w('      <camera name="side" pos="0.05 -0.45 0.12" xyaxes="1 0 0 0 0.26 0.97" mode="trackcom"/>')
    w('      <camera name="front" pos="0.45 0 0.12" xyaxes="0 1 0 -0.26 0 0.97" mode="trackcom"/>')

    for side in "LR":
        pad = "      "
        parent_origin = b["body"]["frame_origin_m"]
        closes = []
        for s, key, part in [pc for pc in PARENT_CHILD if pc[0] == side]:
            name = f"{side}_{part}"
            body = b[name]
            o = body["frame_origin_m"]
            rel = [o[a] - parent_origin[a] for a in range(3)]
            j = table[key]
            lo, hi = math.radians(j["lo"]), math.radians(j["hi"])
            w(f'{pad}<body name="{name}" pos="{f(rel)}">')
            w(f'{pad}  <joint name="{key}" class="servo" axis="{AXES[key]}" range="{f(lo)} {f(hi)}"/>')
            if part == "foot" and SERVO["ankle_play_deg"] > 0:
                # the ankle's play: the horn, the gears and the bracket give this much before the servo pushes
                p = math.radians(SERVO["ankle_play_deg"])
                w(f'{pad}  <joint name="{key}_play" axis="{AXES[key]}" range="{f(-p)} {f(p)}" damping="0.002" armature="1e-06"/>')
            inertial(body, pad + "  ")
            looks(body, pad + "  ")
            if part == "foot":
                box(f"{side}_sole", "sole", body["sole_m"], pad + "  ")
                sole = body["sole_m"]
                grow = [sole["half"][0] + 0.001, sole["half"][1] + 0.001, sole["half"][2] + 0.003]
                w(f'{pad}  <site name="{side}_sole" type="box" pos="{f(sole["centre"])}" size="{f(grow)}"'
                  ' rgba="0 0 0 0" group="4"/>')
            else:
                box(f"{name}_hull", "hull", body["box_m"], pad + "  ")
            closes.append(pad + "</body>")
            pad += "  "
            parent_origin = o
        for c in reversed(closes):
            w(c)
    w("    </body>")
    w("  </worldbody>")

    w("  <actuator>")
    for k in KEYS:
        j = table[k]
        lo, hi = math.radians(j["lo"]), math.radians(j["hi"])
        w(f'    <position name="{k}" joint="{k}" class="servo" ctrlrange="{f(lo)} {f(hi)}"/>')
    w("  </actuator>")

    w("  <sensor>")
    w('    <accelerometer name="imu_acc" site="imu"/>')
    w('    <gyro name="imu_gyro" site="imu"/>')
    w('    <framequat name="body_quat" objtype="site" objname="imu"/>')
    w('    <framepos name="body_pos" objtype="body" objname="body"/>')
    w('    <framelinvel name="body_vel" objtype="body" objname="body"/>')
    for k in KEYS:
        w(f'    <jointpos name="{k}_pos" joint="{k}"/>')
    for k in KEYS:
        w(f'    <actuatorfrc name="{k}_torque" actuator="{k}"/>')
    w('    <touch name="L_touch" site="L_sole"/>')
    w('    <touch name="R_touch" site="R_sole"/>')
    w("  </sensor>")

    # what a gait needs to run on this robot: degrees out of the sim, pulses on the board
    w("  <custom>")
    w(f'    <numeric name="servo_dir" data="{f([table[k]["dir"] for k in KEYS])}"/>')
    w(f'    <numeric name="servo_trim_us" data="{f([table[k]["trim"] for k in KEYS])}"/>')
    w(f'    <numeric name="servo_gain_us_per_deg" data="{f([table[k]["gain"] for k in KEYS])}"/>')
    w(f'    <numeric name="servo_pin" data="{f([table[k]["pin"] for k in KEYS])}"/>')
    w(f'    <numeric name="servo_confirmed" data="{f([int(table[k]["confirmed"]) for k in KEYS])}"/>')
    w(f'    <numeric name="fold_max_deg" data="{f(FOLD_MAX_DEG)}"/>')
    w(f'    <numeric name="stand_pitch_roll_deg" data="{f([stand.get("pitch_deg", 0.0), stand.get("roll_deg", 0.0)])}"/>')
    w(f'    <numeric name="servo_model" data="{f([SERVO[k] for k in ("stall_nm", "no_load_rad_s", "kp_nm_per_rad", "armature", "frictionloss_nm")])}"/>')
    w(f'    <numeric name="ankle_play_deg" data="{f(SERVO["ankle_play_deg"])}"/>')
    w(f'    <text name="joint_order" data="{" ".join(KEYS)}"/>')
    w('    <text name="pulse" data="us = 1500 + trim + dir * gain * degrees"/>')
    w("  </custom>")

    w("  <keyframe>")
    joints = " ".join(["0"] * (6 + (2 if SERVO["ankle_play_deg"] > 0 else 0)))
    w(f'    <key name="stand" qpos="0 0 0.0005 1 0 0 0 {joints}" ctrl="0 0 0 0 0 0"/>')
    w("  </keyframe>")
    w("</mujoco>")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calibration", default=os.path.join(SUITE, "biped_calibration.json"))
    ap.add_argument("--cad", default=os.path.join(HERE, "cad_export.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "biped.xml"))
    args = ap.parse_args()

    if not os.path.exists(args.cad):
        sys.exit(f"No {args.cad}: run export_cad.py with the CAD's Python first.")
    with open(args.cad, encoding="utf-8") as fh:
        cad = json.load(fh)
    table, source, cal = load_calibration(args.calibration)
    xml = build(cad, table, source, cal)
    with open(args.out, "w", encoding="utf-8") as fh:
        fh.write(xml)

    print(f"wrote {args.out}")
    print(f"  {cad['total_mass_kg'] * 1000:.1f} g, centre of mass {cad['com_m'][2] * 1000:.1f} mm up")
    print(f"  calibration: {source}")
    print("  joint  range (deg)   dir  trim us  gain us/deg")
    for k in KEYS:
        j = table[k]
        print(f"  {k:5s}  {j['lo']:+4.0f} .. {j['hi']:+4.0f}   {j['dir']:+d}  {j['trim']:+5d}    {j['gain']:.2f}"
              + ("" if j["confirmed"] else "   direction not confirmed on the robot yet"))


if __name__ == "__main__":
    main()
