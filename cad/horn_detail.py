"""Meshes for the printed-horn close-ups, one folder per render under out/render/:

    horn_solo    two horns, one as it prints (hub up) and one turned over
    horn_joint   a thigh with the knee horn and screws in place and the hip horn and its
                 screws pulled out along the shaft axis
    horn_test    the spline fit test bar

    .venv/Scripts/python cad/horn_detail.py
"""
import json
from pathlib import Path

from build123d import Pos, Rot, export_stl

import params as P
import parts
from assembly import HORN_COLOUR, ORANGE, STEEL, leg_items

OUT = Path(__file__).resolve().parent.parent / "out" / "render"


def write(folder, items):
    d = OUT / folder
    d.mkdir(parents=True, exist_ok=True)
    for old in d.glob("*.stl"):
        old.unlink()
    colours = {}
    for name, solid, colour in items:
        export_stl(solid, str(d / f"{name}.stl"), tolerance=0.01, angular_tolerance=0.1)
        colours[name] = colour
    (d / "colours.json").write_text(json.dumps(colours, indent=1))


def main():
    h = parts.printed_horn()
    write("horn_solo", [
        ("horn_printed", Rot(180, 0, 0) * h, HORN_COLOUR),            # hub up, as it prints
        ("horn_flipped", Pos(0, 14, P.HORN_HUB_H) * h, HORN_COLOUR),  # outer face up
    ])

    leg = {n: s for n, s, _, _ in leg_items()[0]}
    lift = Pos(0, 0, P.LT + P.PLATE_R)            # thigh standing on the floor
    pull_horn, pull_screws = Pos(0, -12, 0), Pos(0, 10, 0)
    write("horn_joint", [
        ("thigh", lift * leg["thigh"], ORANGE),
        ("knee_horn", lift * leg["knee_horn"], HORN_COLOUR),
        ("knee_horn_screws", lift * leg["knee_horn_screws"], STEEL),
        ("hip_horn", lift * pull_horn * leg["hip_horn"], HORN_COLOUR),
        ("hip_horn_screws", lift * pull_screws * leg["hip_horn_screws"], STEEL),
    ])

    write("horn_test", [("spline_test", parts.spline_test(), HORN_COLOUR)])


if __name__ == "__main__":
    if not P.PRINTED_HORN:
        raise SystemExit("PRINTED_HORN is False in params.py: no printed horns to show")
    main()
