"""Meshes for the riser close-ups, one folder per render under out/render/:

    riser_fit       the deck with the battery, the boost board, the riser and the protoboard
    riser_exploded  the same with the tray and everything above it lifted off
    riser_print     the print plate, riser_set.stl

    .venv/Scripts/python cad/riser_detail.py
"""
from build123d import Pos, Rot

import params as P
import parts
from assembly import RISER, riser_items, payload_items, _part, LIGHT
from geom import cyl_z
from horn_detail import write


def main():
    deck = [("deck", _part("deck"), LIGHT)]
    riser = [(n, s, c) for n, s, c, _ in riser_items()]
    load = [(n, s, c) for n, s, c, _ in payload_items()]
    write("riser_fit", deck + riser + load)

    on_deck = {"battery", "boost", "battery_frame"}
    lift = Pos(0, 0, 26)
    moved = [(n, lift * s if n == "riser_tray" or (n not in on_deck and not n.startswith("riser"))
              else s, c) for n, s, c in riser + load if n != "riser_screws"]
    # the four tray screws lifted above the tray, and the posts lifted so their nubs show
    z_top = P.DECK_Z1 + P.RISER_CLEAR + P.RISER_T
    (hd, hh), (wd, wt) = P.RISER_SCREW_HEAD, P.RISER_WASHER
    for i, (x, y) in enumerate(parts.riser_posts_xy()):
        screw = (cyl_z(x, y, z_top - P.RISER_SCREW[1], z_top, 1.0)
                 + cyl_z(x, y, z_top, z_top + hh, hd / 2))
        moved.append((f"screw_{i + 1}", Pos(0, 0, 40) * screw, (0.30, 0.31, 0.33)))
        washer = cyl_z(x, y, z_top, z_top + wt, wd / 2) - cyl_z(x, y, z_top - 1, z_top + 1, 1.1)
        moved.append((f"washer_{i + 1}", Pos(0, 0, 34) * washer, (0.55, 0.56, 0.58)))
    moved = [(n, Pos(0, 0, 8) * s if n.startswith("riser_post") else s, c) for n, s, c in moved]
    # and the battery lifted out of its frame
    moved = [(n, Pos(0, 0, 13) * s if n == "battery" else s, c) for n, s, c in moved]
    write("riser_exploded", deck + moved)

    tray, pd = parts.riser_tray(), P.RISER_POST_D
    tb = tray.bounding_box()
    write("riser_print", [("riser_tray", Pos(-tb.min.X, -tb.min.Y, 0) * tray, RISER)] + [
        (f"riser_post_{i + 1}",
         Pos(pd / 2 + i * (pd + 6), tb.size.Y + 6 + pd / 2, P.RISER_CLEAR) * Rot(180, 0, 0)
         * parts.riser_post(), RISER) for i in range(4)])


if __name__ == "__main__":
    main()
