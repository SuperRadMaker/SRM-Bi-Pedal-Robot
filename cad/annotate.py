"""Draw callout labels on a render, from the <png>.labels.json the renderer writes.

    .venv/Scripts/python cad/annotate.py renders/stand_iso.png renders/assembled.png
"""
import json
import sys

from PIL import Image, ImageDraw, ImageFont

FONT = "C:/Windows/Fonts/seguisb.ttf"
SIZE, GAP, COL = 26, 48, 300      # font px, min spacing between labels, column inset from the edge
INK, LINE = (40, 42, 48), (120, 124, 132)


def spread(ys, top, bottom):
    """Keep labels at their anchor height where possible, at least GAP apart."""
    out = []
    for y in ys:
        out.append(max(y, out[-1] + GAP if out else top))
    over = out[-1] - bottom if out else 0
    if over > 0:
        out = [y - over for y in out]
    return out


def annotate(src, dst):
    img = Image.open(src).convert("RGB")
    w, h = img.size
    anchors = json.loads(open(src + ".labels.json").read()).values()
    try:
        font = ImageFont.truetype(FONT, SIZE)
    except OSError:
        font = ImageFont.load_default(SIZE)
    draw = ImageDraw.Draw(img)
    left = sorted((a for a in anchors if a["x"] < w / 2), key=lambda a: a["y"])
    right = sorted((a for a in anchors if a["x"] >= w / 2), key=lambda a: a["y"])
    for side, items in (("L", left), ("R", right)):
        ys = spread([a["y"] for a in items], 60, h - 60)
        for a, y in zip(items, ys):
            tw = draw.textlength(a["text"], font=font)
            if side == "L":
                tx, lx = COL - tw, COL + 10
            else:
                tx, lx = w - COL, w - COL - 10
            draw.text((tx, y), a["text"], font=font, fill=INK, anchor="lm")
            draw.line([(lx, y), (a["x"], a["y"])], fill=LINE, width=2)
            r = 5
            draw.ellipse([a["x"] - r, a["y"] - r, a["x"] + r, a["y"] + r],
                         fill=INK, outline=(255, 255, 255), width=2)
    img.save(dst)


if __name__ == "__main__":
    annotate(sys.argv[1], sys.argv[2])
