"""Tile renders into one captioned sheet, each cropped to its subject.

    .venv/Scripts/python cad/sheet.py <out.png> <columns> "Caption|render.png" ...
"""
import sys

from PIL import Image, ImageDraw, ImageFont

TILE_H = 560
MARGIN = 50
CAPTION_H = 64
BG = (236, 238, 242)


def subject_box(im):
    """Bounding box of the coloured or dark pixels: the parts, not the grey studio."""
    hsv = im.convert("HSV")
    mask = Image.eval(hsv.getchannel("S"), lambda s: 255 if s > 50 else 0)
    dark = Image.eval(hsv.getchannel("V"), lambda v: 255 if v < 160 else 0)
    mask.paste(255, mask=dark)
    return mask.getbbox()


def tile(path):
    im = Image.open(path).convert("RGB")
    x0, y0, x1, y1 = subject_box(im)
    x0, y0 = max(0, x0 - MARGIN), max(0, y0 - MARGIN)
    x1, y1 = min(im.width, x1 + MARGIN), min(im.height, y1 + MARGIN)
    im = im.crop((x0, y0, x1, y1))
    return im.resize((round(im.width * TILE_H / im.height), TILE_H), Image.LANCZOS)


def main(out, cols, specs):
    tiles = [(c, tile(p)) for c, p in (s.split("|", 1) for s in specs)]
    col_w = [max(t.width for _, t in tiles[i::cols]) for i in range(cols)]
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (sum(col_w), rows * (TILE_H + CAPTION_H)), BG)
    draw = ImageDraw.Draw(sheet)
    try:
        font = ImageFont.truetype("seguisb.ttf", 30)
    except OSError:
        font = ImageFont.load_default()
    for i, (caption, im) in enumerate(tiles):
        r, c = divmod(i, cols)
        x = sum(col_w[:c])
        y = r * (TILE_H + CAPTION_H)
        sheet.paste(im, (x + (col_w[c] - im.width) // 2, y + CAPTION_H))
        w = draw.textlength(caption, font=font)
        draw.text((x + (col_w[c] - w) / 2, y + 14), caption, fill=(40, 42, 48), font=font)
    sheet.save(out)
    print(out, sheet.size)


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]), sys.argv[3:])
