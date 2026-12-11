# CAD

The whole robot is modelled in Python with [build123d](https://github.com/gumyr/build123d). Nothing is drawn by
hand: every part is built from the numbers in [`params.py`](params.py), so changing one value (a servo dimension,
a clearance, the battery size) re-fits every part that depends on it. One command rebuilds every STL and STEP file
and checks the fits.

## Setup

Tested with Python 3.12 and build123d 0.13.0.

```bash
python -m venv .venv
.venv/Scripts/pip install -r cad/requirements.txt      # Windows
.venv/bin/pip install -r cad/requirements.txt          # macOS / Linux
```

Run everything from the repository root.

## Build

```bash
python cad/build.py            # everything, about a minute
python cad/build.py --check    # the verification report only
```

(Use `.venv/Scripts/python` or `.venv/bin/python` if the venv isn't activated.)

It writes to `out/`, which git ignores:

| Output | What it is |
|--------|------------|
| `out/stl/` | Every printed part, in print orientation, plus `biped_all_parts.stl` (one plate) |
| `out/step/` | The same parts as STEP, the full assembly, and the SG90 model |
| `out/render/` | Per-part meshes of three poses (stand, stride, swing) for the renders and the web viewer |
| `out/report.txt` | Key dimensions and every check below |

The `stl/` and `step/` folders at the top of the repository are copies of `out/stl` and `out/step` from this exact
code.

### What the report checks

- No interference between any two modelled solids standing, in a double-support stride and mid-swing.
- Collision-free joint ranges (hip -42 to +66, knee -42 to +90, ankle -44 to +38 degrees). The firmware limits sit
  inside these.
- Every servo, thigh, shin and foot slides in along its install direction with nothing in the way, and all eight hip
  bracket screws land on open deck holes.
- Part masses, the centre of mass (about 68 mm up, centred over the feet) and the ankle lean and torque needed to
  shift the weight over one foot.

If you change a parameter, rebuild and check the report still says `none` under interference.

## Files

| File | What it does |
|------|--------------|
| `params.py` | Every dimension, in millimetres. Start here. |
| `sg90.py` | The SG90 servo and its horn, built from `params.py` |
| `geom.py` | Small shape helpers |
| `parts.py` | Every printed part |
| `assembly.py` | Places the parts in a pose (joint angles in degrees) |
| `build.py` | Exports the STL, STEP and render meshes and writes the report |
| `horn_detail.py`, `riser_detail.py` | Meshes for the close-up renders |
| `render_blender.py` | Renders a mesh folder in Blender (optional, see below) |
| `annotate.py`, `labels_stand_iso.json` | Puts the part labels on the assembled render |
| `sheet.py` | Tiles renders into a captioned sheet |
| `export_web.py` | Turns the pose meshes into the GLB models for the web viewer |

## Adjusting to your parts

Print `spline_test.stl`, one hip bracket and one thigh first. They take a few minutes and test every fit in the
design: servo window, tab screws, horn recess and thigh width. If something is off, measure that dimension, change it
in `params.py`, rebuild and reprint.

| If this happens | Measure | Change |
|-----------------|---------|--------|
| A printed horn won't press on, splits, or turns on the spline | nothing: print the spline test and pick the tightest socket that goes fully on | `SPLINE_SOCKET_D` |
| The printed horn is loose in its pocket, or won't go in | nothing: it is the clearance | `HORN_FIT` |
| Servo plus horn is too tight and bows the thigh plates or the heel upright out | how far the horn stands proud of where it should sit, pressed on as far as it goes | `HORN_LIFT` |
| A thigh won't slide over its horn, or rattles side to side | bottom of case to underside of tabs; turret top to the horn's outer face | `SG_TAB_Z`, `HORN_TOP_OFF` |
| A servo won't enter its window, or is sloppy in it | body length and width | `SG_L`, `SG_W`, or the clearance `FIT` |
| Tab screws miss their pilot holes | centre to centre of the two mounting holes | `SG_HOLE_PITCH` |
| A horn screw head won't pass through the plate | screw head diameter | `HORN_ACCESS_D` |
| Your LiPo is a different size | its length, width and thickness | `BATTERY`, and `BATT_FIT` for the clearance |
| You'd rather use the stock horns from the servo bag | hub diameter, arm length, widths, thickness | `PRINTED_HORN = False`, then the `HORN_*` values in its `else` branch |

## The SG90 model

`sg90.py` follows TowerPro's published SG90 dimension table:

| TowerPro | What the drawing shows | mm | In `params.py` |
|----------|------------------------|----|----------------|
| A | bottom of case to tip of shaft | 30.3 | `SG_H + SG_TURRET_H + SG_SHAFT_H` |
| B | body length | 22.7 | `SG_L` |
| C | bottom of case to top of turret | 27 | `SG_H + SG_TURRET_H` |
| D | body width | 12.2 | `SG_W` |
| E | across the mounting tabs | 32.3 | `SG_TAB_SPAN` |
| F | bottom of case to underside of the tabs | 17 | `SG_TAB_Z` |

The rest (tab thickness, hole pitch, turret, the 21-tooth output spline and the stock horn) aren't in the
documentation and are typical measured values. Clones vary: one widely shared SG90 model puts the tabs 1.1 mm lower
than TowerPro's drawing, which would push the horn 0.8 mm further out than the thigh and foot expect. So if a thigh
won't slide on, `SG_TAB_Z` is the first value to check.

## Renders and the web models (optional)

```bash
blender -b -P cad/render_blender.py -- out/render/stand renders/stand_iso.png iso
python cad/export_web.py web_models
```

`render_blender.py` runs inside Blender (Cycles). Its views are `iso`, `front`, `side`, `rear`, `plate` and
`fit:x,y,z`. `export_web.py` needs `numpy` and `trimesh`; `annotate.py` and `sheet.py` need `Pillow`.
