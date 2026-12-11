"""Export the biped's render meshes as web models (GLB) for the 3D viewer in the tutorial at
https://superradmaker.com/tutorials/bipedal-robot/.

Reads the per-part STLs that build.py writes for the renders (out/render/<pose>/*.stl plus
colours.json) and writes one binary glTF per pose, with every part a named node in its own
colour, turned from CAD Z-up to glTF Y-up. Units stay millimetres.

    python cad/export_web.py <out_dir>

writes <out_dir>/biped_stand.glb, biped_stride.glb, biped_swing.glb. Needs numpy and trimesh.
Rerun it after build.py whenever the CAD changes, and copy the result into the site's
tutorials/bipedal-robot/models/.
"""
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
RENDER = HERE.parent / "out" / "render"
POSES = ("stand", "stride", "swing")

# Z-up (CAD) to Y-up (glTF): (x, y, z) -> (x, z, -y)
Z_TO_Y = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)


def material(name, rgb):
    metal = "screws" in name
    return trimesh.visual.material.PBRMaterial(
        name=name,
        baseColorFactor=[*rgb, 1.0],
        metallicFactor=0.85 if metal else 0.0,
        roughnessFactor=0.35 if metal else 0.62,
    )


def export_pose(pose, out_dir):
    src = RENDER / pose
    colours = json.loads((src / "colours.json").read_text())
    scene = trimesh.Scene()
    for name, rgb in colours.items():
        path = src / f"{name}.stl"
        if not path.exists():
            print(f"  skip {name}: no mesh")
            continue
        mesh = trimesh.load_mesh(path)
        mesh.merge_vertices()
        mesh.apply_transform(Z_TO_Y)
        mesh.visual = trimesh.visual.TextureVisuals(material=material(name, rgb))
        scene.add_geometry(mesh, node_name=name, geom_name=name)
    out = out_dir / f"biped_{pose}.glb"
    out.write_bytes(scene.export(file_type="glb"))
    lo, hi = scene.bounds
    print(f"{out.name}: {len(scene.geometry)} parts, {out.stat().st_size / 1024:.0f} KB, "
          f"bounds {np.round(lo, 1)} .. {np.round(hi, 1)} mm")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    for pose in POSES:
        export_pose(pose, out_dir)


if __name__ == "__main__":
    main()
