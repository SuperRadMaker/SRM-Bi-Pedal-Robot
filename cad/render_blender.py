"""Headless Blender render of one posed assembly.

    blender -b -P cad/render_blender.py -- <mesh_dir> <out.png> [iso|front|side|rear|plate|fit:x,y,z] [labels.json]

fit:x,y,z looks along that direction at the middle of the meshes, from just far enough away
to fit them all in, with the floor under the lowest one. For close-ups of single parts.

With labels.json ({object name: label}), also writes <out>.labels.json: for every labelled
object that the camera can see, the pixel position of a visible point near its middle.
"""
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

mesh_dir, out_png = Path(sys.argv[sys.argv.index("--") + 1]), sys.argv[sys.argv.index("--") + 2]
args = sys.argv[sys.argv.index("--") + 1:]
view = args[2] if len(args) > 2 else "iso"
labels_file = Path(args[3]) if len(args) > 3 else None

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
colours = json.loads((mesh_dir / "colours.json").read_text())

for name, rgb in colours.items():
    bpy.ops.wm.stl_import(filepath=str(mesh_dir / f"{name}.stl"))
    ob = bpy.context.selected_objects[0]
    ob.name = name
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*rgb, 1)
    bsdf.inputs["Roughness"].default_value = 0.45
    ob.data.materials.append(mat)
    # flat faces stay flat, cylinders smooth
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(30))

# floor
bpy.ops.mesh.primitive_plane_add(size=4000, location=(0, 0, 0))
floor = bpy.context.object
fm = bpy.data.materials.new("floor")
fm.use_nodes = True
fm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.86, 0.87, 0.89, 1)
fm.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.9
floor.data.materials.append(fm)

# lights (scene units are millimetres)
def area(loc, energy, size):
    bpy.ops.object.light_add(type="AREA", location=loc)
    l = bpy.context.object
    l.data.energy, l.data.size = energy, size
    l.rotation_euler = (Vector((0, 0, 45)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()

area((350, 300, 500), 1.6e6, 400)
area((300, -400, 250), 5.0e5, 500)
area((-400, 100, 300), 4.0e5, 500)
world = bpy.data.worlds.new("w")
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.93, 0.94, 0.96, 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.6
scene.world = world

target = Vector((0, 0, 64))
if view.startswith("fit:"):
    # close-up: look along the given direction at the middle of everything, and back off
    # until the bounding sphere fills the frame
    corners = [ob.matrix_world @ Vector(c) for ob in bpy.data.objects
               if ob.type == "MESH" and ob.name in colours for c in ob.bound_box]
    lo = Vector([min(c[i] for c in corners) for i in range(3)])
    hi = Vector([max(c[i] for c in corners) for i in range(3)])
    target = (lo + hi) / 2
    radius = (hi - lo).length / 2
    direction = Vector([float(v) for v in view[4:].split(",")]).normalized()
    half_fov = math.atan(18 * 1100 / 1400 / 72)
    cam_pos = target + direction * (radius / math.sin(half_fov) * 0.92)
    floor.location.z = lo.z
else:
    cam_pos = {
        "iso": Vector((390, 325, 255)),
        "rear": Vector((-390, 325, 255)),
        "front": Vector((545, 0, 84)),
        "side": Vector((0, 545, 84)),
        "plate": Vector((330, -180, 420)),
    }[view]
if view == "plate":
    target = Vector((89, 88, 0))
bpy.ops.object.camera_add(location=cam_pos)
cam = bpy.context.object
cam.rotation_euler = (target - cam_pos).to_track_quat("-Z", "Y").to_euler()
cam.data.lens = 60 if view == "plate" else 72
cam.data.clip_start, cam.data.clip_end = 1, 10000
scene.camera = cam

scene.render.engine = "CYCLES"
scene.cycles.samples = 96
scene.cycles.use_denoising = True
prefs = bpy.context.preferences.addons["cycles"].preferences
for kind in ("OPTIX", "CUDA"):
    try:
        prefs.compute_device_type = kind
        prefs.get_devices()
        if any(d.type == kind for d in prefs.devices):
            for d in prefs.devices:
                d.use = d.type == kind
            scene.cycles.device = "GPU"
            break
    except Exception:
        pass
scene.render.resolution_x, scene.render.resolution_y = 1400, 1100
scene.view_settings.view_transform = "Standard"
scene.render.filepath = str(Path(out_png).resolve())


def label_anchors(names):
    """Pixel position of a camera-visible face centre near the middle of each object."""
    from bpy_extras.object_utils import world_to_camera_view
    dg = bpy.context.evaluated_depsgraph_get()
    w, h = scene.render.resolution_x, scene.render.resolution_y
    eye = cam.matrix_world.translation
    out = {}
    for name, spec in names.items():
        # spec is the label text, or {"text": ..., "near": [x, y, z]} to aim at one area
        text = spec if isinstance(spec, str) else spec["text"]
        near = None if isinstance(spec, str) else Vector(spec["near"])
        ob = bpy.data.objects.get(name)
        if ob is None:
            continue
        polys = ob.data.polygons
        step = max(1, len(polys) // 600)
        seen = []
        for poly in (polys[i] for i in range(0, len(polys), step)):
            pt = ob.matrix_world @ poly.center
            d = pt - eye
            hit, loc, _, _, hit_ob, _ = scene.ray_cast(dg, eye, d.normalized(), distance=d.length + 1)
            if hit and hit_ob == ob and (loc - pt).length < 0.3:
                c = world_to_camera_view(scene, cam, pt)
                seen.append((c.x * w, (1 - c.y) * h, (pt - near).length if near else 0))
        if not seen:
            continue
        if near:
            best = min(seen, key=lambda p: p[2])
        else:
            mx = sorted(p[0] for p in seen)[len(seen) // 2]
            my = sorted(p[1] for p in seen)[len(seen) // 2]
            best = min(seen, key=lambda p: (p[0] - mx) ** 2 + (p[1] - my) ** 2)
        out[name] = {"text": text, "x": best[0], "y": best[1]}
    return out


if labels_file:
    anchors = label_anchors(json.loads(labels_file.read_text()))
    Path(str(Path(out_png).resolve()) + ".labels.json").write_text(json.dumps(anchors, indent=1))
bpy.ops.render.render(write_still=True)
