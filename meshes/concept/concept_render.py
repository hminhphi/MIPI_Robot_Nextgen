"""Lights, camera and stills for the concept scene (1 BU = 1 mm). Front of the robot is -X."""
import math
import os

import bpy
from mathutils import Vector

OUT = globals().get("OUT_DIR") or os.path.join(os.path.dirname(bpy.data.filepath or "."), "renders")
VIEWS = globals().get("VIEWS") or {
    # name: (camera direction from target, target, ortho scale or None)
    "front34": ((-1.00, -0.85, 0.42), (0, 0, -22), None),
    "rear34": ((1.00, 0.80, 0.40), (0, 0, -22), None),
    "side": ((0.0, -1.0, 0.03), (-2, 0, -22), 250),
    "front": ((-1.0, 0.0, 0.05), (0, 0, -22), 250),
    "top34": ((-0.55, -0.45, 1.0), (0, 0, -10), None),
}
RES = globals().get("RES") or (1500, 1100)
PREFIX = globals().get("PREFIX", "concept")

sc = bpy.context.scene
os.makedirs(OUT, exist_ok=True)

# world: soft studio grey
w = sc.world or bpy.data.worlds.new("World")
sc.world = w
w.use_nodes = True
bg = w.node_tree.nodes.get("Background")
bg.inputs[0].default_value = (0.70, 0.72, 0.76, 1.0)
bg.inputs[1].default_value = 0.42


def sun(name, direction, strength, angle, color=(1, 1, 1)):
    ob = bpy.data.objects.get(name)
    if ob is None:
        ob = bpy.data.objects.new(name, bpy.data.lights.new(name, "SUN"))
        sc.collection.objects.link(ob)
    ob.data.energy = strength
    ob.data.angle = math.radians(angle)
    ob.data.color = color
    ob.rotation_euler = Vector(direction).normalized().to_track_quat("Z", "Y").to_euler()
    return ob


def lights_for(cam_dir):
    """Key from camera-left above, fill from camera-right, rim from behind."""
    d = Vector(cam_dir).normalized()
    up = Vector((0, 0, 1))
    right = d.cross(up).normalized() * -1.0
    sun("Key", d * 0.6 + right * -0.7 + up * 0.9, 2.6, 14, (1.0, 0.97, 0.93))
    sun("Fill", d * 0.6 + right * 0.9 + up * 0.25, 0.55, 40, (0.90, 0.94, 1.0))
    sun("Rim", d * -0.9 + right * 0.3 + up * 0.7, 1.2, 20)


cam = bpy.data.objects.get("Cam")
if cam is None:
    cam = bpy.data.objects.new("Cam", bpy.data.cameras.new("Cam"))
    sc.collection.objects.link(cam)
cam.data.clip_start = 10
cam.data.clip_end = 20000
sc.camera = cam

sc.render.engine = "BLENDER_EEVEE"
sc.render.resolution_x, sc.render.resolution_y = RES
sc.render.resolution_percentage = 100
sc.render.image_settings.file_format = "PNG"
sc.render.film_transparent = False
try:
    sc.eevee.taa_render_samples = 48
    sc.eevee.use_raytracing = True
except Exception:
    pass
try:
    sc.view_settings.view_transform = "Khronos PBR Neutral"
except Exception:
    sc.view_settings.view_transform = "Standard"
sc.view_settings.exposure = 0.0

# see-through mode: ghost the outer skin, show what is inside
XRAY = globals().get("XRAY", False)
_restore = []
if XRAY:
    ghost = bpy.data.materials.get("Ghost") or bpy.data.materials.new("Ghost")
    ghost.use_nodes = True
    gb = ghost.node_tree.nodes.get("Principled BSDF")
    gb.inputs["Base Color"].default_value = (0.85, 0.90, 1.0, 1.0)
    gb.inputs["Alpha"].default_value = 0.16
    gb.inputs["Roughness"].default_value = 0.3
    try:
        ghost.surface_render_method = "BLENDED"
    except Exception:
        ghost.blend_method = "BLEND"
    for ob in bpy.data.objects:
        if (ob.name in ("Body_Core", "Rear_Strip", "Display_Active", "Status_Light")
                or ob.name.startswith(("Eye", "PlateScrew", "HipRing"))
                or ob.name.endswith(tuple(globals().get("HIDE_SUFFIX", ("\0",))))):
            _restore.append((ob, "hide", ob.hide_render))
            ob.hide_render = True
        elif ob.name.startswith("INT_"):
            _restore.append((ob, "hide", ob.hide_render))
            ob.hide_render = False
        elif ob.name in ("Body_Shell", "Lid_Hatch", "Visor", "SidePlate_R", "SidePlate_L"):
            _restore.append((ob, "mat", ob.data.materials[0]))
            ob.data.materials[0] = ghost

for name, (d, target, ortho) in VIEWS.items():
    d = Vector(d).normalized()
    t = Vector(target)
    if ortho:
        cam.data.type = "ORTHO"
        cam.data.ortho_scale = ortho
        cam.location = t + d * 1500
    else:
        cam.data.type = "PERSP"
        cam.data.lens = 85
        cam.location = t + d * 820
    cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
    lights_for(d)
    sc.render.filepath = os.path.join(OUT, "%s_%s.png" % (PREFIX, name))
    bpy.ops.render.render(write_still=True)
    print("rendered", sc.render.filepath)

for ob, kind, value in _restore:
    if kind == "hide":
        ob.hide_render = value
    else:
        ob.data.materials[0] = value
