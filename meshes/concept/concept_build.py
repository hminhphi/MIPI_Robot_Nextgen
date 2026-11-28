"""MIPI robot body concept - builds the whole scene in Blender (units: 1 BU = 1 mm).

Coordinates are the robot base frame: origin on the hip axis mid-body, +X toward
the knees (which is the robot's REAR; its front is -X), +Y toward the R leg, +Z up. Leg, wheel, servo and battery
meshes come from the FreeCAD assembly; only the body is concept geometry.

Run inside Blender (Text editor, or the MCP `execute_blender_code` tool). Set
VARIANT before running to switch options.
"""
import math
import os

import bmesh
import bpy
from mathutils import Matrix, Vector

CTX = globals().get("CTX_DIR") or os.path.join(os.path.dirname(bpy.data.filepath or "."), "ctx")
VARIANT = globals().get("VARIANT", {})

ACCENT = VARIANT.get("accent", (1.0, 0.36, 0.08))
BODY_COL = VARIANT.get("body", (0.90, 0.89, 0.86))
EARS = VARIANT.get("ears", False)
STANCE_DQ = VARIANT.get("stance_dq", 0.04)        # hip angle above the URDF zero pose

# ---- body silhouette: superellipse, top tapering down toward the rear --------------
# Sized so the two servos (turned 180 deg, both ears kept), the 70 x 32.5 x 26.6 pack and a
# 56 x 30 x 5 display bay all clear a 2.4 mm wall - see the fit check in the session notes.
CX, CZ = -2.5, 11.0
A, B = 45.5, 33.5          # half length / half height  -> X -48..43, Z -22.5..44.5
N_EXP = 3.6
TAPER = 0.14
BATTERY_X0 = -37.5         # front end of the pack
DISPLAY_BAY = (-45.2, 56.0, 30.0, 5.0, 11.5)   # front face X, width, height, depth, centre Z
HALF_W = 47.0              # outer face of the side plates (hard point)
SHELL_HALF = 44.5
CROWN = 2.2                # how much the centre shell bulges across its width

PIN = (26.07, 28.67)       # upper-link pivot (hard point)
LC, LK, LT, LR = 70.0, 70.0, 20.0, 74.5
Q0 = 0.359317
# current pose of the R leg in the FreeCAD assembly (base frame X, Z)
CUR = {"K": (54.932, -43.388), "T": (70.649, -31.021), "W": (-0.08, -86.675)}


# ================================ scene helpers ========================================
def reset_scene():
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    for coll in (bpy.data.meshes, bpy.data.materials, bpy.data.cameras, bpy.data.lights):
        for b in list(coll):
            if b.users == 0:
                coll.remove(b)
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 0.001
    sc.unit_settings.length_unit = "MILLIMETERS"
    return sc


def material(name, color, rough=0.5, metal=0.0, emission=0.0, coat=0.0):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes.get("Principled BSDF")
    b.inputs["Base Color"].default_value = (*color, 1.0)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if emission:
        b.inputs["Emission Color"].default_value = (*color, 1.0)
        b.inputs["Emission Strength"].default_value = emission
    if coat and "Coat Weight" in b.inputs:
        b.inputs["Coat Weight"].default_value = coat
        b.inputs["Coat Roughness"].default_value = 0.05
    m.diffuse_color = (*color, 1.0)
    return m


def add_object(name, bm, mat, smooth=True):
    me = bpy.data.meshes.new(name)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if mat is not None:
        me.materials.append(mat)
    if smooth:
        smooth_by_angle(ob)
    return ob


def smooth_by_angle(ob, angle=0.6):
    me = ob.data
    for p in me.polygons:
        p.use_smooth = True
    try:
        me.set_sharp_from_angle(angle=angle)
    except Exception:
        pass


def boolean(ob, tool, op):
    """Apply a boolean without bpy.ops (works from a timer / socket context)."""
    mod = ob.modifiers.new("bool", "BOOLEAN")
    mod.operation = op
    mod.object = tool
    mod.solver = "EXACT"
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    old = ob.data
    ob.modifiers.remove(mod)
    ob.data = me
    bpy.data.meshes.remove(old)
    smooth_by_angle(ob)
    return ob


def discard(ob):
    me = ob.data
    bpy.data.objects.remove(ob, do_unlink=True)
    if me.users == 0:
        bpy.data.meshes.remove(me)


# ================================ geometry =============================================
def profile(off=0.0, n=176):
    """Side silhouette as (x, z) points, offset outward by `off`."""
    a, b = A + off, B + off
    pts = []
    for i in range(n):
        t = 2 * math.pi * i / n
        c, s = math.cos(t), math.sin(t)
        x = CX + a * math.copysign(abs(c) ** (2 / N_EXP), c)
        z = CZ + b * math.copysign(abs(s) ** (2 / N_EXP), s)
        if z > CZ:
            z = CZ + (z - CZ) * (1 - TAPER * ((CX + A) - x) / (2 * A))
        pts.append((x, z))
    return pts


def loft(name, stations, mat):
    """stations: list of (y, offset). Closed solid."""
    bm = bmesh.new()
    rings = []
    for y, off in stations:
        rings.append([bm.verts.new((x, y, z)) for x, z in profile(off)])
    n = len(rings[0])
    for r0, r1 in zip(rings[:-1], rings[1:]):
        for i in range(n):
            bm.faces.new((r0[i], r0[(i + 1) % n], r1[(i + 1) % n], r1[i]))
    bm.faces.new(rings[0])
    bm.faces.new(list(reversed(rings[-1])))
    return add_object(name, bm, mat)


def shell_stations(grow=0.0):
    ys = [-44.5, -44.3, -43.9, -43.3, -42.5, -41.5]
    ys += [-41.5 + 83.0 * k / 16 for k in range(1, 16)]
    ys += [41.5, 42.5, 43.3, 43.9, 44.3, 44.5]
    out = []
    for y in ys:
        t = max(abs(y) - 41.5, 0.0)
        fillet = 3.0 - math.sqrt(max(9.0 - t * t, 0.0))
        out.append((y, CROWN * (1 - (y / SHELL_HALF) ** 2) - fillet + grow))
    return out


def rounded_rect(w, h, r, seg=10):
    pts = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, 90),
                       (-w / 2 + r, -h / 2 + r, 180), (w / 2 - r, -h / 2 + r, 270)):
        for k in range(seg + 1):
            a = math.radians(a0 + 90.0 * k / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def prism(name, pts2d, axis, lo, hi, center=(0.0, 0.0)):
    """Extrude a 2D outline along `axis` ('X' -> outline in (Y, Z); 'Z' -> outline in (X, Y))."""
    bm = bmesh.new()
    def v(u, w, t):
        u, w = u + center[0], w + center[1]
        return (t, u, w) if axis == "X" else (u, w, t)
    a = [bm.verts.new(v(u, w, lo)) for u, w in pts2d]
    b = [bm.verts.new(v(u, w, hi)) for u, w in pts2d]
    n = len(a)
    for i in range(n):
        bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(a)
    bm.faces.new(list(reversed(b)))
    return add_object(name, bm, None, smooth=False)


def panel(name, outline, axis, lo, hi, center, grow, mat, shell=None, gap=0.5):
    """A piece that follows the body surface, sitting `grow` proud, with a seam around it."""
    proud = loft(name, shell_stations(grow), mat)
    cutter = prism("_cut", outline, axis, lo, hi, center)
    boolean(proud, cutter, "INTERSECT")
    discard(cutter)
    inner = loft("_inner", shell_stations(grow - 1.8), None)       # keep only a thin skin
    boolean(proud, inner, "DIFFERENCE")
    discard(inner)
    if shell is not None and gap > 0:
        w = max(abs(p[0]) for p in outline) * 2
        h = max(abs(p[1]) for p in outline) * 2
        sx, sy = (w + 2 * gap) / w, (h + 2 * gap) / h
        groove = prism("_groove", [(u * sx, v * sy) for u, v in outline], axis, lo, hi, center)
        boolean(shell, groove, "DIFFERENCE")
        discard(groove)
    return proud


def cylinder(name, p0, p1, r, mat, seg=48):
    p0, p1 = Vector(p0), Vector(p1)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=seg, radius1=r, radius2=r, depth=(p1 - p0).length)
    rot = Vector((0, 0, 1)).rotation_difference((p1 - p0).normalized()).to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=Matrix.Translation((p0 + p1) / 2) @ rot, verts=bm.verts)
    return add_object(name, bm, mat)


# ================================ legs =================================================
def solve_leg(q):
    K = Vector((LC * math.cos(q), -LC * math.sin(q)))
    P = Vector(PIN)
    d = P - K
    D = d.length
    a = (LT ** 2 - LR ** 2 + D ** 2) / (2 * D)
    h = math.sqrt(max(LT ** 2 - a ** 2, 0.0))
    u = d / D
    n = Vector((u.y, -u.x))
    best = None
    for s in (1, -1):
        T = K + a * u + s * h * n
        W = K + LK * (K - T) / LT
        if best is None or W.y < best[1].y:
            best = (T, W)
    return K, best[0], best[1]


def pitch(a, b):
    return math.atan2(-(b[1] - a[1]), b[0] - a[0])


def import_stl(label, mat):
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=os.path.join(CTX, label + ".stl"))
    ob = (set(bpy.data.objects) - before).pop()
    ob.name = label
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.002)
    bm.to_mesh(ob.data)
    bm.free()
    ob.data.materials.clear()
    ob.data.materials.append(mat)
    smooth_by_angle(ob, 0.5)
    ob.select_set(False)
    return ob


def repose(ob, a_cur, th_cur, a_new, th_new):
    m = (Matrix.Translation((a_new[0], 0, a_new[1])) @ Matrix.Rotation(th_new - th_cur, 4, "Y")
         @ Matrix.Translation((-a_cur[0], 0, -a_cur[1])))
    ob.data.transform(m)


def mirrored(ob, name):
    c = ob.copy()
    c.data = ob.data.copy()
    c.name = name
    c.hide_render, c.hide_viewport = ob.hide_render, ob.hide_viewport
    c.data.transform(Matrix.Scale(-1, 4, (0, 1, 0)))
    c.data.flip_normals()
    bpy.context.scene.collection.objects.link(c)
    return c


def hull_outline(circles, seg=72):
    """Convex hull of circles [(x, z, r)] as an ordered outline."""
    pts = []
    for x, z, r in circles:
        for k in range(seg):
            a = 2 * math.pi * k / seg
            pts.append((x + r * math.cos(a), z + r * math.sin(a)))
    pts = sorted(set((round(p[0], 4), round(p[1], 4)) for p in pts))

    def half(points):
        h = []
        for p in points:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h

    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def prism_y(name, pts, y0, y1, mat=None):
    bm = bmesh.new()
    a = [bm.verts.new((x, y0, z)) for x, z in pts]
    b = [bm.verts.new((x, y1, z)) for x, z in pts]
    n = len(a)
    for i in range(n):
        bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(a)
    bm.faces.new(list(reversed(b)))
    return add_object(name, bm, mat, smooth=False)


def soften(ob, width, segments=4):
    mod = ob.modifiers.new("bevel", "BEVEL")
    mod.width = width
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(50)
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    old = ob.data
    ob.modifiers.remove(mod)
    ob.data = me
    bpy.data.meshes.remove(old)
    smooth_by_angle(ob, 0.7)
    return ob


def link(name, circles, windows, y0, y1, mat, origin, angle, bevel=1.4):
    """A leg link drawn in its own frame (x along the link, z across) and placed at origin/angle."""
    ob = prism_y(name, hull_outline(circles), y0, y1, mat)
    for w in windows:
        cutter = prism_y("_w", hull_outline(w, 24), y0 - 1, y1 + 1)
        boolean(ob, cutter, "DIFFERENCE")
        discard(cutter)
    soften(ob, bevel)
    ob.data.transform(Matrix.Translation((origin[0], 0, origin[1])) @ Matrix.Rotation(angle, 4, "Y"))
    return ob


def cap(name, p, y0, y1, r, mat, bevel=0.5):
    ob = cylinder(name, (p[0], y0, p[1]), (p[0], y1, p[1]), r, mat)
    return soften(ob, bevel, 3)


def harness(K, T, W):
    """Motor (3) + encoder (4) wires: inner face of the shin, round the far side of the knee,
    inside the upper link, into the body beside the pin. Shown only in the see-through renders."""
    K, T, W, P = Vector(K), Vector(T), Vector(W), Vector(PIN)
    u = (W - K).normalized()
    n = Vector((-u.y, u.x))
    if n.dot(-K) > 0:                      # far side = away from the hip
        n = -n
    d = (T - P).normalized()
    pts = [(W - u * 10, 57.0), (K + u * 34 + n * 5.0, 57.0), (K + u * 14 + n * 9.0, 57.0), (K - u * 5 + n * 12.5, 56.5),
           (T + n * 5.5 + d * 2, 55.0), (T - d * 9, 54.0), (P + d * 30, 54.0), (P + d * 11, 53.5),
           (P + d * 9.5, 46.0), (P + d * 6 + Vector((-6, -4)), 40.0), (Vector((6.0, 20.0)), 30.0)]
    cu = bpy.data.curves.new("Harness", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 1.5
    cu.bevel_resolution = 4
    sp = cu.splines.new("NURBS")
    sp.points.add(len(pts) - 1)
    for p, (xz, y) in zip(sp.points, pts):
        p.co = (xz.x, y, xz.y, 1.0)
    sp.order_u = 3
    sp.use_endpoint_u = True
    sp.resolution_u = 12
    tmp = bpy.data.objects.new("_harness", cu)
    bpy.context.scene.collection.objects.link(tmp)
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(dg))
    bpy.data.objects.remove(tmp, do_unlink=True)
    bpy.data.curves.remove(cu)
    ob = bpy.data.objects.new("INT_Harness", me)
    bpy.context.scene.collection.objects.link(ob)
    me.materials.append(material("INT_Wire", (0.95, 0.10, 0.12), rough=0.4, emission=0.6))
    smooth_by_angle(ob, 1.2)
    ob.hide_render = True
    ob.hide_viewport = True
    return ob


def concept_legs(mats, K, T, W):
    """Restyled links. Every pivot stays where the CAD has it: hip-knee 70, knee-wheel 70,
    knee-upper pin 20, upper link 74.5, wheel-end disc r 17.25."""
    H = (0.0, 0.0)
    parts = []
    # thigh (servo-driven link): tapered capsule with two truss windows
    thigh = link("Thigh", [(0, 0, 17.0), (LC, 0, 11.0)],
                 [[(23, 7.3, 2.0), (23, -7.3, 2.0), (42, -5.9, 2.0)],
                  [(38, 6.3, 2.0), (55, 4.6, 2.0), (55, -4.6, 2.0)]],
                 49.25, 57.25, mats["leg"], H, pitch(H, K), 1.6)
    # shin (carries the wheel motor): upper pin - knee - wheel end
    shin = link("Shin", [(-LT, 0, 6.0), (0, 0, 11.0), (LK, 0, 17.25)],
                [[(16.8, 6.2, 1.8), (16.8, -6.2, 1.8), (28.2, 7.2, 1.8), (28.2, -7.2, 1.8)],
                 [(37.8, 8.1, 1.8), (37.8, -8.1, 1.8), (48.2, 9.0, 1.8), (48.2, -9.0, 1.8)]],
                58.25, 63.25, mats["leg"], K, pitch(K, W), 1.2)
    # upper link: slim bar that also hides the motor/encoder harness
    upper = link("UpperLink", [(0, 0, 5.2), (LR, 0, 5.2)], [], 50.25, 57.25, mats["link"], PIN, pitch(PIN, T), 1.6)
    parts += [thigh, shin, upper]
    # collars on the upper link so it seats against the body at the pin and against the shin
    parts.append(cap("UpperLink_CollarBody", PIN, HALF_W + 0.1, 50.4, 5.2, mats["link"], 0.4))
    parts.append(cap("UpperLink_CollarShin", T, 57.1, 58.2, 5.2, mats["link"], 0.3))
    parts.append(harness(K, T, W))
    parts.append(cap("HipCap", H, 57.0, 58.2, 8.5, mats["accent"]))
    parts.append(cap("KneeCap", K, 63.0, 64.5, 6.5, mats["accent"]))
    parts.append(cap("UpperPinCap", T, 63.0, 64.0, 3.2, mats["metal"], 0.3))
    parts.append(cap("LinkPinCap", PIN, 57.0, 58.0, 3.2, mats["metal"], 0.3))
    parts.append(cap("HubCap", W, 77.0, 78.6, 8.0, mats["accent"]))
    return parts


def build_legs(mats):
    q = Q0 + STANCE_DQ
    K, T, W = solve_leg(q)
    H = (0.0, 0.0)
    cur = CUR
    parts = []
    spec = [
        ("BLDC_R", mats["motor"], cur["W"], 0.0, W, 0.0),
        ("Wheel_IN_L001", mats["hub"], cur["W"], 0.0, W, 0.0),
        ("Tire_L001", mats["tire"], cur["W"], 0.0, W, 0.0),
    ]
    if VARIANT.get("legs", "concept") == "cad":
        spec += [
            ("Leg2_R", mats["leg"], H, pitch(H, cur["K"]), H, pitch(H, K)),
            ("Leg1_R", mats["leg"], cur["K"], pitch(cur["K"], cur["W"]), K, pitch(K, W)),
            ("LegL_R", mats["leg"], PIN, pitch(PIN, cur["T"]), PIN, pitch(PIN, T)),
        ]
    for label, mat, a0, t0, a1, t1 in spec:
        ob = import_stl(label, mat)
        repose(ob, a0, t0, a1, t1)
        parts.append(ob)
    if VARIANT.get("legs", "concept") != "cad":
        parts += concept_legs(mats, K, T, W)
    for ob in list(parts):
        parts.append(mirrored(ob, ob.name + "_L"))
    return parts, W


# ================================ build ================================================
def build():
    sc = reset_scene()
    mats = {
        "body": material("Body", BODY_COL, rough=0.42),
        "plate": material("SidePlate", tuple(c * 0.985 for c in BODY_COL), rough=0.45),
        "accent": material("Accent", ACCENT, rough=0.38),
        "glass": material("Visor", (0.012, 0.014, 0.018), rough=0.06, coat=1.0),
        "screen": material("Screen", (0.03, 0.035, 0.045), rough=0.25),
        "eye": material("Eye", (0.25, 0.95, 1.0), rough=0.3, emission=6.0),
        "dark": material("Dark", (0.035, 0.035, 0.04), rough=0.5),
        "metal": material("Metal", (0.75, 0.76, 0.78), rough=0.25, metal=1.0),
        "leg": material("Leg", tuple(c * 0.99 for c in BODY_COL), rough=0.45),
        "link": material("UpperLink", VARIANT.get("link", (0.16, 0.17, 0.19)), rough=0.5),
        "motor": material("Motor", (0.06, 0.06, 0.07), rough=0.35, metal=0.6),
        "hub": material("Hub", (0.92, 0.92, 0.90), rough=0.4),
        "tire": material("Tire", (0.025, 0.025, 0.028), rough=0.85),
        "ground": material("Ground", (0.62, 0.63, 0.66), rough=0.9),
        "jack": material("Jack", (0.95, 0.75, 0.10), rough=0.45),
    }

    # centre shell, crowned across its width, plus a dark core that shows in the seams
    shell = loft("Body_Shell", shell_stations(), mats["body"])
    loft("Body_Core", [(-44.45, -2.0), (44.45, -2.0)], mats["dark"])

    # flat side plates, inset from the silhouette so the shell edge wraps around them
    side = [(44.3, -1.5), (46.2, -1.5), (46.6, -1.62), (46.9, -1.95), (HALF_W, -2.5)]
    plate_r = loft("SidePlate_R", side, mats["plate"])
    mirrored(plate_r, "SidePlate_L")

    # The robot's front is -X (away from the knees); the knees and legs trail behind at +X.
    # front: one clean glass visor with the display behind it
    vis_c = (0.0, DISPLAY_BAY[4])
    fx = (-70, -20)
    panel("Visor", rounded_rect(68, 38, 13), "X", fx[0], fx[1], vis_c, 0.45, mats["glass"], shell)
    # active area of a landscape 1.9" IPS (42.7 x 22.7); smaller I2C OLEDs fit the same bay
    panel("Display_Active", rounded_rect(42.7, 22.7, 2.0, 4), "X", fx[0], -30, vis_c, 0.50, mats["screen"])
    for y in (-10.5, 10.5):
        panel("Eye", rounded_rect(8.0, 13.5, 4.0), "X", fx[0], -30, (y, vis_c[1] + 0.3), 0.60, mats["eye"])

    # top: service hatch over the electronics (the lid), with a status light near the front
    panel("Lid_Hatch", rounded_rect(68, 74, 13), "Z", 26, 70, (0.0, 0.0), 0.35, mats["accent"], shell)
    panel("Status_Light", rounded_rect(9.0, 3.0, 1.5, 6), "Z", 26, 70, (-28.5, 0.0), 0.65, mats["eye"])

    # rear, between the legs: one recessed strip with USB-C, power button and the 3S charge jack
    rear_c = (0.0, 6.0)
    rx = (25, 70)
    panel("Rear_Strip", rounded_rect(60, 18, 9), "X", rx[0], rx[1], rear_c, 0.30, mats["dark"], shell)
    panel("USB_C", rounded_rect(9.4, 3.6, 1.8, 6), "X", rx[0], rx[1], (0.0, rear_c[1]), 0.55, mats["metal"])
    panel("USB_C_Hole", rounded_rect(8.4, 2.6, 1.3, 6), "X", rx[0], rx[1], (0.0, rear_c[1]), 0.65, mats["dark"])
    panel("Charge_Jack", rounded_rect(11, 6.5, 1.6, 4), "X", rx[0], rx[1], (18.0, rear_c[1]), 1.2, mats["jack"])
    panel("Power_Button_Ring", rounded_rect(13, 13, 6.5, 12), "X", rx[0], rx[1], (-18.0, rear_c[1]), 0.6, mats["metal"])
    panel("Power_Button", rounded_rect(9.5, 9.5, 4.75, 12), "X", rx[0], rx[1], (-18.0, rear_c[1]), 1.4, mats["accent"])

    # hip rings on the side plates
    for sgn in (1, -1):
        ring = cylinder("HipRing", (0, sgn * (HALF_W - 0.6), 0), (0, sgn * (HALF_W + 0.5), 0), 21.5, mats["accent"])
        hole = cylinder("_h", (0, sgn * (HALF_W - 2), 0), (0, sgn * (HALF_W + 2), 0), 18.2, None)
        boolean(ring, hole, "DIFFERENCE")
        discard(hole)
        # screws that hold each side plate (the leg + servo module) to the centre shell
        for x, z in ((-37.0, -9.0), (33.0, -12.0), (-33.0, 31.0), (37.0, 10.0)):
            cylinder("PlateScrew", (x, sgn * (HALF_W - 0.9), z), (x, sgn * (HALF_W + 0.05), z), 2.4, mats["dark"], 24)

    if EARS:
        for sgn in (1, -1):
            bm = bmesh.new()
            bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=1.0)
            bmesh.ops.transform(bm, matrix=Matrix.Translation((-26, sgn * 27, 41.5)) @ Matrix.Rotation(sgn * 0.25, 4, "X")
                                @ Matrix.Diagonal((9.0, 4.5, 11.0, 1.0)), verts=bm.verts)
            add_object("Ear", bm, mats["accent"])

    legs, W = build_legs(mats)

    # what is inside (hidden in the beauty renders, shown in the see-through ones)
    inside = []
    servo_mat = material("INT_Servo", (0.10, 0.10, 0.12), rough=0.4)
    for label in ("Servo_23KG_R", "Servo_23KG_L", "ServoHorn_D21_R", "ServoHorn_D21_L"):
        inside.append(import_stl(label, servo_mat))
    batt = import_stl("Battery_3S", material("INT_Battery", (0.10, 0.28, 0.75), rough=0.45))
    batt.data.transform(Matrix.Translation((BATTERY_X0 + 40.3, 0, 0)))       # CAD has the pack front at X = -40.3
    inside.append(batt)
    dx, dw, dh, dt, dz = DISPLAY_BAY
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.transform(bm, matrix=Matrix.Translation((dx + dt / 2, 0, dz)) @ Matrix.Diagonal((dt, dw, dh, 1.0)), verts=bm.verts)
    inside.append(add_object("DisplayModule", bm, material("INT_Display", (0.02, 0.30, 0.16), rough=0.5), smooth=False))
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.transform(bm, matrix=Matrix.Translation((-4.0, 0, 16.0)) @ Matrix.Diagonal((52.0, 76.0, 1.6, 1.0)), verts=bm.verts)
    inside.append(add_object("MainPCB_placeholder", bm, material("INT_PCB", (0.05, 0.38, 0.20), rough=0.5), smooth=False))
    for ob in inside:
        ob.name = "INT_" + ob.name
        ob.hide_render = True
        ob.hide_viewport = True

    # ground under the wheels
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=3000)
    bmesh.ops.translate(bm, vec=(0, 0, W[1] - 32.5), verts=bm.verts)
    add_object("Ground", bm, mats["ground"], smooth=False)
    return W


W_NEW = build()
print("built. wheel centre (X, Z) = (%.1f, %.1f); objects: %d" % (W_NEW[0], W_NEW[1], len(bpy.data.objects)))
