"""MIPI robot legs v3 - restyled links with a hidden wire run, every hole kept where it was.

Each link is built in the local frame of the body it replaces, so it takes that body's placement:
  Thigh      replaces Leg2_x  (servo-driven link)   x along knee -> hip,   plate y -8 .. 0
  Shin       replaces Leg1_x  (carries the motor)   x along knee -> wheel, plate y -5 .. 0
  UpperLink  replaces LegL_x  (rocker to the body)  x along T -> body pin, plate y -6 .. 0
The R parts are built here; the L parts are their mirror image in local Z.

Kept exactly as in the old parts (hard points): hip-knee 70, knee-wheel 70, knee-upper pin 20,
upper link 74.5; every hole, slot, boss and the horn recess; the whole wheel-end disc of the shin
on its motor face; all plate thicknesses.

New
  - Wire run for the motor (3) + encoder (4) leads: out of the motor window on the inner face of
    the shin, along its far rail, round the far side of the knee bearing, across to the upper link
    just below the T pin, along the inner face of the upper link and through a pad at the body pin
    straight into the wire hole of the side plate. The run is an open channel with small tabs
    reaching over it alternately from either wall, each leaving a 1.5 mm gap: press the leads in
    sideways under the tabs; no connector has to be threaded through anything. A through-slot at
    the bend beside the motor lets the 3 motor leads drop from the motor face into the channel.
  - The upper link gets a pad at the body end that fills the old 3.25 mm gap to the side plate
    (FIT clear) and shrouds the leads where they cross into the body.
  - Lightening windows in the thigh and the shin; the upper link is widened only on the side away
    from the thigh, because over the hip range the thigh passes 4.5 mm from its axis.

Run inside FreeCAD:  exec(open(".../build_legs_v3.py").read());  shapes = build_leg_shapes()
"""
import math

import FreeCAD as App
import Part

V = App.Vector

# ------------------------------ hard points (from the existing parts) ------------------------
THIGH_T, THIGH_HIP, THIGH_KNEE = 8.0, (35.0, 15.0), (-35.0, 10.0)      # (x, outer radius)
SHIN_T, SHIN_KNEE_X, SHIN_WHEEL, SHIN_PIN_X = 5.0, -35.0, (35.0, 17.25), -55.0
LINK_T, LINK_HALF = 6.0, 37.25
PLATE_GAP_Y = -11.25           # local y of the side-plate face seen from the upper link (58.25 -> 47.0)
PIN = (26.07, 28.67)
LC, LK, LT, LR = 70.0, 70.0, 20.0, 74.5
Q0 = 0.359317
HIP_RANGE = (-0.11, 0.24)      # URDF limits of the R hip about Q0
PLATE_WIRE_HOLE = (28.75, 20.07)      # base (X, Z) of the wire hole in the side plate

# ------------------------------ new geometry --------------------------------------------------
FIT = 0.1
SHIN_KNEE_R = 12.5             # was 10: room for the wire run round the bearing
SHIN_PIN_R = 6.0               # was 5
RAIL_IN = 3.7                  # wire run centreline, measured in from the far edge of the shin
RUN_W, RUN_D = 4.2, 2.6        # wire channel: width / depth
RUN_GAP = 1.5                  # opening left beside each retaining tab, to press the leads in
TAB_LEN, TAB_T, TAB_PITCH = 3.0, 1.0, 7.0      # tab length along the run / thickness / spacing (sides alternate)
MOTOR_SLOT = (3.0, 6.5)        # through-slot for the 3 motor leads beside the motor: width, length
SHIN_EXIT = 6.5                # the run ends this far from the upper pin
LINK_FAR, LINK_NEAR = 5.5, 3.0 # half widths of the upper link: away from / toward the thigh
LINK_RUN_Z = -1.25             # centreline of the run on the upper link
LINK_ENTRY = 8.0               # where the leads come across from the shin, measured from the T pin
PAD_R = (5.2, 5.5)             # pad radius at the pin / round the wire passage
PASSAGE_D = 6.6
WINDOW_R = 2.0
CHAMFER = 0.8


# ================================ helpers ====================================================
def cyl(x, z, r, y0, y1):
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def prism(pts, y0, y1):
    face = Part.Face(Part.makePolygon([V(x, y0, z) for x, z in pts] + [V(pts[0][0], y0, pts[0][1])]))
    s = face.extrude(V(0, y1 - y0, 0))
    if s.Volume < 0:
        s.reverse()
    return s


def tangent_pts(c1, r1, c2, r2):
    """Outer tangent points of two circles: (p1+, p2+, p2-, p1-), + on the left of c1 -> c2."""
    dx, dz = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dz)
    a0 = math.atan2(dz, dx)
    b = math.acos((r1 - r2) / d)
    out = []
    for c, r, s in ((c1, r1, 1), (c2, r2, 1), (c2, r2, -1), (c1, r1, -1)):
        out.append((c[0] + r * math.cos(a0 + s * b), c[1] + r * math.sin(a0 + s * b)))
    return out


def capsule(c1, r1, c2, r2, y0, y1):
    return [cyl(c1[0], c1[1], r1, y0, y1), cyl(c2[0], c2[1], r2, y0, y1), prism(tangent_pts(c1, r1, c2, r2), y0, y1)]


def path_solid(pts, w, y0, y1, closed=False):
    """A run of width w along a polyline, round at every vertex."""
    out = [cyl(x, z, w / 2.0, y0, y1) for x, z in pts]
    pairs = list(zip(pts[:-1], pts[1:])) + ([(pts[-1], pts[0])] if closed else [])
    for (x0, z0), (x1, z1) in pairs:
        L = math.hypot(x1 - x0, z1 - z0)
        if L < 1e-6:
            continue
        nx, nz = -(z1 - z0) / L * w / 2.0, (x1 - x0) / L * w / 2.0
        out.append(prism([(x0 + nx, z0 + nz), (x1 + nx, z1 + nz), (x1 - nx, z1 - nz), (x0 - nx, z0 - nz)], y0, y1))
    return out


def window(pts, r, y0, y1):
    """Convex window with rounded corners; pts are its sharp corners (counter-clockwise or clockwise)."""
    cx = sum(p[0] for p in pts) / len(pts)
    cz = sum(p[1] for p in pts) / len(pts)
    inset = []
    n = len(pts)
    for i in range(n):
        p, a, b = pts[i], pts[i - 1], pts[(i + 1) % n]
        u = ((a[0] - p[0]), (a[1] - p[1]))
        v = ((b[0] - p[0]), (b[1] - p[1]))
        lu, lv = math.hypot(*u), math.hypot(*v)
        u, v = (u[0] / lu, u[1] / lu), (v[0] / lv, v[1] / lv)
        half = math.acos(max(-1.0, min(1.0, u[0] * v[0] + u[1] * v[1]))) / 2.0
        bis = (u[0] + v[0], u[1] + v[1])
        lb = math.hypot(*bis)
        k = r / math.sin(half)
        inset.append((p[0] + bis[0] / lb * k, p[1] + bis[1] / lb * k))
    return [prism(inset, y0, y1)] + path_solid(inset, 2 * r, y0, y1, closed=True)


def fuse(shapes):
    shapes = list(shapes)
    s = shapes[0] if len(shapes) == 1 else shapes[0].multiFuse(shapes[1:])
    return s.removeSplitter()


def cut(s, tools):
    return s.cut(fuse(tools) if len(tools) > 1 else tools[0])


def run_cut(pts, y_face, into, extra=()):
    """Open channel RUN_W wide and RUN_D deep along pts, cut from the face at y_face toward +into
    (into = +1 or -1 along local y). `extra` are further stretches cut to the same depth."""
    a, b = sorted((y_face - into * 0.01, y_face + into * RUN_D))
    out = path_solid(pts, RUN_W, a, b)
    for seg in extra:
        out += path_solid(seg, RUN_W, a, b)
    return out


def run_tabs(pts, y_face, into, skip=lambda s, p: False, first=5.0, last=5.0):
    """Small retaining tabs over the channel, alternately from the left and the right wall. Each
    leaves RUN_GAP open on the far side, so the leads are pressed in sideways under it and
    cannot spring out. skip(s, point) drops a tab (s = distance along the run)."""
    segs, total = [], 0.0
    for (x0, z0), (x1, z1) in zip(pts[:-1], pts[1:]):
        L = math.hypot(x1 - x0, z1 - z0)
        if L > 1e-6:
            segs.append((total, L, (x0, z0), ((x1 - x0) / L, (z1 - z0) / L)))
            total += L
    out, side, s = [], 1.0, first
    a, b = sorted((y_face, y_face + into * TAB_T))
    while s <= total - last:
        s0, L, p0, t = [g for g in segs if g[0] <= s][-1]
        px, pz = p0[0] + t[0] * (s - s0), p0[1] + t[1] * (s - s0)
        if not skip(s, (px, pz)):
            nx, nz = -t[1] * side, t[0] * side                    # toward the wall this tab grows from
            w0, w1 = RUN_W / 2.0 + 0.4, RUN_GAP - RUN_W / 2.0     # from inside the wall to RUN_GAP short of the far wall
            h = TAB_LEN / 2.0
            corners = [(px + nx * w0 - t[0] * h, pz + nz * w0 - t[1] * h), (px + nx * w0 + t[0] * h, pz + nz * w0 + t[1] * h),
                       (px - nx * w1 + t[0] * h * 0.6, pz - nz * w1 + t[1] * h * 0.6), (px - nx * w1 - t[0] * h * 0.6, pz - nz * w1 - t[1] * h * 0.6)]
            out.append(prism(corners, a, b))
            side = -side
        s += TAB_PITCH
    return out


def soften(s, y_face, size=CHAMFER, keep=None):
    """Chamfer the outline of the big flat face at local y = y_face; edges whose midpoint
    satisfies keep(point) are left sharp."""
    best = None
    for f in s.Faces:
        if f.Surface.__class__.__name__ == "Plane" and abs(f.Surface.Axis.y) > 0.99 and abs(f.CenterOfMass.y - y_face) < 1e-3:
            if best is None or f.Area > best.Area:
                best = f
    if best is None:
        return s
    edges = [e for e in best.OuterWire.Edges if keep is None or not keep(e.valueAt((e.FirstParameter + e.LastParameter) / 2.0))]
    try:
        out = s.makeChamfer(size, edges)
        if out.isValid() and out.Volume > 0.9 * s.Volume:
            return out
    except Exception:
        pass
    return s


def one(s, name):
    sol = sorted(s.Solids, key=lambda k: -k.Volume)
    if len(sol) != 1:
        print("  ! %s: %d solids %s" % (name, len(sol), [round(k.Volume, 2) for k in sol[1:]]))
    return sol[0]


# ================================ thigh ======================================================
def thigh():
    (hx, hr), (kx, kr) = THIGH_HIP, THIGH_KNEE
    t = THIGH_T
    body = fuse(capsule((kx, 0), kr, (hx, 0), hr, -t, 0) + [cyl(kx, 0, 3.0, -t - 1.0, -t)])
    h = [cyl(hx, 0, 3.5, -t - 1, 1), cyl(hx, 0, 10.5, -2.0, 1),                     # horn screw, horn recess
         cyl(kx, 0, 1.5, -t - 2, 1)]                                                # knee bolt
    for dx, dz in ((0, 7.5), (0, -7.5), (7.5, 0), (-7.5, 0)):
        h.append(cyl(hx + dx, dz, 0.5, -7.0, -2.0 + 0.01))                          # horn screw pilots

    def edge(x):                                # half height of the outline at x
        return kr + (x - kx) * (hr - kr) / (hx - kx)

    for x0, x1 in ((-21.0, -4.0), (0.0, 17.0)):
        a, b = edge(x0) - 3.6, edge(x1) - 3.6
        h += window([(x0, -a), (x1, -b), (x1, b), (x0, a)], WINDOW_R, -t - 1, 1)
    s = cut(body, h)
    return one(soften(s, -t), "Thigh")


# ================================ shin =======================================================
def shin_run():
    """Centreline of the wire run on the inner face of the shin, from the motor window to the exit."""
    K, W = (SHIN_KNEE_X, 0.0), (SHIN_WHEEL[0], 0.0)
    rk, rw = SHIN_KNEE_R - RAIL_IN, SHIN_WHEEL[1] - RAIL_IN
    pk, pw, _, _ = tangent_pts(K, rk, W, rw)              # far side (+z)
    # leave the window near its edge, climb to the rail, follow it to the knee
    slope = (pw[1] - pk[1]) / (pw[0] - pk[0])
    x1 = 20.0
    pts = [(29.0, 0.5), (x1, pk[1] + (x1 - pk[0]) * slope), pk]
    # round the far side of the bearing, then straight to the exit below the upper pin
    E = (SHIN_PIN_X + SHIN_EXIT, 0.0)
    a0 = math.atan2(pk[1] - K[1], pk[0] - K[0])
    a1 = math.pi - math.acos(rk / (K[0] - E[0]))
    n = 8
    for i in range(1, n + 1):
        a = a0 + (a1 - a0) * i / n
        pts.append((K[0] + rk * math.cos(a), K[1] + rk * math.sin(a)))
    pts.append(E)
    return pts


def shin():
    t = SHIN_T
    K, W, Tp = (SHIN_KNEE_X, 0.0), (SHIN_WHEEL[0], 0.0), (SHIN_PIN_X, 0.0)
    body = fuse(capsule(Tp, SHIN_PIN_R, K, SHIN_KNEE_R, -t, 0) + capsule(K, SHIN_KNEE_R, W, SHIN_WHEEL[1], -t, 0))
    h = [cyl(K[0], 0, 5.0, -t - 1, 1), cyl(Tp[0], 0, 2.5, -t - 1, 1)]               # knee bearing, upper pin
    for s in (1, -1):                                                               # motor screw slots
        h += [cyl(W[0], s * 9.25, 1.3, -t - 1, 1), cyl(W[0], s * 10.25, 1.3, -t - 1, 1),
              prism([(W[0] - 1.3, s * 9.25), (W[0] + 1.3, s * 9.25), (W[0] + 1.3, s * 10.25), (W[0] - 1.3, s * 10.25)], -t - 1, 1)]
    h += window([(27.5, -4.5), (42.5, -4.5), (42.5, 4.5), (27.5, 4.5)], 1.0, -t - 1, 1)   # encoder / lead window

    def edge(x):                                # half height of the outline between knee and wheel
        return SHIN_KNEE_R + (x - K[0]) * (SHIN_WHEEL[1] - SHIN_KNEE_R) / (W[0] - K[0])

    for x0, x1 in ((-19.0, -3.0), (3.0, 16.0)):
        lo0, lo1 = -(edge(x0) - 4.5), -(edge(x1) - 4.5)
        hi0, hi1 = edge(x0) - RAIL_IN - RUN_W / 2 - 1.8, edge(x1) - RAIL_IN - RUN_W / 2 - 1.8
        h += window([(x0, lo0), (x1, lo1), (x1, hi1), (x0, hi0)], WINDOW_R, -t - 1, 1)
    run = shin_run()
    h += run_cut(run, -t, +1)
    # motor leads: a slot right through the plate at the bend of the run, just outside the motor
    # body (r 17.15), so the 3 phase leads drop from the motor face straight into the channel
    (bx, bz), (cx, cz) = run[1], run[2]
    L = math.hypot(cx - bx, cz - bz)
    ux, uz = (cx - bx) / L, (cz - bz) / L
    slot = [(bx, bz), (bx + ux * (MOTOR_SLOT[1] - MOTOR_SLOT[0]), bz + uz * (MOTOR_SLOT[1] - MOTOR_SLOT[0]))]
    h += path_solid(slot, MOTOR_SLOT[0], -t - 1, 1)
    s = cut(body, h)
    s_bend = math.hypot(run[1][0] - run[0][0], run[1][1] - run[0][1])
    tabs = run_tabs(run, -t, +1, skip=lambda d, p: s_bend - 2.5 < d < s_bend + MOTOR_SLOT[1] + 1.5, first=6.0, last=6.0)
    s = s.multiFuse([tb.common(body) for tb in tabs]).removeSplitter()
    # chamfer the outline on the motor face, then put the wheel-end disc back exactly as it was
    disc = s.common(cyl(W[0], 0, SHIN_WHEEL[1], -t, 0))
    s = soften(s, 0.0, 0.5, keep=lambda p: math.hypot(p.x - W[0], p.z) < SHIN_WHEEL[1] + 0.05)
    return one(s.fuse(disc).removeSplitter(), "Shin")


# ================================ upper link =================================================
def link_passage():
    """Local (x, z) of the wire passage: over the side-plate hole when the hip is mid-range."""
    q = Q0 + sum(HIP_RANGE) / 2.0
    K = (LC * math.cos(q), -LC * math.sin(q))
    Tm = solve_T(K)
    ux, uz = (PIN[0] - Tm[0]) / LR, (PIN[1] - Tm[1]) / LR          # local +x in the base frame
    vx, vz = PLATE_WIRE_HOLE[0] - PIN[0], PLATE_WIRE_HOLE[1] - PIN[1]
    return LINK_HALF + vx * ux + vz * uz, vx * (-uz) + vz * ux      # local z = x rotated +90 deg (base X, Z)


def solve_T(K):
    dx, dz = PIN[0] - K[0], PIN[1] - K[1]
    D = math.hypot(dx, dz)
    a = (LT ** 2 - LR ** 2 + D ** 2) / (2 * D)
    hh = math.sqrt(max(LT ** 2 - a ** 2, 0.0))
    ux, uz = dx / D, dz / D
    best = None
    for s in (1, -1):
        T = (K[0] + a * ux + s * hh * uz, K[1] + a * uz - s * hh * ux)
        W = (K[0] + LK * (K[0] - T[0]) / LT, K[1] + LK * (K[1] - T[1]) / LT)
        if best is None or W[1] < best[1][1]:
            best = (T, W)
    return best[0]


def upper_link():
    t = LINK_T
    Tp, Pp = (-LINK_HALF, 0.0), (LINK_HALF, 0.0)
    px, pz = link_passage()
    y_pad = PLATE_GAP_Y + FIT + 0.05
    half = (LINK_FAR + LINK_NEAR) / 2.0
    zc = (LINK_NEAR - LINK_FAR) / 2.0
    parts = capsule((Tp[0], zc), half, (Pp[0] - 6.0, zc), half, -t, 0)             # bar, widened on the far side only
    parts += [cyl(Tp[0], 0, 5.0, -t - 2.0, 0)]                                      # T end with its original boss
    parts += capsule(Pp, PAD_R[0], (px, pz), PAD_R[1], y_pad, 0)                    # body end: pad down to the side plate
    body = fuse(parts)
    h = [cyl(Tp[0], 0, 2.5, -t - 3, 1), cyl(Pp[0], 0, 2.5, y_pad - 1, 1)]           # the two pin holes
    # wire run on the inner face, entered from the thigh side just below the T pin
    x_in = Tp[0] + LINK_ENTRY
    run = [(x_in, LINK_RUN_Z), (px - 12.0, LINK_RUN_Z), (px, pz)]
    h += run_cut(run, -t, +1, extra=([(x_in, LINK_RUN_Z), (x_in + 0.5, LINK_NEAR + 1.0)],))
    # through the pad: an open channel to the passage, and the passage itself straight to the plate
    h += path_solid([(px - 12.0, LINK_RUN_Z), (px, pz)], RUN_W, y_pad - 1, -t + 0.01)
    h.append(cyl(px, pz, PASSAGE_D / 2.0, y_pad - 1, -t + RUN_D))
    s = cut(body, h)
    tabs = run_tabs(run, -t, +1, skip=lambda d, p: p[0] > px - 13.0, first=7.0, last=2.0)
    s = s.multiFuse([tb.common(body) for tb in tabs]).removeSplitter()
    return one(soften(s, 0.0, 0.5), "UpperLink")


# ================================ assembly ===================================================
BUILDERS = [("Thigh", thigh, "Leg2"), ("Shin", shin, "Leg1"), ("UpperLink", upper_link, "LegL")]
COLORS = {"Thigh": (0.89, 0.88, 0.85), "Shin": (0.89, 0.88, 0.85), "UpperLink": (0.16, 0.17, 0.19)}


def build_leg_shapes():
    """{name: (R shape, L shape, label stem of the body it replaces)}, all in local link frames."""
    out = {}
    for name, fn, old in BUILDERS:
        r = fn()
        l = r.mirror(V(0, 0, 0), V(0, 0, 1))
        out[name] = (r, l, old)
        print("%-10s valid %s solids %d vol %.0f mm3 (%.1f g PLA)" % (name, r.isValid(), len(r.Solids), r.Volume, r.Volume * 1.24e-3))
    return out


def link_placement(name, q):
    """Placement of an R link in the robot base frame for the hip angle q (rad, URDF sign)."""
    K = (LC * math.cos(q), -LC * math.sin(q))
    T = solve_T(K)
    W = (K[0] + LK * (K[0] - T[0]) / LT, K[1] + LK * (K[1] - T[1]) / LT)
    if name == "Thigh":
        a, b, y, ys = K, (0.0, 0.0), 49.25, -1.0
    elif name == "Shin":
        a, b, y, ys = K, W, 63.25, 1.0
    else:
        a, b, y, ys = T, PIN, 58.25, 1.0
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    X = V((b[0] - a[0]) / L, 0, (b[1] - a[1]) / L)
    Y = V(0, ys, 0)
    Z = X.cross(Y)
    m = App.Matrix(X.x, Y.x, Z.x, (a[0] + b[0]) / 2.0, X.y, Y.y, Z.y, y, X.z, Y.z, Z.z, (a[1] + b[1]) / 2.0, 0, 0, 0, 1)
    return App.Placement(m)


MIRROR_Y = App.Matrix(1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
MIRROR_Z = App.Matrix(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1)


def side_placement(name, q, side):
    """Base-frame placement of a link: the L leg is the mirror image of the R leg (the L shape is
    the R shape mirrored in local Z, so the placement stays a proper rotation)."""
    p = link_placement(name, q)
    if side == "R":
        return p
    return App.Placement(MIRROR_Y.multiply(p.toMatrix()).multiply(MIRROR_Z))


def add_to_document(doc, shapes, base_to_global, q_by_side, group_name="LegsV3"):
    """Add the links as V3_<name>_<side>, posed for the hip angle of each side (q_by_side = {"R": q, "L": q}).
    The old leg bodies are hidden, not removed."""
    grp = doc.getObject(group_name) or doc.addObject("App::DocumentObjectGroup", group_name)
    made = {}
    for name, (r, l, old) in shapes.items():
        for side, s in (("R", r), ("L", l)):
            o = doc.getObject("V3_%s_%s" % (name, side)) or doc.addObject("Part::Feature", "V3_%s_%s" % (name, side))
            o.Label = "%s_%s" % (name, side)
            o.Shape = s
            o.Placement = base_to_global.multiply(side_placement(name, q_by_side[side], side))
            if o not in grp.Group:
                grp.addObject(o)
            if App.GuiUp:
                o.ViewObject.ShapeColor = COLORS[name]
            made[o.Label] = o
    for o in doc.Objects:
        if App.GuiUp and o.TypeId == "PartDesign::Body" and o.Label in [old + s for _, _, old in BUILDERS for s in ("_R", "_L")]:
            o.ViewObject.Visibility = False
    doc.recompute()
    return made
