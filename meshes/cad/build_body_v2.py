"""MIPI robot body v2 - split, print-friendly, serviceable.

Replaces the one-piece NEO_BODY + Cap with four printed parts:

  SidePlate_R / SidePlate_L  leg module carrier: hip hole, servo posts, upper-link
                             pin boss, PCB nest rail, wire entry. Prints flat on
                             its outer face, no supports.
  Chassis                    floor + front and rear walls: battery cradle, USB-C,
                             switch and charge-lead openings, bosses for the side
                             plates and the lid. Prints floor-down, no supports.
  Lid                        top cover with PCB hold-down posts. Prints top-down.
  PcbClamp (x2)              optional tab that holds the PCB when the lid is off.

Everything is modelled in the robot base frame (same as base_link in the URDF):
origin on the hip axis midway between the hips, +X toward the knees, +Y toward
the "R" leg, +Z up. Kinematic hard points (hip axis, upper-link pin, outer face
of the side walls) are unchanged from NEO_BODY.

Fasteners: M3 heat-set inserts (4.0 mm hole) and M3 screws throughout.
"""
import math

import FreeCAD as App
import Part

V = App.Vector

# ---- hard points kept from NEO_BODY ------------------------------------------
HALF_W = 47.0                 # outer face of the side walls
HIP_HOLE_D = 10.0             # hole the servo spline / horn hub passes through
PIN = (26.07, 28.67)          # upper-link pivot (X, Z)
PIN_HOLE_D = 3.0

# ---- envelope ----------------------------------------------------------------
PLATE_T = 3.0                 # side plate thickness
WALL = 2.4                    # chassis walls and floor, lid
X_FRONT_IN, X_REAR_IN = 39.5, -41.0
Z_FLOOR = -22.0               # underside of the body (as before)
Z_WALL_TOP = 33.2             # top of chassis walls = underside of lid (clears the pin boss)
Z_TOP = Z_WALL_TOP + WALL
BOTTOM_CHAMFER = 5.0
TOP_RADIUS = 2.4
FIT = 0.15                    # clearance between printed parts

X_FRONT_OUT, X_REAR_OUT = X_FRONT_IN + WALL, X_REAR_IN - WALL
Y_IN = HALF_W - PLATE_T       # inner face of the side plates
Y_CH = Y_IN - FIT             # half width of chassis and lid

# ---- servo (see make_servo_23kg.py), output along +Y on the R side -----------
SERVO_CASE_X = (-10.0, 30.4)
SERVO_HOLES_X = (-14.3, 34.7)
SERVO_HOLES_Z = (-5.0, 5.0)
SERVO_EAR_TOP_Y = 39.07       # ear face that seats on the posts
SERVO_BOSS_D = 13.0
BOSS_SEAT_D, BOSS_SEAT_DEPTH = 14.0, 1.0   # leaves the 2.0 mm wall the servo was designed around

# ---- battery (see make_battery_3s.py) -----------------------------------------
BATT_X = (-32.8, 37.2)
BATT_Z0 = -16.6

# ---- PCB: 51.95 x 76 x 1.51 board without mounting holes ------------------------
PCB_X = (-31.92, 20.03)
PCB_Y = (-37.87, 38.13)
PCB_Z = (14.94, 16.45)
CLAMP_X = -15.5               # PCB clamp screw; clear of the terminal block and the headers
HOLD_DOWN_X = (-8.5, 4.0)     # lid posts that press on the free part of the board edge

# ---- fasteners -----------------------------------------------------------------
INSERT_D, INSERT_DEPTH = 4.0, 5.7
M3_CLEAR = 3.4
CSK_D = 6.4

# chassis bosses the side plates screw into: (X, Z, radius)
PLATE_BOSSES = [(35.0, -15.0, 4.0), (0.0, -15.0, 4.0), (-36.5, -15.0, 4.0),
                (37.5, 27.5, 3.6), (-37.0, 26.0, 4.0)]
# lid posts on the chassis: (X, |Y|)
LID_POSTS = [(35.7, 27.0), (-37.2, 32.5)]

# ---- openings in the rear wall: (Y, Z) -------------------------------------------
USB_C = (-14.35, 17.7)
USB_HOLE_D = 14.0
SWITCH = (-30.0, -3.0)
SWITCH_CUT = (13.2, 8.8)      # KCD11 mini rocker; change to suit the switch used
CHARGE = (30.0, -3.0)
CHARGE_CUT = (18.0, 9.0)      # passes a JST-XH balance plug or an XT30/T-plug

# ---- leg harness entry next to the upper-link pin ---------------------------------
WIRE_PITCH = math.radians(42.0)   # mean direction of the upper link below horizontal
WIRE_R = (7.5, 13.0)
WIRE_W = 5.5


# ================================ helpers ============================================
def solid(s):
    if s.Volume < 0:
        s.reverse()
    return s


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl_x(y, z, r, x0, x1):
    return Part.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def cyl_y(x, z, r, y0, y1):
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def cyl_z(x, y, r, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def prism_y(pts, y0, y1):
    """Polygon given as (x, z) points, extruded from y0 to y1."""
    w = Part.makePolygon([V(x, y0, z) for x, z in pts] + [V(pts[0][0], y0, pts[0][1])])
    return solid(Part.Face(w).extrude(V(0, y1 - y0, 0)))


def inset(pts, d):
    """Inset a convex polygon (list of (x, z)) by d."""
    n = len(pts)
    area = sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
    sgn = 1.0 if area > 0 else -1.0
    lines = []
    for i in range(n):
        (x0, z0), (x1, z1) = pts[i], pts[(i + 1) % n]
        dx, dz = x1 - x0, z1 - z0
        ln = math.hypot(dx, dz)
        nx, nz = -dz / ln * sgn, dx / ln * sgn      # inward normal
        lines.append((x0 + nx * d, z0 + nz * d, dx, dz))
    out = []
    for i in range(n):
        ax, az, adx, adz = lines[i - 1]
        bx, bz, bdx, bdz = lines[i]
        den = adx * bdz - adz * bdx
        t = ((bx - ax) * bdz - (bz - az) * bdx) / den
        out.append((ax + adx * t, az + adz * t))
    return out


def fuse(shapes):
    s = shapes[0].fuse(shapes[1:]) if len(shapes) > 1 else shapes[0]
    return s.removeSplitter()


def cut(s, tools):
    return s.cut(tools).removeSplitter() if tools else s


def mirror_y(s):
    return s.mirror(V(0, 0, 0), V(0, 1, 0))


def outline(z_top, round_top):
    """Side silhouette of the body: chamfered bottom corners, optionally rounded top corners."""
    c = BOTTOM_CHAMFER
    pts = [(X_REAR_OUT + c, Z_FLOOR), (X_FRONT_OUT - c, Z_FLOOR), (X_FRONT_OUT, Z_FLOOR + c)]
    if round_top:
        r = TOP_RADIUS
        for cx, a0 in ((X_FRONT_OUT - r, 0.0), (X_REAR_OUT + r, 90.0)):
            for k in range(7):
                a = math.radians(a0 + 15.0 * k)
                pts.append((cx + r * math.cos(a), z_top - r + r * math.sin(a)))
    else:
        pts += [(X_FRONT_OUT, z_top), (X_REAR_OUT, z_top)]
    pts.append((X_REAR_OUT, Z_FLOOR + c))
    return pts


def wire_slot_axis():
    d = (math.cos(WIRE_PITCH), -math.sin(WIRE_PITCH))
    a = (PIN[0] + WIRE_R[0] * d[0], PIN[1] + WIRE_R[0] * d[1])
    b = (PIN[0] + WIRE_R[1] * d[0], PIN[1] + WIRE_R[1] * d[1])
    return a, b, d


# ================================ parts ================================================
def side_plate():
    """R side plate (outer face at Y = +HALF_W)."""
    y0, y1 = Y_IN, HALF_W
    add = [prism_y(outline(Z_TOP, True), y0, y1)]

    # servo ear posts
    for x in SERVO_HOLES_X:
        for z in SERVO_HOLES_Z:
            add.append(cyl_y(x, z, 4.0, SERVO_EAR_TOP_Y, y0))
    # upper-link pin boss
    add.append(cyl_y(PIN[0], PIN[1], 4.25, y0 - 6.0, y0))

    # spigot that drops inside the chassis walls and floor
    big = outline(80.0, False)
    lip = prism_y(inset(big, WALL + FIT), y0 - 2.5, y0).cut(prism_y(inset(big, WALL + FIT + 1.6), y0 - 2.5, y0))
    lip = lip.common(fuse([box(-60, 60, y0 - 3, y0 + 1, Z_FLOOR, -13.0),
                           box(-60, 0, y0 - 3, y0 + 1, -13.0, 12.5),
                           box(0, 60, y0 - 3, y0 + 1, -13.0, 12.0)]))
    keep_out = [box(x - r - 0.5, x + r + 0.5, y0 - 3, y0 + 1, Z_FLOOR, z + r + 0.5) for x, z, r in PLATE_BOSSES if z < 0]
    add.append(cut(lip, keep_out))

    # PCB nest: shelf under the board edge, guide beside it, stops at both ends
    rx0, rx1 = PCB_X[0] - 2.2, PCB_X[1] + 2.2
    shelf_y = PCB_Y[1] - 1.5          # narrow enough to miss the terminal block pins on the L side
    guide_y = PCB_Y[1] + 0.2
    add.append(box(rx0, rx1, shelf_y, y0, 10.8, PCB_Z[0]))
    add.append(box(rx0, rx1, guide_y, y0, PCB_Z[0], PCB_Z[1]))
    add.append(box(rx0, PCB_X[0] - 0.2, shelf_y, y0, PCB_Z[0], PCB_Z[1]))
    add.append(box(PCB_X[1] + 0.2, rx1, shelf_y, y0, PCB_Z[0], PCB_Z[1]))

    s = fuse(add)

    sub = [cyl_y(0, 0, HIP_HOLE_D / 2.0, y0 - 1, y1 + 1),
           cyl_y(0, 0, BOSS_SEAT_D / 2.0, y0 - 1, y0 + BOSS_SEAT_DEPTH)]
    for x in SERVO_HOLES_X:
        for z in SERVO_HOLES_Z:
            sub.append(cyl_y(x, z, INSERT_D / 2.0, SERVO_EAR_TOP_Y - 0.01, SERVO_EAR_TOP_Y + INSERT_DEPTH))
    # pin: clearance hole from outside, insert from inside
    sub.append(cyl_y(PIN[0], PIN[1], PIN_HOLE_D / 2.0, y0 - 7, y1 + 1))
    sub.append(cyl_y(PIN[0], PIN[1], INSERT_D / 2.0, y0 - 6.01, y0 - 6.0 + INSERT_DEPTH))
    # screws into the chassis, countersunk flush with the outer face
    for x, z, r in PLATE_BOSSES:
        sub.append(cyl_y(x, z, M3_CLEAR / 2.0, y0 - 1, y1 + 1))
        sub.append(Part.makeCone(M3_CLEAR / 2.0, CSK_D / 2.0, 1.6, V(x, y1 - 1.59, z), V(0, 1, 0)))
    # leg harness entry
    a, b, d = wire_slot_axis()
    n = (d[1], -d[0])
    h = WIRE_W / 2.0
    quad = [(a[0] + n[0] * h, a[1] + n[1] * h), (b[0] + n[0] * h, b[1] + n[1] * h),
            (b[0] - n[0] * h, b[1] - n[1] * h), (a[0] - n[0] * h, a[1] - n[1] * h)]
    sub += [prism_y(quad, y0 - 1, y1 + 1), cyl_y(a[0], a[1], h, y0 - 1, y1 + 1), cyl_y(b[0], b[1], h, y0 - 1, y1 + 1)]
    # insert for the PCB clamp screw
    sub.append(cyl_z(CLAMP_X, 41.2, INSERT_D / 2.0, PCB_Z[1] - 5.0, PCB_Z[1] + 0.1))
    return cut(s, sub)


def chassis():
    yh = Y_CH
    o = outline(Z_WALL_TOP, False)
    s = prism_y(o, -yh, yh).cut(prism_y(inset(outline(80.0, False), WALL), -yh - 1, yh + 1))
    add, sub = [s], []
    floor_in = Z_FLOOR + WALL

    # battery cradle: two rails, a rear stop, vent slots between the rails
    for y in (-9.0, 9.0):
        add.append(box(BATT_X[0] + 1.0, BATT_X[1] - 1.0, y - 1.0, y + 1.0, floor_in - 0.1, BATT_Z0))
    add.append(box(BATT_X[0] - 2.2, BATT_X[0] - 0.4, -12.0, 12.0, floor_in - 0.1, BATT_Z0 + 6.0))
    for x in (-20.0, -8.0, 4.0, 16.0, 28.0):
        sub.append(box(x - 1.5, x + 1.5, -7.0, 7.0, Z_FLOOR - 1, floor_in + 1))

    for sgn in (1, -1):
        y_end = sgn * yh
        y_in = sgn * (yh - 8.0)
        ya, yb = min(y_end, y_in), max(y_end, y_in)
        for x, z, r in PLATE_BOSSES:
            add.append(cyl_y(x, z, r, ya, yb))
            if z < 0:                                   # sits on the floor
                add.append(box(x - r, x + r, ya, yb, floor_in - 0.1, z))
            elif x > 0:                                 # hangs off the front wall, 45 deg underside
                add.append(prism_y([(X_FRONT_IN + 0.1, z - r - (X_FRONT_IN - x + r)), (X_FRONT_IN + 0.1, z + r),
                                    (x - r, z + r), (x - r, z)], ya, yb))
            else:                                       # hangs off the rear wall
                add.append(prism_y([(X_REAR_IN - 0.1, z - r - (x + r - X_REAR_IN)), (X_REAR_IN - 0.1, z + r),
                                    (x + r, z + r), (x + r, z)], ya, yb))
            y_hole = (y_end - sgn * INSERT_DEPTH, y_end + sgn * 0.01)
            sub.append(cyl_y(x, z, INSERT_D / 2.0, min(y_hole), max(y_hole)))
        # lid posts
        for x, y in LID_POSTS:
            yc = sgn * y
            if x > 0:
                pts = [(X_FRONT_IN + 0.1, Z_WALL_TOP - 7.6 - (X_FRONT_IN - (x - 3.8))), (X_FRONT_IN + 0.1, Z_WALL_TOP),
                       (x - 3.8, Z_WALL_TOP), (x - 3.8, Z_WALL_TOP - 7.6)]
            else:
                pts = [(X_REAR_IN - 0.1, Z_WALL_TOP - 7.6 - ((x + 3.8) - X_REAR_IN)), (X_REAR_IN - 0.1, Z_WALL_TOP),
                       (x + 3.8, Z_WALL_TOP), (x + 3.8, Z_WALL_TOP - 7.6)]
            add.append(prism_y(pts, yc - 3.8, yc + 3.8))
            sub.append(cyl_z(x, yc, INSERT_D / 2.0, Z_WALL_TOP - INSERT_DEPTH, Z_WALL_TOP + 0.01))

    # openings in the rear wall
    xr0, xr1 = X_REAR_OUT - 1, X_REAR_IN + 1
    sub.append(cyl_x(USB_C[0], USB_C[1], USB_HOLE_D / 2.0, xr0, xr1))
    w, h = SWITCH_CUT
    sub.append(box(xr0, xr1, SWITCH[0] - w / 2, SWITCH[0] + w / 2, SWITCH[1] - h / 2, SWITCH[1] + h / 2))
    w, h = CHARGE_CUT
    r = h / 2.0
    sub.append(box(xr0, xr1, CHARGE[0] - w / 2 + r, CHARGE[0] + w / 2 - r, CHARGE[1] - r, CHARGE[1] + r))
    for dy in (-1, 1):
        sub.append(cyl_x(CHARGE[0] + dy * (w / 2 - r), CHARGE[1], r, xr0, xr1))
    return cut(fuse(add), sub)


def lid():
    yh = Y_CH
    r = TOP_RADIUS
    pts = [(X_REAR_OUT, Z_WALL_TOP), (X_FRONT_OUT, Z_WALL_TOP)]
    for cx, a0 in ((X_FRONT_OUT - r, 0.0), (X_REAR_OUT + r, 90.0)):
        for k in range(7):
            a = math.radians(a0 + 15.0 * k)
            pts.append((cx + r * math.cos(a), Z_TOP - r + r * math.sin(a)))
    add = [prism_y(pts, -yh, yh)]
    # ribs that drop inside the front and rear walls
    add.append(box(X_FRONT_IN - FIT - 1.6, X_FRONT_IN - FIT, -21.0, 21.0, Z_WALL_TOP - 2.0, Z_WALL_TOP + 0.1))
    add.append(box(X_REAR_IN + FIT, X_REAR_IN + FIT + 1.6, -26.0, 26.0, Z_WALL_TOP - 2.0, Z_WALL_TOP + 0.1))
    # posts that hold the PCB down on its nest
    for x in HOLD_DOWN_X:
        for y in (-37.0, 37.0):
            add.append(cyl_z(x, y, 1.8, PCB_Z[1] + 0.2, Z_WALL_TOP + 0.1))
            add.append(Part.makeCone(3.4, 1.8, 3.0, V(x, y, Z_WALL_TOP + 0.1), V(0, 0, -1)))
    sub = []
    for sgn in (1, -1):
        for x, y in LID_POSTS:
            sub.append(cyl_z(x, sgn * y, M3_CLEAR / 2.0, Z_WALL_TOP - 1, Z_TOP + 1))
            sub.append(Part.makeCone(M3_CLEAR / 2.0, CSK_D / 2.0, 1.6, V(x, sgn * y, Z_TOP - 1.59), V(0, 0, 1)))
    return cut(fuse(add), sub)


def pcb_clamp():
    """R-side tab; overlaps the PCB edge by about 1.5 mm."""
    z0 = PCB_Z[1] + 0.05
    s = box(CLAMP_X - 3.0, CLAMP_X + 3.0, PCB_Y[1] - 1.6, Y_IN - FIT, z0, z0 + 2.0)
    return s.cut(cyl_z(CLAMP_X, 41.2, M3_CLEAR / 2.0, z0 - 1, z0 + 3))


def build_shapes():
    plate_r = side_plate()
    clamp_r = pcb_clamp()
    return {
        "SidePlate_R": plate_r,
        "SidePlate_L": mirror_y(plate_r),
        "Chassis": chassis(),
        "Lid": lid(),
        "PcbClamp_R": clamp_r,
        "PcbClamp_L": mirror_y(clamp_r),
    }


COLORS = {
    "SidePlate_R": (0.93, 0.93, 0.90), "SidePlate_L": (0.93, 0.93, 0.90),
    "Chassis": (0.80, 0.82, 0.85), "Lid": (0.98, 0.72, 0.25),
    "PcbClamp_R": (0.25, 0.25, 0.28), "PcbClamp_L": (0.25, 0.25, 0.28),
}


def add_to_document(doc, base_to_global=None, group_name="BodyV2"):
    """Create/replace the v2 parts in `doc`. `base_to_global` places the base frame in the document."""
    grp = doc.getObject(group_name) or doc.addObject("App::DocumentObjectGroup", group_name)
    made = {}
    for name, shape in build_shapes().items():
        obj = doc.getObject("V2_" + name) or doc.addObject("Part::Feature", "V2_" + name)
        obj.Label = name
        obj.Shape = shape
        obj.Placement = base_to_global or App.Placement()
        if obj not in grp.Group:
            grp.addObject(obj)
        try:
            obj.ViewObject.ShapeColor = COLORS[name]
        except Exception:
            pass
        made[name] = obj
    doc.recompute()
    return made


if __name__ == "__main__":
    add_to_document(App.ActiveDocument)
