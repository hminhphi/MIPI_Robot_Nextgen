"""MIPI robot body v3 - the approved concept A (meshes/concept) turned into printable parts.

Everything is in the robot base frame: origin on the hip axis mid-body, +X toward the knees
(the robot's REAR; its front is -X), +Y toward the R leg, +Z up. Units: mm.

Parts
  Shell_Center   soft tube (superellipse silhouette, crowned across its width), open at both
                 Y ends. Meant to be printed standing on one Y end: the silhouette lies in the
                 layer plane and every internal feature has 45 degree lead-ins along Y.
  SidePlate_R/L  3 mm plates that carry the hip servo (both ears kept, 4 screws into posts),
                 the upper-link pin and the hip opening. The R plate also holds the speaker: a snap
                 frame on its inside, a grille through it. One plate + servo + leg comes off as a
                 module after 4 screws. Print outer face down.
  Lid            top service hatch, 4 screws into inserts.
  Visor          front bezel, flat back. The shell is cut right through behind it; the visor
                 seats on a flange and takes 4 countersunk M3 screws into heat-set inserts. The
                 display module (1.77" TFT) drops into a pocket of that flange from the front and
                 the visor holds it there: no screw of its own, nothing to reach inside the body.
  Rear_Inlay     dark inlay of the rear service strip (USB-C, power button, charge plug), flat back.
  Deck           one flat plate over the servos and the pack, with the PCB standoff holes. It goes
                 in through the lid opening (front edge first, then slid back) and screws onto
                 four lugs of the side plates; all four screws are reachable from above.
  Switch_Cap     push-on cap for the lever of the power switch.
  HipRing_R/L    cosmetic accent rings.

Fits: FIT is the gap round every inset part (lid, visor, inlay, hip ring, side-plate spigot),
SEAT the gap under a seated face. Both are small on purpose - tune them to the printer.

Hard points kept from the existing assembly (do not change): hip axis, upper-link pin at
(26.07, 28.67), outer faces of the side plates at Y = +-47, hip hole D10 with the servo boss
seated at Y = 45, servo ear face at Y = 39.07 and its 4 holes.

Run inside FreeCAD:  exec(open(".../build_body_v3.py").read());  shapes = build_shapes()
"""
import math
import time

import FreeCAD as App
import Part

V = App.Vector

# ------------------------------ silhouette (same numbers as the concept) --------------------
CX, CZ = -2.5, 11.0
A, B = 45.5, 33.5              # half length / half height at the shell ends
N_EXP = 3.6
TAPER = 0.14                   # the top drops toward the front
CROWN = 2.2                    # bulge across the width
CROWN_HALF = 44.5

HALF_W = 47.0                  # outer face of the side plates (hard point)
PLATE_T = 3.0
YE = HALF_W - PLATE_T          # shell end plane
WALL = 2.4
SHOULDER_DROP = 3.0            # the shell rolls in by this much at its ends ...
SH_R = SHOULDER_DROP / (1.0 - math.cos(math.radians(45.0)))     # ... on an arc that stops at 45 deg
YS = YE - SH_R * math.sin(math.radians(45.0))
PLATE_INSET = -1.5             # side-plate outline relative to the silhouette

# ------------------------------ fits ----------------------------------------------------------
FIT = 0.1                      # gap round the edge of an inset part
SEAT = 0.05                    # gap under a seated face

# ------------------------------ fasteners ----------------------------------------------------
INSERT_D = 4.0                 # hole for an M3 heat-set insert (OD 4.6, L 4)
INSERT_L = 5.5
M3_CLEAR = 3.4
M3_HEAD_D = 6.2                # counterbore for a button / cap head
M3_HEAD_H = 1.7
M2_PILOT = 1.8                 # self-tapping M2 into plastic

# ------------------------------ hard points --------------------------------------------------
PIN = (26.07, 28.67)
HIP_HOLE_D = 10.0
SERVO_BOSS_D = 13.0
SERVO_BOSS_TOP_Y = 45.0
SERVO_EAR_Y = 39.07            # ear face that seats on the posts
SERVO_HOLES_X = (-34.7, 14.3)
SERVO_HOLES_Z = (-5.0, 5.0)
SERVO_CASE_X = (-30.4, 10.0)

# ------------------------------ layout -------------------------------------------------------
# plate-to-shell screws (X, Z): upper front, rear, lower front, lower rear
BOSSES = [(-34.0, 30.0), (36.0, 17.0), (-22.0, -14.8), (22.0, -14.8)]
BOSS_R = 4.2
BOSS_L = 9.0
BOSS_REACH = 10.0              # how far the boss web runs toward the wall
BOSS_LEAD = 13.0

LID = (68.0, 74.0, 13.0)       # X size, Y size, corner radius; centred on (0, 0)
LID_GAP = FIT
LID_PROUD = 0.35
# rear lid screws sit in the corners, clear of the rear tab of the PCB (Y -26 .. 7.5) when it goes in;
# the front ones stay further in, so the screwdriver still reaches the front deck screws at Y +-31
LID_SCREWS = [(-27.5, 22.0), (27.5, 28.5), (-27.5, -22.0), (27.5, -28.5)]
LID_TAB_T = 4.5                # tab thickness at the screw (through hole for an M3 insert, L 3-4)
LID_TAB_R = 3.5                # eye radius round the insert
LID_RAIL_T = 1.6               # thin ledge under the front and rear edges of the lid
LID_RAIL_W = 2.5
LID_RAIL_Y = 24.0
STATUS_SLOT = (15.8, -3.5, 3.0, 9.0)        # x, y, size along X, size along Y - straight above the RGB LED of the PCB
# Speaker N3: 35 x 16 x 5 mm (X, Z, Y), 8 ohm 3 W, standing against the inside of the right side plate
# above the deck lugs and below the spigot ring, beside the PCB and clear of the deck's way in.
SPK = (35.0, 16.0, 5.0)
SPK_C = (-3.0, 24.4)           # centre X, Z
SPK_FIT = 0.05                 # gap per side in the frame
SPK_WALL = 1.2                 # frame wall
SPK_LIP = (0.4, 12.0)          # snap lips on the two long walls: overhang, length
SPK_GRILLE = (26.0, 8.0, 1.5, 2.6, 25.0)   # ellipse X, Z; hole diameter; pitch; centre Z (kept clear of the hip-ring groove)

VISOR = (68.0, 38.0, 13.0)     # Y size, Z size, corner radius
VISOR_Z = 11.5
VISOR_PROUD = 0.45
VISOR_MIN_T = 1.0              # thinnest point of the flat-backed visor (its upper corners)
VISOR_LIP = 0.8                # visor left in front of the display at its thinnest (module corners)
VISOR_SCREWS = (29.8, 9.0)     # |y| and |z - VISOR_Z| of the 4 countersunk M3 screws
# Display: the 1.77" TFT 128 x 160 SPI module (blue PCB), lying on its side. From its maker's drawing:
# PCB 50.86 x 35.58 x 1.26; the glass on it, 43.00 x 34.02 x 2.74, starts 3.86 from the pin edge; the active
# area, 35.04 x 28.03, is centred 23.43 from the pin edge - 2.0 nearer the pins than the middle of the PCB.
# The 8 pins (2.54 pitch) and two of the four 2.6 mm holes are 2.05 from the pin edge.
DISPLAY_PCB = (50.86, 35.58, 1.26)             # along Y, along Z, thickness
DISPLAY_GLASS = (43.00, 34.02, 2.74, 3.86)     # along Y, along Z, thickness, where it starts from the pin edge
DISPLAY_AA = (35.04, 28.03, 23.43)             # active area along Y, along Z, its centre from the pin edge
DISPLAY_HOLES = (29.80, 46.80, 2.6)            # hole pattern across (Z), along (Y), diameter
DISPLAY_PINS = (2.05, 8)                       # pin row: distance from the pin edge, number of pins
DISPLAY_PIN_SIDE = -1                          # the pin edge points to -Y (robot left)
# Y of the middle of the PCB. With +2.0 the picture would be exactly central, but the long end of the PCB
# would then leave 0.3 mm of wall next to two inserts of the visor screws; with +1.0 that wall is 1.3 mm
# and the picture sits 1.0 mm left of centre.
DISPLAY_Y = 1.0
DISPLAY_MODULE = (DISPLAY_PCB[0], DISPLAY_PCB[1], DISPLAY_PCB[2] + DISPLAY_GLASS[2])       # Y, Z, depth
DISPLAY_CLEAR = 0.1            # gap round the PCB, round the glass and in front of the glass
DISPLAY_LEDGE = 0.5            # the visor window is this much larger than the active area, all round
DISPLAY_PAD = 5.5              # the PCB rests on four corner pads of the flange this big (they cover its holes)
DISPLAY_SEAT_T = 1.6           # thickness of those pads


def display_y(d):
    """Robot Y of a point d mm from the pin edge of the display PCB."""
    return DISPLAY_Y + DISPLAY_PIN_SIDE * (DISPLAY_PCB[0] / 2.0 - d)


DISPLAY_GLASS_Y = display_y(DISPLAY_GLASS[3] + DISPLAY_GLASS[0] / 2.0)
DISPLAY_AA_Y = display_y(DISPLAY_AA[2])

# ------------------------------ PCB (pcb/v3) ---------------------------------------------------
# Board coordinates of the KiCad layout: bx = robot Y, by = robot X. The board stands on 3 mm
# spacers on the deck; its rear tongue goes through the rear wall so that the USB-C mouth and the
# lever of the slide switch come out in the service strip.
PCB_SPACER = 6.0               # height of the deck posts under the PCB: modules up to 4 mm hang under the board
PCB_POST_D = 6.6               # post diameter (M3 heat-set insert pressed in from the top)
PCB_T = 1.6
PCB_HOLES = [(-14.5, -30.6), (-14.5, 30.6), (7.9, 30.6), (26.5, -19.0)]      # robot (X, Y) of the four M3 holes, none under a lid tab
# the servo buck module (SY8205, 30.5 x 20, board position bx -2.5 / by 7.5, i.e. robot X 7.5, Y -2.5) lies flat
# under the PCB with its parts facing down; the deck has a window under it (module + 1 mm all round)
SERVO_BUCK_WINDOW = (-13.0, 18.5, -18.75, 13.75)    # robot X0, X1, Y0, Y1 (9.5 mm longer at the front: the PCB slides back that far as it goes in)
PCB_TAB = (-26.0, 7.5, 39.5)   # rear tab: y0, y1, rear edge X
PCB_TONGUE = (-18.0, 6.2)      # part of the tab that goes into the wall: y0, y1
PCB_USB = (0.0, 6.2, 44.0)     # USB-C: y, half width of its tongue, X of the receptacle mouth
PCB_SWITCH = (-12.0, 41.5, 4.1)                # slide switch: y of the lever, X of the body front, lever length

REAR = (60.0, 18.0, 9.0)       # service strip: Y size, Z size, corner radius
REAR_MIN_T = 1.2               # thinnest point of the flat-backed inlay
REAR_WALL = 1.6                # shell left behind the pocket (a flat land inside makes it uniform)
USB_C = (0.0, 9.6, 3.8)        # y, slot width, slot height
SWITCH_SLOT = (-12.0, 7.2, 4.0)                # y, width, height: the stem of the cap plus its 2 mm travel
SWITCH_LEVER = (2.0, 2.0, 2.6, 4.05)           # lever of the slide switch: Y size, Z size, centre above the PCB, length
SWITCH_CAP_FIT = 0.05          # gap per side between the lever and its socket in the cap (push fit)
SWITCH_STEM = (4.8, 3.6)       # the part of the cap inside the wall slot (Y, Z): 0.2 mm clear of the slot
SWITCH_PAD = (8.4, 5.6, 1.2)   # finger pad outside the wall: Y, Z, corner radius (stops 0.6 mm short of a USB-C plug)
SWITCH_PAD_AIR = 0.3           # gap between the pad and the rear surface it slides over
CHARGE = (15.0, 12.8, 6.2)     # y, width, height (JST-XH 4P balance plug of the 3S pack)

BATTERY_X = (-37.5, 32.5)
BATTERY_Z0 = -16.6
BATTERY_RIBS_X = (-28.0, -2.0, 24.0)

# Deck: one flat plate that drops in through the lid opening and sits on four lugs of the side
# plates (they reach in over the servos). Its screws are under the lid opening, so a screwdriver
# reaches them from above.
DECK_LUG_Z = (10.3, 14.3)      # the servo tops are at 10.0
DECK_T = 2.0
DECK_HALF = (30.0, 36.0)       # half length (X) / half width (Y); the lid opening is 68 x 74
DECK_R = 10.0
DECK_SCREWS = [(-24.5, 31.0), (16.0, 31.0)]    # (x, |y|): the front pair stays reachable with the PCB in place
DECK_LUG_W = 8.0
PACK_TOP_Z = 10.0
PCB_Z0 = DECK_LUG_Z[1] + DECK_T + PCB_SPACER    # underside of the PCB
REAR_Z = round(PCB_Z0 + PCB_T + 1.6, 2)         # the strip is centred on the USB-C receptacle

WIRE_HOLE = (28.75, 20.07, 6.0)            # motor + encoder harness into the body, under the upper link
HIP_RING = (16.5, 18.7)        # inner / outer radius; the plate's flat face ends 20.2 below the hip axis

N_SEC = 96                     # points per section curve


# ================================ silhouette maths ==========================================
def drop(y):
    t = abs(y) - YS
    return SH_R - math.sqrt(max(SH_R * SH_R - t * t, 0.0)) if t > 0 else 0.0


def off_out(y):
    return CROWN * (1.0 - (y / CROWN_HALF) ** 2) - drop(y)


def off_in(y):
    # same shoulder as outside, so the inner surface also stops at 45 deg (prints without support)
    return off_out(y) - WALL


def _spow(c, e):
    return math.copysign(abs(c) ** e, c)


def prof_pt(t, off):
    a, b = A + off, B + off
    x = CX + a * _spow(math.cos(t), 2.0 / N_EXP)
    z = CZ + b * _spow(math.sin(t), 2.0 / N_EXP)
    if z > CZ:
        z = CZ + (z - CZ) * (1.0 - TAPER * ((CX + A) - x) / (2.0 * A))
    return x, z


def level(x, z, off):
    a, b = A + off, B + off
    f = 1.0 - TAPER * ((CX + A) - x) / (2.0 * A) if z > CZ else 1.0
    return abs((x - CX) / a) ** N_EXP + abs((z - CZ) / (b * f)) ** N_EXP


def margin(x, z, off):
    """Approximate distance from (x, z) to the profile at `off` (positive = inside)."""
    return math.hypot(x - CX, z - CZ) * (level(x, z, off) ** (-1.0 / N_EXP) - 1.0)


def outward(x, z, off):
    e = 0.01
    gx = level(x + e, z, off) - level(x - e, z, off)
    gz = level(x, z + e, off) - level(x, z - e, off)
    n = math.hypot(gx, gz)
    return gx / n, gz / n


def top_z(x, off):
    a, b = A + off, B + off
    u = min(abs((x - CX) / a), 1.0)
    return CZ + b * (1.0 - u ** N_EXP) ** (1.0 / N_EXP) * (1.0 - TAPER * ((CX + A) - x) / (2.0 * A))


def bot_z(x, off):
    a, b = A + off, B + off
    u = min(abs((x - CX) / a), 1.0)
    return CZ - b * (1.0 - u ** N_EXP) ** (1.0 / N_EXP)


def side_x(z, off, sgn):
    a, b = A + off, B + off
    x = CX + sgn * a
    for _ in range(40):
        f = 1.0 - TAPER * ((CX + A) - x) / (2.0 * A) if z > CZ else 1.0
        x = CX + sgn * a * max(1.0 - abs((z - CZ) / (b * f)) ** N_EXP, 0.0) ** (1.0 / N_EXP)
    return x


def _arc_length_params(n):
    m = 6000
    ts = [-math.pi / 2 + 2 * math.pi * i / m for i in range(m + 1)]
    pts = [prof_pt(t, 0.0) for t in ts]
    acc = [0.0]
    for p, q in zip(pts[:-1], pts[1:]):
        acc.append(acc[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
    out, j = [], 0
    for i in range(n):
        target = acc[-1] * i / n
        while acc[j + 1] < target:
            j += 1
        w = (target - acc[j]) / max(acc[j + 1] - acc[j], 1e-12)
        out.append(ts[j] + w * (ts[j + 1] - ts[j]))
    return out


def rrect_pts(w, h, r, n=12):
    pts = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0.0), (-w / 2 + r, h / 2 - r, 90.0), (-w / 2 + r, -h / 2 + r, 180.0), (w / 2 - r, -h / 2 + r, 270.0)):
        for k in range(n + 1):
            a = math.radians(a0 + 90.0 * k / n)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


# The rear inlay is flat at the back too: REAR_MIN_T behind the most recessed point of its rim.
REAR_BACK_X = round(min(side_x(REAR_Z + v, off_out(u), 1) for u, v in rrect_pts(*REAR)) - REAR_MIN_T, 2)

# The visor is flat at the back: the plane sits VISOR_MIN_T behind the most recessed point of its rim.
VISOR_BACK_X = round(max(side_x(VISOR_Z + v, off_out(u) + VISOR_PROUD, -1) for u, v in rrect_pts(*VISOR)) + VISOR_MIN_T, 2)
# The glass of the display reaches into a pocket in that flat back, as far forward as the visor allows
# (VISOR_LIP of visor left in front of its corners, plus the gap in front of the glass).
VISOR_SINK = round(min(VISOR_BACK_X - side_x(VISOR_Z + v, off_out(DISPLAY_GLASS_Y + u) + VISOR_PROUD, -1)
                       for u, v in rrect_pts(DISPLAY_GLASS[0], DISPLAY_GLASS[1], 0.5, 2)) - VISOR_LIP - DISPLAY_CLEAR, 2)
VISOR_SINK = min(VISOR_SINK, DISPLAY_GLASS[2] - 0.6)   # the PCB itself stays behind the visor
DISPLAY_X = round(VISOR_BACK_X - VISOR_SINK, 2)        # front face of the glass
DISPLAY_BACK_X = round(DISPLAY_X + DISPLAY_MODULE[2], 2)       # back of the display PCB
# Flange behind the visor: the visor seats on its front and screws into its 4 inserts. The display PCB
# lies in a pocket of the flange, open to the front, on four corner pads DISPLAY_SEAT_T thick.
VISOR_FLANGE_T = round(DISPLAY_BACK_X - VISOR_BACK_X + DISPLAY_SEAT_T, 2)
DISPLAY_APERTURE = (DISPLAY_AA[0] + 2 * DISPLAY_LEDGE, DISPLAY_AA[1] + 2 * DISPLAY_LEDGE, 1.0)

T_SEC = _arc_length_params(N_SEC)
U_SEC = [float(i) / N_SEC for i in range(N_SEC + 1)]
STATIONS_POS = [0.0, 9.0, 18.0, 27.0, 33.0, YS] + [YS + SH_R * math.sin(math.radians(a)) for a in (9, 18, 27, 36, 45)]
STATIONS = [-y for y in reversed(STATIONS_POS[1:])] + STATIONS_POS

_T0 = time.time()


def log(msg):
    line = "[%6.1fs] %s" % (time.time() - _T0, msg)
    print(line)
    path = globals().get("V3_LOG")
    if path:
        with open(path, "a", encoding="utf-8") as fh:
            fh.write(line + "\n")


# ================================ shape helpers =============================================
def fix(s):
    if s.ShapeType == "Solid" and s.Volume < 0:
        s.reverse()
    return s


def section_wire(off, y):
    bs = Part.BSplineCurve()
    bs.interpolate(Points=[V(x, y, z) for x, z in (prof_pt(t, off) for t in T_SEC)], PeriodicFlag=True, Parameters=U_SEC)
    return Part.Wire([bs.toShape()])


def skin(fn):
    """Closed solid lofted through the section at every station; fn(y) gives the profile offset."""
    return fix(Part.makeLoft([section_wire(fn(y), y) for y in STATIONS], True, False))


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl_x(y, z, r, x0, x1):
    return Part.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def cyl_y(x, z, r, y0, y1):
    y0, y1 = min(y0, y1), max(y0, y1)
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def cyl_z(x, y, r, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def rrect_wire(w, h, r, m, c=(0.0, 0.0)):
    """Rounded rectangle w x h (corner radius r); m(u, v) maps the 2D outline into space."""
    r = max(min(r, w / 2.0, h / 2.0), 0.0)
    hw, hh = w / 2.0 - r, h / 2.0 - r

    def P(u, v):
        return m(u + c[0], v + c[1])

    if r < 1e-6:
        return Part.makePolygon([P(hw, hh), P(-hw, hh), P(-hw, -hh), P(hw, -hh), P(hw, hh)])
    edges, prev, first = [], None, None
    for cx, cy, a0 in ((hw, hh, 0.0), (-hw, hh, 90.0), (-hw, -hh, 180.0), (hw, -hh, 270.0)):
        p = [(cx + r * math.cos(math.radians(a0 + d)), cy + r * math.sin(math.radians(a0 + d))) for d in (0.0, 45.0, 90.0)]
        if prev is not None and math.hypot(prev[0] - p[0][0], prev[1] - p[0][1]) > 1e-6:
            edges.append(Part.makeLine(P(*prev), P(*p[0])))
        edges.append(Part.Arc(P(*p[0]), P(*p[1]), P(*p[2])).toShape())
        first = first or p[0]
        prev = p[2]
    if math.hypot(prev[0] - first[0], prev[1] - first[1]) > 1e-6:
        edges.append(Part.makeLine(P(*prev), P(*first)))
    return Part.Wire(edges)


def prism_x(w, h, r, x0, x1, c):
    """Outline in (Y, Z) centred on c, extruded along X."""
    return fix(Part.Face(rrect_wire(w, h, r, lambda u, v: V(x0, u, v), c)).extrude(V(x1 - x0, 0, 0)))


def prism_z(w, h, r, z0, z1, c=(0.0, 0.0)):
    """Outline in (X, Y) centred on c, extruded along Z."""
    return fix(Part.Face(rrect_wire(w, h, r, lambda u, v: V(u, v, z0), c)).extrude(V(0, 0, z1 - z0)))


def poly_prism(pts, vec):
    return fix(Part.Face(Part.makePolygon(list(pts) + [pts[0]])).extrude(vec))


def lead_box(x0, x1, y0, y1, z0, z1, wall):
    """Box that grows out of a wall, with a 45 degree lead-in at both Y ends so it prints without
    support when the shell stands on a Y end. `wall` names the box face that sits in the wall."""
    parts = [box(x0, x1, y0, y1, z0, z1)]
    if wall in ("x0", "x1"):
        d = x1 - x0
        xa, xb = (x0, x1) if wall == "x0" else (x1, x0)
        for ye, s in ((y0, -1.0), (y1, 1.0)):
            parts.append(poly_prism([V(xa, ye + s * d, z0), V(xa, ye, z0), V(xb, ye, z0)], V(0, 0, z1 - z0)))
    else:
        d = z1 - z0
        za, zb = (z0, z1) if wall == "z0" else (z1, z0)
        for ye, s in ((y0, -1.0), (y1, 1.0)):
            parts.append(poly_prism([V(x0, ye + s * d, za), V(x0, ye, za), V(x0, ye, zb)], V(x1 - x0, 0, 0)))
    return parts


def fuse_all(shapes):
    shapes = list(shapes)
    return shapes[0] if len(shapes) == 1 else shapes[0].multiFuse(shapes[1:])


def cut_all(s, tools):
    return s.cut(fuse_all(tools))


def mirror_y(s):
    return s.mirror(V(0, 0, 0), V(0, 1, 0))


def one_solid(s, name):
    sol = sorted(s.Solids, key=lambda k: -k.Volume)
    if len(sol) > 1:
        log("  ! %s: %d solids, extra volumes %s" % (name, len(sol), [round(k.Volume, 2) for k in sol[1:]]))
    return sol[0] if sol else s


def stadium_face(cx, cz, nx, nz, r, reach, y):
    px, pz = -nz, nx
    ex, ez = cx + nx * reach, cz + nz * reach
    a1, a2 = V(cx + px * r, y, cz + pz * r), V(ex + px * r, y, ez + pz * r)
    b1, b2 = V(cx - px * r, y, cz - pz * r), V(ex - px * r, y, ez - pz * r)
    m1, m2 = V(cx - nx * r, y, cz - nz * r), V(ex + nx * r, y, ez + nz * r)
    return Part.Face(Part.Wire([Part.makeLine(a1, a2), Part.Arc(a2, m2, b2).toShape(),
                                Part.makeLine(b2, b1), Part.Arc(b1, m1, a1).toShape()]))


def boss_solids(x, z, sy, grow=0.0, lead=True):
    """Screw boss for a side plate: a round column with a web to the wall, flush with the shell end."""
    nx, nz = outward(x, z, off_in(YE - BOSS_L))
    y_in = sy * (YE - BOSS_L - grow)
    out = [fix(stadium_face(x, z, nx, nz, BOSS_R + grow, BOSS_REACH, sy * (YE + grow)).extrude(V(0, y_in - sy * (YE + grow), 0)))]
    if lead:
        out.append(fix(stadium_face(x, z, nx, nz, BOSS_R + grow, BOSS_REACH, y_in).extrude(V(nx * BOSS_LEAD, -sy * BOSS_LEAD, nz * BOSS_LEAD))))
    return out


def lid_screw(x, y):
    """Seat point on the inner surface, unit axis (normal to the top surface) and lid thickness there."""
    e = 0.01
    slope = (top_z(x + e, off_out(y)) - top_z(x - e, off_out(y))) / (2 * e)
    n = V(-slope, 0, 1)
    n.normalize()
    p = V(x, y, top_z(x, off_in(y)))
    s = 2.6
    for _ in range(8):
        q = p + n * s
        s += (top_z(q.x, off_out(y) + LID_PROUD) - q.z) * n.z
    return p, n, s


def lid_tab(x, y):
    """Thin triangular tab under a lid screw: grows out of the opening edge at 45 degrees (so it
    prints without support) and ends in a round eye for the insert."""
    sx = 1.0 if x > 0 else -1.0
    xw = sx * (LID[0] / 2.0 + 2.0)                       # root, 2 mm under the wall
    xa = x - sx * LID_TAB_R * math.sqrt(2.0)             # apex of the 45 degree sides
    half = abs(xw - xa)
    zs = top_z(x, off_in(y))
    z0, h = zs - LID_TAB_T, LID_TAB_T + 6.0              # the top is trimmed by the cavity surface
    tri = poly_prism([V(xw, y - half, z0), V(xw, y + half, z0), V(xa, y, z0)], V(0, 0, h))
    xt = x - sx * LID_TAB_R / math.sqrt(2.0)             # tangent points of the sides on the eye
    keep = box(min(xw, xt), max(xw, xt), y - half - 1.0, y + half + 1.0, z0, z0 + h)
    return [tri.common(keep), cyl_z(x, y, LID_TAB_R, z0, z0 + h)]


# ================================ parts =====================================================
_SK = {}


def sk(name, fn):
    if name not in _SK:
        _SK[name] = skin(fn)
        log("skin %-9s vol %.0f valid %s" % (name, _SK[name].Volume, _SK[name].isValid()))
    return _SK[name]


def shell_center():
    s0 = sk("out", off_out)
    sin_ = sk("in", off_in)
    core = sk("core", lambda y: off_in(y) + 0.1)          # cavity + 0.1, so internals fuse into the wall
    tube = s0.cut(sin_)
    log("tube vol %.0f" % tube.Volume)

    # ---- openings that only concern the wall -------------------------------------------------
    tube = tube.cut(prism_z(LID[0], LID[1], LID[2], 20.0, 70.0))
    log("wall openings done, vol %.0f" % tube.Volume)

    # ---- internal features --------------------------------------------------------------------
    f = []
    for sy in (1, -1):
        for x, z in BOSSES:
            f += boss_solids(x, z, sy)
    # lid: rails along the front and rear edges, and a tab under every screw
    for sx in (-1, 1):
        xe = sx * LID[0] / 2.0
        zr = top_z(xe, off_in(LID_RAIL_Y)) - LID_RAIL_T
        x0, x1 = sorted((sx * (LID[0] / 2.0 + 2.0), sx * (LID[0] / 2.0 - LID_RAIL_W)))
        f += lead_box(x0, x1, -LID_RAIL_Y, LID_RAIL_Y, zr, zr + 9.0, "x0" if sx < 0 else "x1")
    for x, y in LID_SCREWS:
        f += lid_tab(x, y)
    # visor flange: a flat frame behind the visor. The visor seats on its front and screws into 4
    # inserts; the display lies in a pocket of it (cut below), put in from the front.
    dw, dh, dd = DISPLAY_MODULE
    f += lead_box(-53.0, VISOR_BACK_X + VISOR_FLANGE_T, -VISOR[0] / 2.0 - 1.5, VISOR[0] / 2.0 + 1.5,
                  VISOR_Z - VISOR[1] / 2.0 - 1.5, VISOR_Z + VISOR[1] / 2.0 + 1.5, "x0")
    # flat land behind the rear pocket, so the wall under the inlay is REAR_WALL everywhere
    f += lead_box(REAR_BACK_X - REAR_WALL, 47.0, -REAR[0] / 2.0 - 1.5, REAR[0] / 2.0 + 1.5,
                  REAR_Z - REAR[1] / 2.0 - 1.5, REAR_Z + REAR[1] / 2.0 + 1.5, "x1")
    # battery: floor ribs up to the underside of the pack, and a stop behind it
    for x in BATTERY_RIBS_X:
        f += lead_box(x - 1.2, x + 1.2, -17.0, 17.0, -27.0, BATTERY_Z0, "z0")
    f += lead_box(BATTERY_X[1] + 0.7, BATTERY_X[1] + 2.7, -10.0, 10.0, -27.0, -6.0, "z0")
    internals = fuse_all(f).common(core)
    log("internals: %d solids, vol %.0f" % (len(internals.Solids), internals.Volume))
    shell = tube.multiFuse(internals.Solids)
    log("shell fused: solids %d vol %.0f valid %s" % (len(shell.Solids), shell.Volume, shell.isValid()))

    # ---- holes -------------------------------------------------------------------------------
    h = []
    for sy in (1, -1):
        for x, z in BOSSES:
            h.append(cyl_y(x, z, INSERT_D / 2.0, sy * (YE - 6.5), sy * (YE + 1.0)))
            h.append(cyl_y(x, z, 1.3, sy * (YE - 8.5), sy * YE))
        for sz in (1, -1):
            xr = VISOR_BACK_X + VISOR_FLANGE_T
            h.append(cyl_x(sy * VISOR_SCREWS[0], VISOR_Z + sz * VISOR_SCREWS[1], INSERT_D / 2.0, VISOR_BACK_X - 1.0, xr + 1.0))
    for x, y in LID_SCREWS:
        p, n, s = lid_screw(x, y)
        h.append(Part.makeCylinder(INSERT_D / 2.0, INSERT_L + 1.0, p + n * 1.0, n * -1.0))
    h.append(prism_x(VISOR[0], VISOR[1], VISOR[2], -70.0, VISOR_BACK_X, (0.0, VISOR_Z)))            # flat-floored visor pocket
    c = DISPLAY_CLEAR
    # pocket for the display PCB, open to the front, DISPLAY_CLEAR all round; its floor is the back of the PCB
    h.append(prism_x(dw + 2 * c, dh + 2 * c, 0.2, -70.0, DISPLAY_BACK_X, (DISPLAY_Y, VISOR_Z)))
    # behind it everything is open (pin strip, cable, parts on the back of the PCB) except four corner pads
    h.append(prism_x(dw + 2 * c, dh - 2 * DISPLAY_PAD, 0.2, DISPLAY_BACK_X - 1.0, -30.0, (DISPLAY_Y, VISOR_Z)))
    h.append(prism_x(dw - 2 * DISPLAY_PAD, dh + 2 * c, 0.2, DISPLAY_BACK_X - 1.0, -30.0, (DISPLAY_Y, VISOR_Z)))
    h.append(prism_x(REAR[0], REAR[1], REAR[2], REAR_BACK_X, 70.0, (0.0, REAR_Z)))                  # flat-floored rear pocket
    h += rear_holes()
    tab, tongue, usb = pcb_tongue_cuts()
    h += [tab, tongue, usb.common(box(0, REAR_BACK_X + 0.01, -50, 50, 0, 60))]       # the shell ends at the pocket floor
    shell = cut_all(shell, h)
    log("shell holes done: solids %d vol %.0f valid %s" % (len(shell.Solids), shell.Volume, shell.isValid()))
    return one_solid(shell, "Shell_Center")


def rear_holes(x0=30.0):
    """Openings of the service strip: USB-C mouth, lever of the slide switch, charge plug."""
    z_top = PCB_Z0 + PCB_T
    return [prism_x(USB_C[1], USB_C[2], USB_C[2] / 2.0, x0, 70.0, (USB_C[0], z_top + 1.6)),
            prism_x(SWITCH_SLOT[1], SWITCH_SLOT[2], 0.8, x0, 70.0, (SWITCH_SLOT[0], z_top + SWITCH_LEVER[2])),
            prism_x(CHARGE[1], CHARGE[2], 0.6, x0, 70.0, (CHARGE[0], REAR_Z))]


def pcb_tongue_cuts():
    """Room for the rear of the PCB: (clearance for the tab inside the cavity, slot through the wall
    for the tongue with the switch, deeper slot for the USB-C part)."""
    z0, z1 = PCB_Z0 - 2.6, PCB_Z0 + PCB_T + 5.2          # 2.6 below the board: solder-side pin ends of the switch and USB-C
    tab = box(34.0, PCB_TAB[2] + 0.4, PCB_TAB[0] - 0.4, PCB_TAB[1] + 0.4, z0, z1)
    tongue = box(34.0, PCB_SWITCH[1] + 0.3, PCB_TONGUE[0] - 0.3, PCB_TONGUE[1] + 0.3, z0, z1)
    usb = box(34.0, PCB_USB[2] + 0.3, PCB_USB[0] - PCB_USB[1] - 0.3, PCB_USB[0] + PCB_USB[1] + 0.3, z0, PCB_Z0 + PCB_T + 0.4)
    return tab, tongue, usb


def lid():
    outer = sk("lid_out", lambda y: off_out(y) + LID_PROUD)
    inner = sk("lid_in", lambda y: off_in(y) + 0.15)
    s = outer.common(prism_z(LID[0] - 2 * LID_GAP, LID[1] - 2 * LID_GAP, LID[2] - LID_GAP, 20.0, 70.0)).cut(inner)
    h = []
    for x, y in LID_SCREWS:
        p, n, t = lid_screw(x, y)
        top = p + n * t
        h.append(Part.makeCylinder(M3_CLEAR / 2.0, t + 4.0, p - n * 2.0, n))
        h.append(Part.makeCone(M3_CLEAR / 2.0, 3.3, 1.65, top - n * 1.65, n))        # countersunk M3
        h.append(Part.makeCylinder(3.3, 3.0, top, n))
    h.append(prism_z(STATUS_SLOT[2], STATUS_SLOT[3], 1.5, 20.0, 70.0, (STATUS_SLOT[0], STATUS_SLOT[1])))
    return one_solid(cut_all(s, h), "Lid")


def visor():
    """Front follows the body surface, back is flat (print it back down; it seats on the pocket floor)."""
    outer = sk("visor_out", lambda y: off_out(y) + VISOR_PROUD)
    s = outer.common(prism_x(VISOR[0] - 2 * FIT, VISOR[1] - 2 * FIT, VISOR[2] - FIT, -70.0, VISOR_BACK_X - SEAT, (0.0, VISOR_Z)))
    gl, gw = DISPLAY_GLASS[0], DISPLAY_GLASS[1]
    c = DISPLAY_CLEAR
    yp = display_y(DISPLAY_PINS[0])
    h = [prism_x(DISPLAY_APERTURE[0], DISPLAY_APERTURE[1], DISPLAY_APERTURE[2], -70.0, -30.0, (DISPLAY_AA_Y, VISOR_Z)),
         # pocket in the back for the glass, DISPLAY_CLEAR round it and in front of it: the visor only keeps
         # the module from coming forward, it does not press on it
         prism_x(gl + 2 * c, gw + 2 * c, 0.3, DISPLAY_X - c, -30.0, (DISPLAY_GLASS_Y, VISOR_Z)),
         # the short ends of the header pins stick out of the front of the PCB, right behind the visor
         box(VISOR_BACK_X - 1.0, -30.0, yp - 1.6, yp + 1.6, VISOR_Z - DISPLAY_PINS[1] * 1.27 - 1.2, VISOR_Z + DISPLAY_PINS[1] * 1.27 + 1.2)]
    for sy in (1, -1):
        for sz in (1, -1):
            y, z = sy * VISOR_SCREWS[0], VISOR_Z + sz * VISOR_SCREWS[1]
            xf = side_x(z, off_out(y) + VISOR_PROUD, -1)                              # front surface there
            h.append(cyl_x(y, z, M3_CLEAR / 2.0, -70.0, -30.0))
            h.append(Part.makeCone(3.3, M3_CLEAR / 2.0, 1.65, V(xf + 0.1, y, z), V(1, 0, 0)))   # countersunk M3
            h.append(cyl_x(y, z, 3.3, xf - 4.0, xf + 0.1))
    return one_solid(cut_all(s, h), "Visor")


def rear_inlay():
    """Front follows the body surface, back is flat (print it back down; it seats on the pocket floor)."""
    outer = sk("inlay_out", lambda y: off_out(y) - 0.05)
    s = outer.common(prism_x(REAR[0] - 2 * FIT, REAR[1] - 2 * FIT, REAR[2] - FIT, REAR_BACK_X + SEAT, 70.0, (0.0, REAR_Z)))
    # the USB-C end of the PCB reaches into the back of the inlay, so the receptacle mouth is near the surface
    return one_solid(cut_all(s, rear_holes() + list(pcb_tongue_cuts()[1:])), "Rear_Inlay")


def side_plate():
    """R plate (at +Y); the L plate is its mirror image."""
    y0 = YE
    base = fix(Part.makeLoft([section_wire(PLATE_INSET, y0), section_wire(PLATE_INSET, HALF_W - 0.8),
                              section_wire(PLATE_INSET - 0.8, HALF_W)], True, True))
    # spigot that centres the plate in the mouth of the shell
    # (it is notched round the four screw bosses of the shell, FIT clear of each)
    lip_o = off_in(YE) - FIT
    ring = Part.Face(section_wire(lip_o, y0 - 2.5)).cut(Part.Face(section_wire(lip_o - 1.6, y0 - 2.5)))
    lip = ring.extrude(V(0, 2.5 + 0.2, 0))
    clear = []
    for x, z in BOSSES:
        clear += boss_solids(x, z, 1, grow=FIT, lead=False)
    lip = cut_all(lip, clear)

    # servo posts: the ear face sits on them, 4 screws from the inboard side into inserts
    posts = [box(-38.4, SERVO_CASE_X[0] - 0.4, SERVO_EAR_Y, y0 + 0.2, -9.5, 9.5),
             box(SERVO_CASE_X[1] + 0.4, 18.2, SERVO_EAR_Y, y0 + 0.2, -9.5, 9.5),
             # upper-link pin: M3 bolt from outside, nut trapped in the boss
             cyl_y(PIN[0], PIN[1], 5.5, y0 - 7.0, y0 + 0.2)]
    # deck lugs: two arms that reach in over the servo, each ending in an eye for an M3 insert
    for x, y in DECK_SCREWS:
        posts.append(box(x - DECK_LUG_W / 2.0, x + DECK_LUG_W / 2.0, y, y0 + 0.2, DECK_LUG_Z[0], DECK_LUG_Z[1]))
        posts.append(cyl_z(x, y, DECK_LUG_W / 2.0, DECK_LUG_Z[0], DECK_LUG_Z[1]))
    mouth = Part.Face(section_wire(lip_o, y0 - 25.0)).extrude(V(0, 26.0, 0))    # nothing may pass the shell mouth
    add = list(lip.Solids) + [p.common(mouth) for p in posts]
    s = base.multiFuse(add)

    h = [cyl_y(0, 0, HIP_HOLE_D / 2.0, y0 - 1.0, HALF_W + 1.0),
         cyl_y(0, 0, SERVO_BOSS_D / 2.0 + 0.2, y0 - 1.0, SERVO_BOSS_TOP_Y + 0.2)]
    for x in SERVO_HOLES_X:
        for z in SERVO_HOLES_Z:
            h.append(cyl_y(x, z, INSERT_D / 2.0, SERVO_EAR_Y - 1.0, SERVO_EAR_Y + INSERT_L))
    h.append(cyl_y(PIN[0], PIN[1], 1.6, y0 - 8.0, HALF_W + 1.0))
    hexr = 5.7 / math.sqrt(3.0)
    h.append(poly_prism([V(PIN[0] + hexr * math.cos(math.radians(60 * k)), y0 - 8.0, PIN[1] + hexr * math.sin(math.radians(60 * k)))
                         for k in range(6)], V(0, 1.0 + 2.8, 0)))
    h.append(cyl_y(WIRE_HOLE[0], WIRE_HOLE[1], WIRE_HOLE[2] / 2.0, y0 - 4.0, HALF_W + 1.0))
    for x, y in DECK_SCREWS:
        h.append(cyl_z(x, y, INSERT_D / 2.0, DECK_LUG_Z[0] - 1.0, DECK_LUG_Z[1] + 1.0))
    for x, z in BOSSES:
        h.append(cyl_y(x, z, M3_CLEAR / 2.0, y0 - 1.0, HALF_W + 1.0))
        h.append(cyl_y(x, z, M3_HEAD_D / 2.0, HALF_W - M3_HEAD_H, HALF_W + 1.0))
    # groove for the accent ring round the hip
    h.append(cyl_y(0, 0, HIP_RING[1] + FIT, HALF_W - 0.6 - SEAT, HALF_W + 1.0).cut(cyl_y(0, 0, HIP_RING[0] - FIT, HALF_W - 1.0, HALF_W + 2.0)))
    s = cut_all(s, h)
    return one_solid(s, "SidePlate_R")


def speaker_mount(s):
    """Add the speaker frame and grille to the right side plate."""
    cx, cz = SPK_C
    L, W, T = SPK
    hx, hz = L / 2.0 + SPK_FIT, W / 2.0 + SPK_FIT
    y_in = YE - T - 2.0 * SPK_FIT                                  # inner face of the speaker
    w = SPK_WALL
    frame = box(cx - hx - w, cx + hx + w, y_in, YE + 0.2, cz - hz - w, cz + hz + w).cut(
        box(cx - hx, cx + hx, y_in - 1.0, YE + 1.0, cz - hz, cz + hz))
    lips = []
    ov, ll = SPK_LIP
    for sz in (1, -1):                                             # 45 degree lead-in, so it snaps
        z_edge = cz + sz * hz
        lips.append(poly_prism([V(cx - ll / 2.0, y_in + 0.2, z_edge + sz * w), V(cx - ll / 2.0, y_in - 0.6, z_edge + sz * w),
                                V(cx - ll / 2.0, y_in - 0.6, z_edge), V(cx - ll / 2.0, y_in, z_edge - sz * ov),
                                V(cx - ll / 2.0, y_in, z_edge)], V(ll, 0, 0)))
    mouth = Part.Face(section_wire(off_in(YE) - FIT, YE - 25.0)).extrude(V(0, 26.0, 0))
    s = s.multiFuse([frame.common(mouth)] + [q.common(mouth) for q in lips])
    gx, gz, gd, gp, gc = SPK_GRILLE
    h = []
    j = 0
    z = -gz / 2.0
    while z <= gz / 2.0 + 1e-6:
        x = -gx / 2.0 + (gp / 2.0 if j % 2 else 0.0)
        while x <= gx / 2.0 + 1e-6:
            if (x / (gx / 2.0)) ** 2 + (z / (gz / 2.0)) ** 2 <= 1.0:
                h.append(cyl_y(cx + x, gc + z, gd / 2.0, YE - 1.0, HALF_W + 1.0))
            x += gp
        z += gp * 0.866
        j += 1
    return one_solid(cut_all(s, h), "SidePlate_R")


def speaker_model():
    """Not printed: the speaker in its frame."""
    cx, cz = SPK_C
    L, W, T = SPK
    return box(cx - L / 2.0, cx + L / 2.0, YE - SPK_FIT - T, YE - SPK_FIT, cz - W / 2.0, cz + W / 2.0)


def hip_ring():
    return cyl_y(0, 0, HIP_RING[1], HALF_W - 0.6, HALF_W + 0.4).cut(cyl_y(0, 0, HIP_RING[0], HALF_W - 1.0, HALF_W + 1.0))


def deck():
    """One flat plate over the servos and the pack, with a post under every PCB screw: the board stands
    PCB_SPACER above the plate, which leaves room for parts on its underside. Flat underneath - print
    it as it lies, posts up, no support. (The pack is held down with a strip of foam under the plate.)"""
    z0 = DECK_LUG_Z[1]
    z1 = z0 + DECK_T
    s = prism_z(2 * DECK_HALF[0], 2 * DECK_HALF[1], DECK_R, z0, z1)
    posts = []
    for x, y in PCB_HOLES:
        posts.append(cyl_z(x, y, PCB_POST_D / 2.0, z0, z1 + PCB_SPACER))
        posts.append(Part.makeCone(PCB_POST_D / 2.0 + 1.5, PCB_POST_D / 2.0, 1.5, V(x, y, z1), V(0, 0, 1)))      # foot fillet
    outline = prism_z(2 * DECK_HALF[0], 2 * DECK_HALF[1], DECK_R, z0, z1 + PCB_SPACER)
    s = s.multiFuse([q.common(outline) for q in posts])
    h = [prism_z(24.0, 14.0, 3.0, z0 - 6, z1 + 1)]                                    # cable window
    # window for the servo buck module (SY8205, 30.5 x 20) under the PCB: its parts hang down through the deck
    x0, x1, y0, y1 = SERVO_BUCK_WINDOW
    h.append(prism_z(x1 - x0, y1 - y0, 1.5, z0 - 6, z1 + 1, ((x0 + x1) / 2.0, (y0 + y1) / 2.0)))
    for x, y in PCB_HOLES:
        h.append(cyl_z(x, y, INSERT_D / 2.0, z0 - 1, z1 + PCB_SPACER + 1))            # M3 insert, pressed in from the top
    for x, y in DECK_SCREWS:
        for sy in (1, -1):
            h.append(cyl_z(x, sy * y, M3_CLEAR / 2.0, z0 - 1, z1 + 1))
    for sx in (-1, 1):
        h.append(prism_z(4.0, 20.0, 2.0, z0 - 1, z1 + 1, (sx * 24.0, 0.0)))           # strap / cable slots
    return one_solid(cut_all(s, h), "Deck")


def switch_cap():
    """Push-on cap for the lever of the slide switch: a stem that fills the wall slot round the lever and
    a finger pad outside the wall. It goes on from outside once the PCB is in; pull it off before the PCB
    comes out. Print it pad face down (flat, no support): the socket for the lever then opens upward.
    Modelled where the lever sits in the STEP model of the board (towards -Y)."""
    yc = PCB_SWITCH[0] - 1.0
    zc = PCB_Z0 + PCB_T + SWITCH_LEVER[2]
    x_body = PCB_SWITCH[1] + 0.05                                   # front of the switch body
    x_tip = x_body + SWITCH_LEVER[3] - 0.05
    pw, ph, pr = SWITCH_PAD
    # the pad slides 2 mm along Y: its back stays clear of the highest point of the wall under that sweep
    x_wall = max(side_x(zc + v, off_out(yc + 1.0 + u) - 0.05, 1)
                 for u in (-pw / 2.0 - 1.0, 0.0, pw / 2.0 + 1.0) for v in (-ph / 2.0, 0.0, ph / 2.0))
    x_back = round(x_wall + SWITCH_PAD_AIR, 2)
    x_front = round(x_tip + 0.3 + 0.9, 2)                           # 0.9 mm of pad closes the socket
    s = prism_x(pw, ph, pr, x_back, x_front, (yc, zc))
    s = s.fuse(prism_x(SWITCH_STEM[0], SWITCH_STEM[1], 0.8, x_body + 0.45, x_back + 0.2, (yc, zc)))
    g = SWITCH_CAP_FIT
    h = [box(x_body, x_tip + 0.3, yc - SWITCH_LEVER[0] / 2.0 - g, yc + SWITCH_LEVER[0] / 2.0 + g,
             zc - SWITCH_LEVER[1] / 2.0 - g, zc + SWITCH_LEVER[1] / 2.0 + g)]
    for dy in (-3.0, -1.9, 1.9, 3.0):                               # grip grooves, clear of the socket
        h.append(box(x_front - 0.4, x_front + 1.0, yc + dy - 0.35, yc + dy + 0.35, zc - ph / 2.0 + 0.8, zc + ph / 2.0 - 0.8))
    return one_solid(cut_all(fix(s), h), "Switch_Cap")


def display_module():
    """Not printed: the 1.77" display module as its maker draws it, where it sits in the body.
    Three pieces so that they can be coloured: the PCB with pin strip and flex tail, the glass, the
    active area (a thin sheet on the glass)."""
    pw, ph, pt = DISPLAY_PCB
    gl, gw, gt, g0 = DISPLAY_GLASS
    xp = DISPLAY_X + gt                                             # front of the PCB
    ya, yb = sorted((display_y(0.0), display_y(pw)))
    pcb = box(xp, xp + pt, ya, yb, VISOR_Z - ph / 2.0, VISOR_Z + ph / 2.0)
    ha, hl, hd = DISPLAY_HOLES
    pcb = cut_all(pcb, [cyl_x(display_y(pw / 2.0 + sl * hl / 2.0), VISOR_Z + sa * ha / 2.0, hd / 2.0, xp - 1.0, xp + pt + 1.0)
                        for sl in (1, -1) for sa in (1, -1)])
    pd, pn = DISPLAY_PINS
    yp = display_y(pd)
    parts = [pcb, box(xp + pt, xp + pt + 2.54, yp - 1.27, yp + 1.27, VISOR_Z - pn * 1.27, VISOR_Z + pn * 1.27)]      # pin strip
    for i in range(pn):                                             # pins: 1.75 out of the front, 8.5 out of the back
        z = VISOR_Z + (i - (pn - 1) / 2.0) * 2.54
        parts.append(box(xp - 1.75, xp + pt + 8.5, yp - 0.32, yp + 0.32, z - 0.32, z + 0.32))
    yf = sorted((display_y(44.7), display_y(47.3)))
    parts.append(box(xp - 0.8, xp, yf[0], yf[1], VISOR_Z - 8.75, VISOR_Z + 8.75))                                   # flex tail
    ya, yb = sorted((display_y(g0), display_y(g0 + gl)))
    glass = box(DISPLAY_X, xp, ya, yb, VISOR_Z - gw / 2.0, VISOR_Z + gw / 2.0)
    aw, ah, ac = DISPLAY_AA
    aa = box(DISPLAY_X - 0.05, DISPLAY_X, display_y(ac) - aw / 2.0, display_y(ac) + aw / 2.0, VISOR_Z - ah / 2.0, VISOR_Z + ah / 2.0)
    return {"REF_Display": fix(fuse_all(parts)), "REF_Display_Glass": glass, "REF_Display_AA": aa}


BUILDERS = [("Shell_Center", shell_center), ("SidePlate_R", side_plate), ("Lid", lid), ("Visor", visor),
            ("Rear_Inlay", rear_inlay), ("Deck", deck), ("Switch_Cap", switch_cap),
            ("HipRing_R", hip_ring)]

COLORS = {
    "Shell_Center": (0.90, 0.89, 0.86), "SidePlate_R": (0.88, 0.87, 0.84), "SidePlate_L": (0.88, 0.87, 0.84),
    "Lid": (1.0, 0.36, 0.08), "HipRing_R": (1.0, 0.36, 0.08), "HipRing_L": (1.0, 0.36, 0.08),
    "Visor": (0.03, 0.03, 0.04), "Rear_Inlay": (0.08, 0.08, 0.09), "Deck": (0.30, 0.32, 0.35), "Switch_Cap": (1.0, 0.36, 0.08), "PCB_Spacer": (0.75, 0.62, 0.20), "REF_PCB": (0.05, 0.38, 0.20), "Display_Back": (0.20, 0.20, 0.22),
    "REF_Speaker": (0.12, 0.12, 0.14), "REF_Display": (0.05, 0.25, 0.70), "REF_Display_Glass": (0.02, 0.02, 0.03), "REF_Display_AA": (0.20, 0.85, 0.95),
}


def build_shapes(only=None):
    out = {}
    for name, fn in BUILDERS:
        if only and name not in only:
            continue
        s = fn()
        if name in ("SidePlate_R", "HipRing_R"):
            out[name[:-1] + "L"] = mirror_y(s)
        if name == "SidePlate_R":
            s = speaker_mount(s)                    # the speaker is on the right plate only
        out[name] = s
        log("%-13s solids %d valid %s vol %.0f mm3" % (name, len(s.Solids), s.isValid(), s.Volume))
    return out


def reference_shapes():
    out = display_module()
    out["REF_Speaker"] = speaker_model()
    return out


def add_to_document(doc, shapes, base_to_global=None, group_name="BodyV3"):
    """Put the parts into `doc` as plain solids named V3_<part>; base_to_global places the base frame."""
    grp = doc.getObject(group_name) or doc.addObject("App::DocumentObjectGroup", group_name)
    made = {}
    for name, s in shapes.items():
        o = doc.getObject("V3_" + name) or doc.addObject("Part::Feature", "V3_" + name)
        o.Label = name
        o.Shape = s
        if base_to_global is not None:
            o.Placement = base_to_global
        if o not in grp.Group:
            grp.addObject(o)
        if App.GuiUp and name in COLORS:
            o.ViewObject.ShapeColor = COLORS[name]
        made[name] = o
    doc.recompute()
    return made
