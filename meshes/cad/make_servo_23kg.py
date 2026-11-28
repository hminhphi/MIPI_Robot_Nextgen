"""Low-profile 23 kg digital servo (NEEBRC-style) as a parametric PartDesign body.

Run inside FreeCAD (GUI or via the FreeCAD MCP `execute_code` tool). It adds two
bodies to the active document without touching anything else:

  Servo_23KG      - case, mounting ears, output boss, 25T spline, cable stub
  ServoHorn_D21   - the 21 mm round horn, seated on the spline

Local frame of Servo_23KG: Z = output shaft axis, origin on that axis at the
bottom of the case. X runs along the case length, Y across its 20 mm width.

Dimensions marked [img] come from the vendor drawing. The others are not on the
drawing and are assumptions - edit them here and re-run.
"""
import math

import FreeCAD as App
import Part
import Sketcher

V = App.Vector
C = Sketcher.Constraint

# ---- dimensions -------------------------------------------------------------
CASE_L = 40.4        # [img] case length
CASE_W = 20.0        # [img] case width
CASE_H = 27.25       # [img] bottom of case -> top of case
BOSS_TOP = 28.65     # [img] bottom of case -> top of the output boss
HOLE_PITCH_L = 49.0  # [img] "49 mm", read as the lengthwise mounting-hole pitch
EAR_Z = 20.22        # [img] bottom of case -> underside of the ears
EAR_TO_TIP = 12.97   # [img] underside of the ears -> tip of the spline
HORN_D = 21.0        # [img] round horn diameter

# The top half follows the standard-size servo pattern (MG996R and similar):
SHAFT_X = 10.0       # shaft axis -> near end of case
EAR_SPAN = 54.0      # overall length over the mounting ears
EAR_T = 2.5          # ear thickness
HOLE_D = 4.4         # mounting holes, slit open to the end of the ear
HOLE_SLIT = 1.2
HOLE_PITCH_W = 10.0
CASE_FILLET = 1.0
BOSS_D = 13.0        # output boss diameter
SPLINE_D = 5.96      # 25T spline major diameter
SPLINE_TEETH = 25
SCREW_D = 2.6        # M3 tap hole in the shaft

EAR_L = (EAR_SPAN - CASE_L) / 2.0
TIP_Z = EAR_Z + EAR_TO_TIP
X0, X1 = -SHAFT_X, CASE_L - SHAFT_X
HW = CASE_W / 2.0


def _plane(body, role="XY_Plane"):
    return [o for o in body.Origin.OutList if getattr(o, "Role", "") == role][0]


def _sketch(body, name, z):
    sk = body.newObject("Sketcher::SketchObject", name)
    sk.AttachmentSupport = [(_plane(body), "")]
    sk.MapMode = "FlatFace"
    sk.AttachmentOffset = App.Placement(V(0, 0, z), App.Rotation())
    sk.Visibility = False
    return sk


def _dist(sk, kind, geo, pos, value):
    """Signed distance of a point from the sketch origin, as a positive constraint."""
    if abs(value) < 1e-9:
        sk.addConstraint(C("PointOnObject", geo, pos, -2 if kind == "DistanceX" else -1))
    elif value > 0:
        sk.addConstraint(C(kind, -1, 1, geo, pos, value))
    else:
        sk.addConstraint(C(kind, geo, pos, -1, 1, -value))


def _rect(sk, x0, y0, x1, y1):
    i = sk.GeometryCount
    sk.addGeometry([
        Part.LineSegment(V(x0, y0, 0), V(x1, y0, 0)),
        Part.LineSegment(V(x1, y0, 0), V(x1, y1, 0)),
        Part.LineSegment(V(x1, y1, 0), V(x0, y1, 0)),
        Part.LineSegment(V(x0, y1, 0), V(x0, y0, 0)),
    ], False)
    sk.addConstraint([
        C("Coincident", i, 2, i + 1, 1), C("Coincident", i + 1, 2, i + 2, 1),
        C("Coincident", i + 2, 2, i + 3, 1), C("Coincident", i + 3, 2, i, 1),
        C("Horizontal", i), C("Horizontal", i + 2), C("Vertical", i + 1), C("Vertical", i + 3),
    ])
    _dist(sk, "DistanceX", i, 1, x0)
    _dist(sk, "DistanceY", i, 1, y0)
    sk.addConstraint(C("DistanceX", i, 1, i, 2, x1 - x0))
    sk.addConstraint(C("DistanceY", i + 1, 1, i + 1, 2, y1 - y0))
    return i


def _circle(sk, x, y, r):
    i = sk.addGeometry(Part.Circle(V(x, y, 0), V(0, 0, 1), r), False)
    sk.addConstraint(C("Radius", i, r))
    if abs(x) < 1e-9 and abs(y) < 1e-9:
        sk.addConstraint(C("Coincident", i, 3, -1, 1))
    else:
        _dist(sk, "DistanceX", i, 3, x)
        _dist(sk, "DistanceY", i, 3, y)
    return i


def _pad(body, name, sk, length):
    f = body.newObject("PartDesign::Pad", name)
    f.Profile = sk
    f.Length = length
    body.Document.recompute()
    return f


def _pocket(body, name, sk, length=None):
    f = body.newObject("PartDesign::Pocket", name)
    f.Profile = sk
    if length is None:
        f.Type = 1          # through all
    else:
        f.Length = length
    body.Document.recompute()
    return f


def make_servo(doc):
    body = doc.addObject("PartDesign::Body", "Servo_23KG")

    # case
    sk = _sketch(body, "CaseSketch", 0)
    _rect(sk, X0, -HW, X1, HW)
    case = _pad(body, "Case", sk, CASE_H)

    # rounded vertical corners
    names = []
    for n, e in enumerate(case.Shape.Edges, 1):
        if len(e.Vertexes) == 2:
            a, b = e.Vertexes[0].Point, e.Vertexes[1].Point
            if abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6 and abs(abs(a.z - b.z) - CASE_H) < 1e-6:
                names.append("Edge%d" % n)
    fil = body.newObject("PartDesign::Fillet", "CaseCorners")
    fil.Base = (case, names)
    fil.Radius = CASE_FILLET
    doc.recompute()

    # seam lines between bottom cover / mid case / top cover
    for name, z in (("SeamLower", 7.5), ("SeamUpper", 19.4)):
        sk = _sketch(body, name + "Sketch", z)
        _rect(sk, X0 - 1, -HW - 1, X1 + 1, HW + 1)
        _rect(sk, X0 + 0.4, -HW + 0.4, X1 - 0.4, HW - 0.4)
        _pocket(body, name, sk, 0.4)

    # mounting ears
    sk = _sketch(body, "EarsSketch", EAR_Z)
    _rect(sk, X0 - EAR_L, -HW, X0 + 1.5, HW)
    _rect(sk, X1 - 1.5, -HW, X1 + EAR_L, HW)
    ears = _pad(body, "Ears", sk, EAR_T)

    # rounded outer corners of the ears
    names = []
    for n, e in enumerate(ears.Shape.Edges, 1):
        if len(e.Vertexes) == 2:
            a, b = e.Vertexes[0].Point, e.Vertexes[1].Point
            vertical = abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6 and abs(abs(a.z - b.z) - EAR_T) < 1e-6
            if vertical and (abs(a.x - (X1 + EAR_L)) < 1e-6 or abs(a.x - (X0 - EAR_L)) < 1e-6):
                names.append("Edge%d" % n)
    fil = body.newObject("PartDesign::Fillet", "EarCorners")
    fil.Base = (ears, names)
    fil.Radius = 1.5
    doc.recompute()

    # mounting holes, each with a slit open to the end of the ear
    sk = _sketch(body, "EarHolesSketch", EAR_Z + EAR_T)
    r, s = HOLE_D / 2.0, HOLE_SLIT / 2.0
    al = math.asin(s / r)
    xm = (X0 + X1) / 2.0
    for side in (-1, 1):
        xc = xm + side * HOLE_PITCH_L / 2.0
        xo = xm + side * (EAR_SPAN / 2.0 + 1.0)
        xa = xc + side * r * math.cos(al)
        for yc in (-HOLE_PITCH_W / 2.0, HOLE_PITCH_W / 2.0):
            circ = Part.Circle(V(xc, yc, 0), V(0, 0, 1), r)
            if side > 0:        # arc runs from the upper slit corner round to the lower one
                arc = Part.ArcOfCircle(circ, al, 2 * math.pi - al)
                y_start, y_end = yc + s, yc - s
            else:
                arc = Part.ArcOfCircle(circ, math.pi + al, 3 * math.pi - al)
                y_start, y_end = yc - s, yc + s
            i = sk.GeometryCount
            sk.addGeometry([
                arc,
                Part.LineSegment(V(xa, y_end, 0), V(xo, y_end, 0)),
                Part.LineSegment(V(xo, y_end, 0), V(xo, y_start, 0)),
                Part.LineSegment(V(xo, y_start, 0), V(xa, y_start, 0)),
            ], False)
            sk.addConstraint([
                C("Coincident", i, 2, i + 1, 1), C("Coincident", i + 1, 2, i + 2, 1),
                C("Coincident", i + 2, 2, i + 3, 1), C("Coincident", i + 3, 2, i, 1),
                C("Horizontal", i + 1), C("Horizontal", i + 3), C("Vertical", i + 2),
                C("Radius", i, r),
            ])
            _dist(sk, "DistanceX", i, 3, xc)
            _dist(sk, "DistanceY", i, 3, yc)
            _dist(sk, "DistanceX", i + 2, 1, xo)
            sk.addConstraint(C("DistanceY", i + 2, 1, i + 2, 2, y_start - y_end) if y_start > y_end
                             else C("DistanceY", i + 2, 2, i + 2, 1, y_end - y_start))
    _pocket(body, "EarHoles", sk, EAR_T + 0.5)

    # output boss
    sk = _sketch(body, "BossSketch", CASE_H)
    _circle(sk, 0, 0, BOSS_D / 2.0)
    _pad(body, "OutputBoss", sk, BOSS_TOP - CASE_H)

    # 25T output spline
    sk = _sketch(body, "SplineSketch", BOSS_TOP)
    ro, ri = SPLINE_D / 2.0, SPLINE_D / 2.0 - 0.28
    n = SPLINE_TEETH * 2
    pts = [V((ro if k % 2 == 0 else ri) * math.cos(2 * math.pi * k / n),
             (ro if k % 2 == 0 else ri) * math.sin(2 * math.pi * k / n), 0) for k in range(n)]
    i0 = sk.GeometryCount
    sk.addGeometry([Part.LineSegment(pts[k], pts[(k + 1) % n]) for k in range(n)], False)
    sk.addConstraint([C("Coincident", i0 + k, 2, i0 + (k + 1) % n, 1) for k in range(n)])
    _pad(body, "Spline", sk, TIP_Z - BOSS_TOP)

    # M3 screw hole in the shaft
    sk = _sketch(body, "ShaftHoleSketch", TIP_Z)
    _circle(sk, 0, 0, SCREW_D / 2.0)
    _pocket(body, "ShaftHole", sk, 6.0)

    # cable grommet and a short cable stub, at the shaft end near the bottom
    sk = _sketch(body, "GrommetSketch", 1.5)
    _rect(sk, X0 - 2.0, -4.5, X0 + 1.0, 4.5)
    _pad(body, "CableGrommet", sk, 5.0)
    sk = _sketch(body, "CableSketch", 2.7)
    _rect(sk, X0 - 14.0, -3.75, X0 - 1.0, 3.75)
    _pad(body, "Cable", sk, 2.6)

    body.Label = "Servo_23KG"
    return body


def make_horn(doc):
    body = doc.addObject("PartDesign::Body", "ServoHorn_D21")
    hub_h, disc_t = 5.25, 2.0
    sk = _sketch(body, "HubSketch", 0)
    _circle(sk, 0, 0, 4.5)
    _pad(body, "Hub", sk, hub_h)
    sk = _sketch(body, "DiscSketch", hub_h - disc_t)
    _circle(sk, 0, 0, HORN_D / 2.0)
    _pad(body, "Disc", sk, disc_t)
    sk = _sketch(body, "HolesSketch", hub_h)
    _circle(sk, 0, 0, 1.6)
    for k in range(8):
        a = 2 * math.pi * k / 8
        _circle(sk, 7.5 * math.cos(a), 7.5 * math.sin(a), 0.8)
    _pocket(body, "ScrewHoles", sk)
    body.Label = "ServoHorn_D21"
    return body


def build(doc=None, origin=V(40, 20, 0)):
    doc = doc or App.ActiveDocument
    servo = make_servo(doc)
    horn = make_horn(doc)
    servo.Placement = App.Placement(origin, App.Rotation())
    horn.Placement = App.Placement(origin + V(0, 0, BOSS_TOP + 0.25), App.Rotation())
    doc.recompute()
    try:                      # dark grey rather than true black, so it reads on a dark viewport
        servo.ViewObject.ShapeColor = (0.27, 0.28, 0.31)
        horn.ViewObject.ShapeColor = (0.50, 0.50, 0.53)
    except Exception:
        pass
    return servo, horn


if __name__ == "__main__":
    build()
