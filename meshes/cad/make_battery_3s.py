"""3S LiPo pack as a PartDesign body, sized from the space it sits in.

The pack lies lengthwise between the two hip servos inside NEO_BODY, resting on
the floor rib, with its top level with the upper faces of the servos. Width and
height are therefore derived from the assembly, not from a datasheet.

Local frame: origin at the centre of the bottom face, X along the 70 mm length,
Z up. The power leads leave the -X end.
"""
import FreeCAD as App
import Part
import Sketcher

V = App.Vector
C = Sketcher.Constraint

LENGTH = 70.0     # user-supplied
WIDTH = 32.5      # 32.7 mm gap between the servo bottoms, minus 0.1 per side
HEIGHT = 26.6     # floor rib (z = -16.6) up to the servo top face (z = +10)
EDGE_R = 3.0      # soft-pack rounding
LEAD_D = 3.2      # 14 AWG silicone lead
LEAD_LEN = 5.0


def _plane(body, role):
    return [o for o in body.Origin.OutList if getattr(o, "Role", "") == role][0]


def make_battery(doc, length=LENGTH, width=WIDTH, height=HEIGHT):
    body = doc.addObject("PartDesign::Body", "Battery_3S")

    sk = body.newObject("Sketcher::SketchObject", "PackSketch")
    sk.AttachmentSupport = [(_plane(body, "XY_Plane"), "")]
    sk.MapMode = "FlatFace"
    x, y = length / 2.0, width / 2.0
    sk.addGeometry([
        Part.LineSegment(V(-x, -y, 0), V(x, -y, 0)), Part.LineSegment(V(x, -y, 0), V(x, y, 0)),
        Part.LineSegment(V(x, y, 0), V(-x, y, 0)), Part.LineSegment(V(-x, y, 0), V(-x, -y, 0)),
    ], False)
    sk.addConstraint([
        C("Coincident", 0, 2, 1, 1), C("Coincident", 1, 2, 2, 1), C("Coincident", 2, 2, 3, 1), C("Coincident", 3, 2, 0, 1),
        C("Horizontal", 0), C("Horizontal", 2), C("Vertical", 1), C("Vertical", 3),
        C("Symmetric", 0, 1, 2, 1, -1, 1),
        C("DistanceX", 0, 1, 0, 2, length), C("DistanceY", 1, 1, 1, 2, width),
    ])
    sk.renameConstraint(9, "Length")
    sk.renameConstraint(10, "Width")
    sk.Visibility = False
    pack = body.newObject("PartDesign::Pad", "Pack")
    pack.Profile = sk
    pack.Length = height
    doc.recompute()

    fil = body.newObject("PartDesign::Fillet", "PackEdges")
    fil.Base = (pack, ["Edge%d" % n for n in range(1, len(pack.Shape.Edges) + 1)])
    fil.Radius = EDGE_R
    doc.recompute()

    # two power leads leaving the -X end, near the top of the pack
    sk = body.newObject("Sketcher::SketchObject", "LeadsSketch")
    sk.AttachmentSupport = [(_plane(body, "YZ_Plane"), "")]
    sk.MapMode = "FlatFace"
    sk.AttachmentOffset = App.Placement(V(0, 0, -x - LEAD_LEN), App.Rotation())
    for i, yc in enumerate((-4.0, 4.0)):
        sk.addGeometry(Part.Circle(V(yc, height - 7.0, 0), V(0, 0, 1), LEAD_D / 2.0), False)
        sk.addConstraint(C("Radius", i, LEAD_D / 2.0))
        sk.addConstraint(C("DistanceX", -1, 1, i, 3, yc) if yc > 0 else C("DistanceX", i, 3, -1, 1, -yc))
        sk.addConstraint(C("DistanceY", -1, 1, i, 3, height - 7.0))
    sk.Visibility = False
    leads = body.newObject("PartDesign::Pad", "Leads")
    leads.Profile = sk
    leads.Length = LEAD_LEN + 2.0
    doc.recompute()

    body.Label = "Battery_3S"
    try:
        body.ViewObject.ShapeColor = (0.16, 0.35, 0.75)
    except Exception:
        pass
    return body


if __name__ == "__main__":
    make_battery(App.ActiveDocument)
