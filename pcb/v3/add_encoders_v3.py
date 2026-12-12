"""Add four break-off AS5600 encoder boards to the finished v3 board (one fab order, panel under 100 x 100 mm):
two for the robot's legs, two spare / to sell on their own (user, 2026-12-04).

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" add_encoders_v3.py

Each encoder board is the one the shin pocket was drawn for (cad/cad/build_legs_v3.py, ENC_BOARD / encoder_ref):
16 x 24.2 mm, corner radius 3, AS5600 (SOIC-8) on the board centre = the motor axis, two slots 3.4 x 5.0 for the M3 (were 3.1 x 4.7 for M2.5)
screws at +-8.75 across, four wire holes (2.0 mm pitch) 6.2 from the centre toward the knee.
  U   AS5600, 3.3 V mode: VDD5V and VDD3V3 tied to 3V3, DIR to GND, OUT and PGO open
  C   100 nF on 3V3
  J   wire pads, left to right: 3V3, SDA, SCL, GND (labelled; J2 / J3 on the main board are SDA SCL GND 3V3)
The boards hang behind the main board's rear edge, right of the USB tongue, in two columns of two: A on the main
board, B under A; C right of A and D right of B (the front edge has connectors standing out over it, the rear edge
left of the tongue is too short). Every joint is two 3 mm tabs across a 2 mm routed gap (on the long sides at +-7.5,
on the short sides at +-3.0), each tab perforated with two rows of 0.5 mm holes ("mouse bites"):
the row on the main board's side sits just outside its edge (no hole in its copper), the rows on the encoder boards
sit 0.1 mm inside their edges, so nothing stands proud of an encoder board after it is snapped off.
The new footprints are "board only" (not in the schematic). Panel: 94.05 x 85 mm. Run it on the board without
encoder boards (it stops if U9 is there).
"""
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "MIPI_Nextgen_v3.kicad_pcb")
KLIB = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
OX, OY = 150.0, 100.0            # board frame of build_board_v3.py (P(bx, by))
MM, mm = pcbnew.FromMM, pcbnew.ToMM

EDGE_Y = 31.0                    # main board: the straight rear edge right of the USB tongue (x 8.5 .. 31)
GAP = 2.0                        # routed gap at every joint
ENC = (24.2, 16.0, 3.0)          # size along X, along Y, corner radius
CX = 21.75                       # encoder boards: centre X
TABS = (-7.5, 7.5)               # tab centres of a horizontal joint, relative to the board centre X
TABS_V = (-3.0, 3.0)             # tab centres of a vertical joint (on the 10 mm straight side), relative to the centre Y
TAB_W = 3.0
BITE = (0.5, (-1.2, -0.4, 0.4, 1.2))     # hole diameter, hole centres across a tab
TRACK = 0.3
LOG = open(os.path.join(HERE, "build", "add_encoders_v3.log"), "w", encoding="utf-8")


def log(*a):
    LOG.write(" ".join(str(x) for x in a) + "\n")
    LOG.flush()


def P(x, y):
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def main():
    b = pcbnew.LoadBoard(PCB)
    refs = {f.GetReference() for f in b.GetFootprints()}
    if "U9" in refs:
        log("encoder boards are already on the board")
        return 0
    edge_w = None
    rear = None
    for d in b.GetDrawings():
        if d.GetLayer() != pcbnew.Edge_Cuts:
            continue
        edge_w = d.GetWidth()
        s, e = d.GetStart(), d.GetEnd()
        ys = (round(mm(s.y) - OY, 2), round(mm(e.y) - OY, 2))
        xs = sorted((round(mm(s.x) - OX, 2), round(mm(e.x) - OX, 2)))
        if d.GetShapeStr() == "Line" and ys == (EDGE_Y, EDGE_Y) and xs == [8.5, 31.0]:
            rear = d
    assert rear is not None, "rear edge (8.5, 31) - (31, 31) not found"
    b.Remove(rear)

    def line(x0, y0, x1, y1, layer=pcbnew.Edge_Cuts, w=None):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(x0, y0))
        s.SetEnd(P(x1, y1))
        s.SetLayer(layer)
        s.SetWidth(edge_w if w is None else MM(w))
        b.Add(s)

    def arc(cx, cy, r, a0, a1):
        import math
        pts = [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in (a0, (a0 + a1) / 2.0, a1)]
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_ARC)
        s.SetArcGeometry(P(*pts[0]), P(*pts[1]), P(*pts[2]))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(edge_w)
        b.Add(s)

    def split_edge(y, x0, x1, cx, tabs=TABS):
        """straight edge at y from x0 to x1 with an opening at every tab (tab centres relative to cx)"""
        cuts = sorted((cx + t - TAB_W / 2.0, cx + t + TAB_W / 2.0) for t in tabs)
        x = x0
        for a, c in cuts:
            line(x, y, a, y)
            x = c
        line(x, y, x1, y)

    def split_edge_v(x, y0, y1, cy, tabs=TABS_V):
        """the same for a straight edge at x from y0 to y1"""
        cuts = sorted((cy + t - TAB_W / 2.0, cy + t + TAB_W / 2.0) for t in tabs)
        y = y0
        for a, c in cuts:
            line(x, y, x, a)
            y = c
        line(x, y, x, y1)

    def tab_walls(y0, y1, cx, tabs=TABS):
        for t in tabs:
            for sx in (-1, 1):
                line(cx + t + sx * TAB_W / 2.0, y0, cx + t + sx * TAB_W / 2.0, y1)

    def tab_walls_v(x0, x1, cy, tabs=TABS_V):
        for t in tabs:
            for sy in (-1, 1):
                line(x0, cy + t + sy * TAB_W / 2.0, x1, cy + t + sy * TAB_W / 2.0)

    npth = [0]

    def hole(x, y, d, w=None, ref=None):
        """one unplated hole (round, or a slot d x w) as a board-only footprint"""
        npth[0] += 1
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref or "MB%d" % npth[0])
        fp.SetValue("slot" if w else "mouse_bite")
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        fp.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        pad = pcbnew.PAD(fp)
        pad.SetNumber("")
        pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        size = pcbnew.VECTOR2I(MM(w or d), MM(d))
        pad.SetShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_OVAL if w else pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetSize(pcbnew.F_Cu, size)
        if w:
            pad.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_OBLONG)
        pad.SetDrillSize(size)
        pad.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
        fp.Add(pad)
        fp.SetPosition(P(x, y))
        b.Add(fp)

    def bites(y, cx, tabs=TABS):
        for t in tabs:
            for dx in BITE[1]:
                hole(cx + t + dx, y, BITE[0])

    def bites_v(x, cy, tabs=TABS_V):
        for t in tabs:
            for dy in BITE[1]:
                hole(x, cy + t + dy, BITE[0])

    def net(name):
        n = b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(b, name)
            b.Add(n)
        return n

    def track(n, pts, w=TRACK):
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(P(x0, y0))
            t.SetEnd(P(x1, y1))
            t.SetWidth(MM(w))
            t.SetLayer(pcbnew.F_Cu)
            t.SetNet(n)
            b.Add(t)

    def text(s, x, y, h=0.8, layer=pcbnew.F_SilkS, rot=0.0):
        t = pcbnew.PCB_TEXT(b)
        t.SetText(s)
        t.SetPosition(P(x, y))
        t.SetTextAngleDegrees(rot)
        t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(MM(h), MM(h)))
        t.SetTextThickness(MM(0.15 * h / 0.8))
        b.Add(t)

    def part(lib, name, ref, value, x, y, rot=0.0):
        fp = pcbnew.FootprintLoad(os.path.join(KLIB, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(value)
        fp.Value().SetVisible(False)
        fp.Reference().SetVisible(False)
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_BOARD_ONLY)
        fp.SetPosition(P(x, y))
        fp.SetOrientationDegrees(rot)
        b.Add(fp)
        return fp

    def encoder(tag, cx, cy, u, c, j, slots):
        """one encoder board centred on (cx, cy); the wire pads are on its -Y side. Draws its corner arcs; the
        straight edges are drawn by the caller (whole, or split at the tabs of a joint)."""
        hx, hy, r = ENC[0] / 2.0, ENC[1] / 2.0, ENC[2]
        x0, x1, y0, y1 = cx - hx, cx + hx, cy - hy, cy + hy
        for (ax, ay, a0) in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
            arc(ax, ay, r, a0, a0 + 90)
        nets = {k: net("ENC%s_%s" % (tag, k)) for k in ("3V3", "GND", "SCL", "SDA")}
        chip = part("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", u, "AS5600", cx, cy)
        pin = {}
        for pad in chip.Pads():
            q = pad.GetPosition()
            pin[pad.GetNumber()] = (mm(q.x) - OX, mm(q.y) - OY)
            k = {"1": "3V3", "2": "3V3", "4": "GND", "8": "GND", "6": "SDA", "7": "SCL"}.get(pad.GetNumber())
            if k:
                pad.SetNet(nets[k])
        log(tag, "AS5600 pads", {k: (round(v[0] - cx, 3), round(v[1] - cy, 3)) for k, v in pin.items()})
        assert pin["1"][0] < cx and pin["1"][1] < cy and pin["8"][0] > cx and pin["8"][1] < cy, "unexpected SOIC pad layout"
        cap = part("Capacitor_SMD", "C_0805_2012Metric", c, "100nF", cx - 5.0, cy, 90.0)
        cpad = {}
        for pad in cap.Pads():
            q = pad.GetPosition()
            top = mm(q.y) - OY < cy
            pad.SetNet(nets["3V3" if top else "GND"])
            cpad["3V3" if top else "GND"] = (mm(q.x) - OX, mm(q.y) - OY)
        # wire pads: 0.8 mm holes, 2.0 mm pitch
        hdr = pcbnew.FOOTPRINT(b)
        hdr.SetReference(j)
        hdr.SetValue("ENC wires")
        hdr.Reference().SetVisible(False)
        hdr.Value().SetVisible(False)
        hdr.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_THROUGH_HOLE)
        hy_ = cy - 6.2
        order = ("3V3", "SDA", "SCL", "GND")
        hpos = {}
        hdr.SetPosition(P(cx - 3.0, hy_))
        b.Add(hdr)
        for i, k in enumerate(order):
            pad = pcbnew.PAD(hdr)
            pad.SetNumber(str(i + 1))
            pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
            pad.SetShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_RECT if i == 0 else pcbnew.PAD_SHAPE_CIRCLE)
            pad.SetSize(pcbnew.F_Cu, pcbnew.VECTOR2I(MM(1.45), MM(1.45)))
            pad.SetDrillSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
            pad.SetLayerSet(pcbnew.PAD.PTHMask())
            pad.SetNet(nets[k])
            hpos[k] = (cx - 3.0 + 2.0 * i, hy_)
            pad.SetPosition(P(*hpos[k]))
            hdr.Add(pad)
            pad.SetPosition(P(*hpos[k]))
        for i, sx in enumerate((-1, 1)):
            hole(cx + sx * 8.75, cy, 3.4, 5.0, ref=slots[i])     # M3 (was 3.1 x 4.7 for M2.5; user 2026-12-12)
        # tracks, top layer (all four nets without a via)
        p1, p2, p4, p6, p7, p8 = (pin[k] for k in "124678")
        track(nets["3V3"], [hpos["3V3"], (hpos["3V3"][0], p1[1]), p1, p2])
        track(nets["3V3"], [p2, (cpad["3V3"][0], p2[1]), cpad["3V3"]])
        # SDA and SCL come in between the two pad rows, under the chip; GND runs round the outside
        track(nets["SCL"], [hpos["SCL"], (hpos["SCL"][0], p7[1]), p7])
        track(nets["SDA"], [hpos["SDA"], (hpos["SDA"][0], p6[1]), p6])
        ring_x, ring_y = cx + 4.9, cy + 3.7
        track(nets["GND"], [hpos["GND"], (hpos["GND"][0], p8[1]), p8, (ring_x, p8[1]), (ring_x, ring_y),
                            (cpad["GND"][0], ring_y), cpad["GND"]])
        track(nets["GND"], [(p4[0], ring_y), p4])
        # silk
        for k in order:
            text(k, hpos[k][0], hy_ + 2.25, 0.8, rot=90.0)      # upright beside its pad: 0.8 mm letters do not fit across
        text("MIPI ENC %s" % tag, cx, cy + 5.3, 0.9)
        text("AS5600", cx, cy + 6.8, 0.8)
        return (x0, x1, y0, y1, r)

    hx, hy, r = ENC[0] / 2.0, ENC[1] / 2.0, ENC[2]
    ya = EDGE_Y + GAP + hy                        # row 1 (A, C), row 2 (B, D)
    yb = ya + ENC[1] + GAP
    cxc = CX + ENC[0] + GAP                       # column 2 (C, D), right of column 1 (A, B)
    boards = {"A": (CX, ya, "U9", "C17", "J14", ("H5", "H6")), "B": (CX, yb, "U10", "C18", "J15", ("H7", "H8")),
              "C": (cxc, ya, "U11", "C19", "J16", ("H9", "H10")), "D": (cxc, yb, "U12", "C20", "J17", ("H11", "H12"))}
    used = {f.GetReference() for f in b.GetFootprints()}
    clash = [ref for v in boards.values() for ref in (v[2], v[3], v[4]) + v[5] if ref in used]
    assert not clash, "references already on the board: %s" % clash
    box = {k: encoder(k, *v) for k, v in boards.items()}
    # main rear edge with two tab openings, tabs to A
    split_edge(EDGE_Y, 8.5, 31.0, CX)
    tab_walls(EDGE_Y, EDGE_Y + GAP, CX)
    bites(EDGE_Y + BITE[0] / 2.0, CX)             # just outside the main board's edge
    # horizontal edges: top / bottom of every board; a joint where a board sits above another
    below = {"A": "B", "C": "D"}
    for k, (x0, x1, y0, y1, _) in box.items():
        cx = boards[k][0]
        top_joint = k in ("A", "B", "D")          # A hangs on the main board, B on A, D on C
        bot_joint = k in below
        if top_joint:
            split_edge(y0, x0 + r, x1 - r, cx)
            bites(y0 + 0.1, cx)                   # 0.1 inside the encoder board
        else:
            line(x0 + r, y0, x1 - r, y0)
        if bot_joint:
            split_edge(y1, x0 + r, x1 - r, cx)
            bites(y1 - 0.1, cx)
            tab_walls(y1, y1 + GAP, cx)
        else:
            line(x0 + r, y1, x1 - r, y1)
    # vertical edges: a joint between the two columns (A-C, B-D)
    for k, (x0, x1, y0, y1, _) in box.items():
        cy = boards[k][1]
        if k in ("A", "B"):
            line(x0, y0 + r, x0, y1 - r)
            split_edge_v(x1, y0 + r, y1 - r, cy)
            bites_v(x1 - 0.1, cy)
            tab_walls_v(x1, x1 + GAP, cy)
        else:
            split_edge_v(x0, y0 + r, y1 - r, cy)
            bites_v(x0 + 0.1, cy)
            line(x1, y0 + r, x1, y1 - r)
    # dashed marks on the silk along every break line
    for cx, y in ((CX, EDGE_Y + GAP / 2.0), (CX, box["A"][3] + GAP / 2.0), (cxc, box["C"][3] + GAP / 2.0)):
        for t in TABS:
            for k in range(3):
                x = cx + t - 1.25 + k * 1.0
                line(x, y, x + 0.5, y, pcbnew.F_SilkS, 0.15)
    for k in ("A", "B"):
        x, cy = box[k][1] + GAP / 2.0, boards[k][1]
        for t in TABS_V:
            for i in range(3):
                y = cy + t - 1.25 + i * 1.0
                line(x, y, x, y + 0.5, pcbnew.F_SilkS, 0.15)
    b.BuildConnectivity()
    pcbnew.SaveBoard(PCB, b)
    xr, yr = box["D"][1], box["D"][3]
    log("saved; panel X %.2f .. %.2f, Y %.2f .. %.2f  = %.2f x %.2f mm" % (-34.0, xr, -18.0, yr, xr + 34.0, yr + 18.0))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        import traceback
        log(traceback.format_exc())
        raise
