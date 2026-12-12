"""Copper pours along the power paths. For each power net, every track of it is grown by a margin on its own layer;
the union becomes a zone of that net, filled above the ground pours. The fill takes all the copper the clearances
leave round the track, so the path is as wide as the board allows there - and it follows the existing routing,
so nothing new has to be routed. Run after the routing, before finish_board_v3.py (which adds the ground pours
when there are none) and silk_v3.py (which refills).

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" power_pours_v3.py
"""
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM = pcbnew.FromMM
# mm each side of the track centre line. 2S pack (2026-12-09): the switched battery rail and the switch nodes of
# the four converters are poured too.
GROW = {"+12V": 2.0, "+6V_SERVO": 2.2, "/VBAT": 2.0, "/VBAT_SW": 2.2, "/VBUS": 1.2, "+5V": 1.0,
        "/BST_SW": 1.5, "/SRV_LX": 1.5, "/CHG_LX": 1.0, "/L5_SW": 0.8, "/CHG_VSYS": 1.0}
# POUR_EXTRA="+3.3V:0.8,NET:mm" pours more nets (trial runs)
for _kv in filter(None, os.environ.get("POUR_EXTRA", "").split(",")):
    _n, _g = _kv.rsplit(":", 1); GROW[_n] = float(_g)
PRIORITY = 2


def main():
    b = pcbnew.LoadBoard(bb.DST)
    old = [z for z in b.Zones() if z.GetNetname() in GROW and not z.GetIsRuleArea()]
    for z in old:
        b.Remove(z)
    made = 0
    for net, g in GROW.items():
        ni = b.FindNet(net)
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            ps = pcbnew.SHAPE_POLY_SET()
            for t in b.GetTracks():
                if t.GetNetname() == net and t.IsOnLayer(L):
                    t.TransformShapeToPolygon(ps, L, MM(g), MM(0.02), pcbnew.ERROR_OUTSIDE)
            for f in b.GetFootprints():
                for p in f.Pads():
                    if p.GetNetname() == net and p.IsOnLayer(L):
                        p.TransformShapeToPolygon(ps, L, MM(0.6), MM(0.02), pcbnew.ERROR_OUTSIDE)
            if ps.OutlineCount() == 0:
                continue
            ps.Simplify()
            for i in range(ps.OutlineCount()):
                z = pcbnew.ZONE(b)
                z.SetLayer(L)
                z.SetNet(ni)
                z.SetAssignedPriority(PRIORITY)
                z.SetLocalClearance(MM(0.25))
                z.SetMinThickness(MM(0.25))
                z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
                z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
                z.SetZoneName("%s pour" % net)
                o = z.Outline()
                o.NewOutline()
                ch = ps.Outline(i)
                for j in range(ch.PointCount()):
                    o.Append(ch.CPoint(j).x, ch.CPoint(j).y)
                b.Add(z)
                made += 1
    # round the power switch Q1: the 12 V side gets a second path on the bottom, through vias right beside the
    # drain pins (5-8); the pins alone neck the current down
    # (the source pins 1-3 sit 2 mm from the board edge: no room for vias there, the battery side stays on top)
    for net, rect, vias in ():        # (the extra pour round Q1 went with the 2S change: the servo buck sits under it now)
        ni = b.FindNet(net)
        z = pcbnew.ZONE(b)
        z.SetLayer(pcbnew.B_Cu)
        z.SetNet(ni)
        z.SetAssignedPriority(PRIORITY)
        z.SetLocalClearance(MM(0.25))
        z.SetMinThickness(MM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        z.SetZoneName("%s at Q1" % net)
        z.SetAssignedPriority(PRIORITY + 1)
        o = z.Outline()
        o.NewOutline()
        x0, x1, y0, y1 = rect
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            o.Append(bb.P(x, y).x, bb.P(x, y).y)
        b.Add(z)
        made += 1
        have = [(v.GetPosition().x, v.GetPosition().y) for v in b.GetTracks() if v.GetClass() == "PCB_VIA"]
        for x, y in vias:
            q = bb.P(x, y)
            if (q.x, q.y) in have:
                continue
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(q)
            v.SetWidth(pcbnew.F_Cu, MM(0.6))
            v.SetDrill(MM(0.3))
            v.SetNet(ni)
            b.Add(v)
    pcbnew.SaveBoard(bb.DST, b)
    print("power pours: %d zones (%s)" % (made, ", ".join("%s +%.1f mm" % kv for kv in GROW.items())))


if __name__ == "__main__":
    main()
