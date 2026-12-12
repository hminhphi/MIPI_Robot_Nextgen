"""After autorouting: tidy the copper, fatten the power trunks where there is room, add the ground
pours, fill them and run DRC. Run with KiCad's python:

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" finish_board_v3.py
"""
import json
import os
import subprocess
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb          # outline, coordinate helpers

MM, mm = pcbnew.FromMM, pcbnew.ToMM
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
REPORT = os.path.join(bb.HERE, "drc_report.json")
MIN_W = 0.15
# the autorouter runs a whole net at one width, and the drivers' 0.65 mm pins limit that to 0.4.
# Away from fine-pitch pins the supply trunks are widened to these values wherever DRC allows it.
WIDE = {"/VBAT": 1.0, "/VBAT_SW": 1.0, "/VBUS": 0.8, "+12V": 0.8, "+5V": 0.6, "+6V_SERVO": 0.8}
FINE_PITCH = ("U5", "U6", "J1", "U3", "U13", "U14")


def drc(refill=False):
    args = [CLI, "pcb", "drc", "--severity-all", "--format", "json", "-o", REPORT]
    if refill:
        args += ["--refill-zones", "--save-board", "--schematic-parity"]
    subprocess.run(args + [bb.DST], capture_output=True, text=True)
    return json.load(open(REPORT, encoding="utf-8"))


def tracks(b):
    return [t for t in b.GetTracks() if t.GetClass() != "PCB_VIA"]


def main():
    b = pcbnew.LoadBoard(bb.DST)
    # 1. segments the autorouter necked down too far
    thin = 0
    for t in tracks(b):
        if mm(t.GetWidth()) < MIN_W - 1e-6:
            t.SetWidth(MM(MIN_W))
            thin += 1
    pcbnew.SaveBoard(bb.DST, b)
    # 2. vias are left alone. Removing the ones DRC calls "dangling" before the pours exist broke real
    #    connections twice (a via that only meets the ground pour, or sits in a pad, looks dangling then).
    b = pcbnew.LoadBoard(bb.DST)
    dangling = []
    # 3. wider supply trunks
    fine = [p.GetPosition() for f in b.GetFootprints() if f.GetReference() in FINE_PITCH for p in f.Pads()]

    def near_fine(t):
        for q in (t.GetStart(), t.GetEnd()):
            for p in fine:
                if abs(q.x - p.x) < MM(3.0) and abs(q.y - p.y) < MM(3.0):
                    return True
        return False

    original = {}
    for t in tracks(b):
        w = WIDE.get(t.GetNetname())
        if w and mm(t.GetWidth()) < w and not near_fine(t):
            original[t.m_Uuid.AsString()] = t.GetWidth()
            t.SetWidth(MM(w))
    pcbnew.SaveBoard(bb.DST, b)
    widened = len(original)
    for _ in range(6):
        rep = drc()
        bad = set()
        for x in rep.get("violations", []):
            if x.get("type") in ("clearance", "shorting_items", "copper_edge_clearance", "hole_clearance", "tracks_crossing", "solder_mask_bridge"):
                for it in x.get("items", []):
                    if it.get("uuid") in original:
                        bad.add(it["uuid"])
        if not bad:
            break
        b = pcbnew.LoadBoard(bb.DST)
        for t in tracks(b):
            u = t.m_Uuid.AsString()
            if u in bad:
                t.SetWidth(original.pop(u))
        pcbnew.SaveBoard(bb.DST, b)
    # 4. ground pours on both sides: solid on SMD pads, thermal spokes on through-hole pins
    b = pcbnew.LoadBoard(bb.DST)
    if not any(z.GetNetname() == "GND" and not z.GetIsRuleArea() for z in b.Zones()):
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            z = pcbnew.ZONE(b)
            z.SetLayer(layer)
            z.SetNet(b.FindNet("GND"))
            z.SetAssignedPriority(0)
            z.SetLocalClearance(MM(0.25))
            z.SetMinThickness(MM(0.25))
            z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)
            z.SetThermalReliefGap(MM(0.3))
            z.SetThermalReliefSpokeWidth(MM(0.4))
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
            o = z.Outline()
            o.NewOutline()
            for x, y in bb.OUTLINE:
                o.Append(bb.P(x, y).x, bb.P(x, y).y)
            b.Add(z)
    pcbnew.SaveBoard(bb.DST, b)
    n_t, n_v = len(tracks(b)), sum(1 for t in b.GetTracks() if t.GetClass() == "PCB_VIA")
    kept = {}
    for t in tracks(b):
        if t.m_Uuid.AsString() in original:
            kept[t.GetNetname()] = kept.get(t.GetNetname(), 0.0) + mm(t.GetLength())
    print("tracks %d, vias %d | %d thin segments widened to %.2f | %d dangling vias removed" % (n_t, n_v, thin, MIN_W, len(dangling)))
    print("supply trunks widened on %d of %d candidate segments: %s" % (
        len(original), widened, ", ".join("%s %.0f mm at %.1f" % (n, l, WIDE[n]) for n, l in sorted(kept.items()))))
    rep = drc(refill=True)
    # 5. stitch the two ground pours together: a via wherever both sides have ground copper with room for it
    b = pcbnew.LoadBoard(bb.DST)
    fills = {}
    for i in range(b.GetAreaCount()):
        z = b.GetArea(i)
        if not z.GetIsRuleArea():
            fills[z.GetLayer()] = z.GetFilledPolysList(z.GetLayer())
    have = [(v.GetPosition().x, v.GetPosition().y) for v in b.GetTracks() if v.GetClass() == "PCB_VIA" and v.GetNetname() == "GND"]
    r = 0.75
    ring = [(0, 0)] + [(r * c, r * s) for c, s in ((1, 0), (-1, 0), (0, 1), (0, -1), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7))]
    new = set()
    if len(fills) == 2 and len(have) < 20:
        y = -17.0
        while y <= 43.0:
            x = -33.0
            while x <= 33.0:
                ok = all(f.Contains(pcbnew.VECTOR2I(MM(bb.OX + x + dx), MM(bb.OY + y + dy))) for f in fills.values() for dx, dy in ring)
                if ok:
                    v = pcbnew.PCB_VIA(b)
                    v.SetPosition(bb.P(x, y))
                    v.SetWidth(pcbnew.F_Cu, MM(0.6))
                    v.SetDrill(MM(0.3))
                    v.SetNet(b.FindNet("GND"))
                    b.Add(v)
                    new.add(v.m_Uuid.AsString())
                x += 4.0
            y += 4.0
        pcbnew.SaveBoard(bb.DST, b)
        rep = drc(refill=True)
        bad = {it.get("uuid") for x in rep.get("violations", []) if x.get("severity") == "error" for it in x.get("items", [])} & new
        if bad:
            b = pcbnew.LoadBoard(bb.DST)
            for v in [v for v in b.GetTracks() if v.m_Uuid.AsString() in bad]:
                b.Remove(v)
            pcbnew.SaveBoard(bb.DST, b)
            rep = drc(refill=True)
        print("ground stitching vias added: %d" % (len(new) - len(bad)))
    print("DRC after zone fill: %d violations, %d unconnected, %d schematic parity" % (
        len(rep.get("violations", [])), len(rep.get("unconnected_items", [])), len(rep.get("schematic_parity", []))))


if __name__ == "__main__":
    main()
