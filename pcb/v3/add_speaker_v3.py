"""Add the speaker amplifier to the ROUTED v3 board without re-routing the rest of it. Run once with
KiCad's python, then patch_route_v3.py (routes the new connections) and silk_v3.py (silk, pours, DRC):

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" add_speaker_v3.py

U8 MAX98357A (TQFN-16, I2S class D), C15 10uF + C16 100nF on its VDD, R23 634k from +3.3V to SD_MODE
((L+R)/2 mode; standby by itself when BCLK stops), J13 speaker jack (JST-PH 2 pin). They sit in the free rear-left
corner of the board; build_board_v3.py carries the same parts (NEW / PLACE / RENET) for a full rebuild.
"""
import os
import re
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
SPEAKER = ["U8", "C15", "C16", "R23", "J13"]


def main():
    b = pcbnew.LoadBoard(bb.DST)
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    if "U8" in fps:
        print("speaker parts are already on the board")
        return 0
    sch = open(bb.SCH, encoding="utf-8").read()
    uuid = {}
    for m in re.finditer(r'\(symbol\s+\(lib_id "[^"]+"\)(.*?)\(property "Reference" "([^"]+)"', sch, re.S):
        u = re.findall(r'\(uuid "([0-9a-f-]+)"\)', m.group(1))
        if u:
            uuid[m.group(2)] = u[-1]

    def net(name):
        n = b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(b, name)
            b.Add(n)
        return n

    for spec in ("U2.18", "U2.23", "U2.24"):
        ref, num = spec.split(".")
        for pad in fps[ref].Pads():
            if pad.GetNumber() == num:
                pad.SetNet(net(bb.RENET[spec]))
    for ref in SPEAKER:
        lib, name, value, pads = bb.NEW[ref]
        fp = pcbnew.FootprintLoad(os.path.join(bb.LIB, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(value)
        for pad in fp.Pads():
            if ref == "U8" and pad.GetNumber() == "":           # the thermal vias of the exposed pad: part of pad 17 (ground)
                pad.SetNumber("17")
                pad.SetDrillSize(pcbnew.VECTOR2I(MM(0.3), MM(0.3)))      # 0.2 in the library: below a standard process
                pad.SetSize(pcbnew.F_Cu, pcbnew.VECTOR2I(MM(0.55), MM(0.55)))
            if pad.GetNumber() in pads:
                pad.SetNet(net(pads[pad.GetNumber()]))
        if ref in uuid:
            fp.SetPath(pcbnew.KIID_PATH("/" + uuid[ref]))
        x, y, a = bb.PLACE[ref]
        fp.SetPosition(bb.P(x, y))
        fp.SetOrientationDegrees(a)
        b.Add(fp)
        fps[ref] = fp
    # ground stitching vias that the new parts now sit on (they would join the pads they touch)
    area = (-25.6, -9.4, 23.4, 36.4)
    tracks = [x for x in b.GetTracks() if x.GetClass() != "PCB_VIA"]
    gone = []
    for v in [x for x in b.GetTracks() if x.GetClass() == "PCB_VIA"]:
        q = v.GetPosition()
        vx, vy = mm(q.x) - bb.OX, mm(q.y) - bb.OY
        if area[0] < vx < area[1] and area[2] < vy < area[3]:
            if not any(x.GetStart() == q or x.GetEnd() == q for x in tracks):
                gone.append("(%.1f, %.1f)" % (vx, vy))
                b.Remove(v)
    print("stitching vias removed under the new parts:", " ".join(gone))
    # the three ground pins between signal pins are too close to them for the pour: tie them to the exposed pad
    gnd = b.FindNet("GND")
    for (xa, ya), (xb, yb) in (((-12.56, 32.75), (-13.5, 32.75)), ((-15.44, 33.25), (-14.5, 33.25)), ((-13.75, 34.44), (-13.75, 33.5))):
        tr = pcbnew.PCB_TRACK(b)
        tr.SetStart(bb.P(xa, ya))
        tr.SetEnd(bb.P(xb, yb))
        tr.SetWidth(MM(0.2))
        tr.SetLayer(pcbnew.F_Cu)
        tr.SetNet(gnd)
        b.Add(tr)
    # schematic fields and the names KiCad gives unconnected pins, so that the board matches the schematic
    for ref in SPEAKER:
        m = re.search(r'\(property "Reference" "%s".*?(?=
	\(symbol|
	\(sheet_instances|\Z)' % ref, sch, re.S)
        for field in ("Description", "Datasheet"):
            v = re.search(r'\(property "%s" "([^"]*)"' % field, m.group(0)) if m else None
            if v and v.group(1):
                fps[ref].SetField(field, v.group(1))
    names = {"2": "GAIN_SLOT", "5": "NC", "6": "NC", "12": "NC", "13": "NC"}
    for pad in fps["U8"].Pads():
        if pad.GetNumber() in names:
            pad.SetNet(net("unconnected-(U8-%s-Pad%s)" % (names[pad.GetNumber()], pad.GetNumber())))
    # courtyard check against every other part
    boxes = {}
    for f in b.GetFootprints():
        crt = [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]
        if crt and f.GetLayer() == pcbnew.F_Cu:
            boxes[f.GetReference()] = (min(mm(r.GetLeft()) for r in crt) - bb.OX, max(mm(r.GetRight()) for r in crt) - bb.OX,
                                       min(mm(r.GetTop()) for r in crt) - bb.OY, max(mm(r.GetBottom()) for r in crt) - bb.OY)
    bad = 0
    for ref in SPEAKER:
        for other, box in boxes.items():
            if other != ref and other != "U2" and bb.overlap(boxes[ref], box, -0.01):
                print("!! courtyards overlap: %s %s x %s %s" % (ref, boxes[ref], other, box))
                bad += 1
        if not bb.inside_outline(boxes[ref], 0.3):
            print("!! %s too close to the board edge" % ref)
            bad += 1
    for ref in SPEAKER:
        print("  %-4s at %s  pads: %s" % (ref, bb.PLACE[ref], " ".join("%s[%s](%.2f,%.2f)" % (
            q.GetNumber(), q.GetNetname(), mm(q.GetPosition().x) - bb.OX, mm(q.GetPosition().y) - bb.OY) for q in fps[ref].Pads()
            if q.GetNumber() not in ("17",) or q.GetAttribute() == pcbnew.PAD_ATTRIB_SMD)))
    pcbnew.SaveBoard(bb.DST, b)
    bb.write_project_rules()
    print("saved, %d placement problems" % bad)
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
