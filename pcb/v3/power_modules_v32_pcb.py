"""Board part of the v3.2 power change (see power_modules_v32_sch.py). KiCad python:

    "C:/Program Files/KiCad/10.0/bin/python.exe" power_modules_v32_pcb.py in.kicad_pcb out.kicad_pcb

Places the whole modules and new jacks (positions chosen with preview/module_placer.html), swaps the
footprints, renames / moves the nets, and rips the copper that has to be routed again. Routing is
done afterwards (KiCadRoutingTools + build/finish.sh). Board coordinates bx = x - 150, by = y - 100.
"""
import re
import sys

import pcbnew

SRC, OUT = sys.argv[1], sys.argv[2]
HERE = __file__.rsplit("\\", 1)[0].rsplit("/", 1)[0]
SCH = HERE + "/MIPI_Nextgen_v3.kicad_sch"
STD = "C:/Program Files/KiCad/10.0/share/kicad/footprints/"
MIPI = HERE + "/MIPI.pretty"

DROP = ["U1", "U16", "L4", "D3", "D4", "C48", "C49", "C50", "C51", "C52", "C53", "R40", "R41", "R42", "R43"]
# ref -> (library, footprint, side, bx, by, rotation, {pad: net})
SWAP = {
    "CN2": (MIPI, "Module_FlyingRC_BEC5A_29x18", "B", 9.5, 9.0, 0, {"1": "GND", "2": "/VBAT_SW", "3": "GND", "4": "+6V_SERVO"}),
    "J11": (STD + "Connector_PinHeader_2.54mm.pretty", "PinHeader_1x03_P2.54mm_Vertical", "F", -32.15, 13.05, 0, None),
    "J10": (STD + "Connector_PinHeader_2.54mm.pretty", "PinHeader_1x03_P2.54mm_Vertical", "F", 32.15, 13.55, 0, None),
    "J2": (STD + "Connector_JST.pretty", "JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical", "F", -29.9, 25.0, 90, None),
    "J3": (STD + "Connector_JST.pretty", "JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical", "F", 29.65, 25.5, 90, None),
}
NEW = {
    "CN3": (MIPI, "Module_MP1584_3V3_22x17_SMD", "B", -16.2, -0.5, 90, {"1": "GND", "2": "/3V3_IN", "3": "GND", "4": "+3.3V"},
            "MP1584EN_3V3_MODULE"),
    "D5": (STD + "Diode_SMD.pretty", "D_SOD-123", "B", None, None, 0, {"1": "/3V3_IN", "2": "/VBAT_SW"}, "B5819W"),
    "D6": (STD + "Diode_SMD.pretty", "D_SOD-123", "B", None, None, 0, {"1": "/3V3_IN", "2": "/VBUS"}, "B5819W"),
}
# pad net changes on parts that stay
RENET = {("J1", "+5V"): "/VBUS", ("C2", "+5V"): "/VBUS", ("U8", "+5V"): "+3.3V", ("D1", "+5V"): "+3.3V",
         ("C15", "+5V"): "+3.3V", ("C16", "+5V"): "+3.3V", ("J8", "+5V"): "unconnected-(J8-Pin_1-Pad1)"}
# copper ripped whole (routed again)
RIP_NETS = {"+5V", "/L5_SW", "/L5_BST", "/L5_FB", "/L5_COMP", "/L5_CC", "/L5_FREQ", "/VBAT_SW", "+6V_SERVO",
            "/VBUS", "/3V3_IN", "SDA0", "SCL0", "SDA1", "SCL1"}


def mm(v):
    return pcbnew.FromMM(v)


def sch_symbols():
    """ref -> (uuid, {property: value}) from the schematic."""
    s = open(SCH, encoding="utf-8").read()
    out = {}
    for m in re.finditer(r'\n\t\(symbol\n\t\t\(lib_id "[^"]+"\)(.*?)\n\t\)', s, re.S):
        body = m.group(1)
        ref = re.search(r'\(property "Reference" "([^"]*)"', body).group(1)
        uid = re.search(r'\n\t\t\(uuid "([^"]+)"\)', body).group(1)
        props = dict(re.findall(r'\(property "([^"]+)" "([^"]*)"', body))
        out[ref] = (uid, props)
    return out


def net(b, name):
    n = b.FindNet(name)
    if n is None:
        n = pcbnew.NETINFO_ITEM(b, name)
        b.Add(n)
    return n


def set_fields(fp, props):
    for k, v in props.items():
        if k in ("Reference",):
            continue
        if k == "Value":
            fp.SetValue(v)
            continue
        if fp.HasField(k):
            fp.GetField(k).SetText(v)
        else:
            fp.SetField(k, v)
            if fp.HasField(k):
                fp.GetField(k).SetVisible(False)


def place(b, fp, side, bx, by, rot):
    fp.SetPosition(pcbnew.VECTOR2I(mm(150 + bx), mm(100 + by)))
    if side == "B":
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    fp.SetOrientationDegrees(rot)


def bbox_cy(fp):
    cy = fp.GetCourtyard(pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd)
    bb = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False, False)
    return bb.GetLeft() / 1e6 - 150, bb.GetTop() / 1e6 - 100, bb.GetRight() / 1e6 - 150, bb.GetBottom() / 1e6 - 100


def main():
    b = pcbnew.LoadBoard(SRC)
    syms = sch_symbols()
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    old_nets = {r: {p.GetNumber(): p.GetNetname() for p in fps[r].Pads()} for r in SWAP}
    remove = [fps[r] for r in DROP if r in fps]
    placed = {}
    # ---- swapped footprints ----
    for ref, (lib, name, side, bx, by, rot, nets) in SWAP.items():
        old = fps[ref]
        fp = pcbnew.FootprintLoad(lib, name)
        fp.SetReference(ref)
        fp.SetPath(old.GetPath())
        fp.SetSheetname(old.GetSheetname())
        fp.SetSheetfile(old.GetSheetfile())
        b.Add(fp)
        place(b, fp, side, bx, by, rot)
        set_fields(fp, syms[ref][1])
        nets = nets or old_nets[ref]
        for p in fp.Pads():
            if p.GetNumber() in nets:
                p.SetNet(net(b, nets[p.GetNumber()]))
        remove.append(old)
        placed[ref] = fp
    # ---- new footprints ----
    root = fps["U2"].GetPath().AsString().rsplit("/", 1)[0]
    for ref, (lib, name, side, bx, by, rot, nets, value) in NEW.items():
        fp = pcbnew.FootprintLoad(lib, name)
        fp.SetReference(ref)
        fp.SetPath(pcbnew.KIID_PATH(root + "/" + syms[ref][0]))
        fp.SetSheetname(fps["U2"].GetSheetname())
        fp.SetSheetfile(fps["U2"].GetSheetfile())
        b.Add(fp)
        placed[ref] = fp
        if bx is not None:
            place(b, fp, side, bx, by, rot)
        set_fields(fp, syms[ref][1])
        for p in fp.Pads():
            if p.GetNumber() in nets:
                p.SetNet(net(b, nets[p.GetNumber()]))
    # CN3: input end (pads 1/2) towards +y, near the BEC's battery pad and the USB socket (short VBUS / VBAT_SW runs);
    # the 3V3 output end faces the front
    cn3 = placed["CN3"]
    ys = {p.GetNumber(): p.GetPosition().y for p in cn3.Pads()}
    if ys["2"] < ys["4"]:
        cn3.SetOrientationDegrees(cn3.GetOrientationDegrees() + 180)
    # GH jacks / headers: move so their courtyard sits where the placer put it
    for ref, (lib, name, side, bx, by, rot, nets) in SWAP.items():
        if ref.startswith("J"):
            x0, y0, x1, y1 = bbox_cy(placed[ref])
            if ref in ("J2", "J3"):        # (bx, by) is the wanted courtyard centre
                dx, dy = bx - (x0 + x1) / 2, by - (y0 + y1) / 2
                placed[ref].Move(pcbnew.VECTOR2I(mm(dx), mm(dy)))
    # ---- pad nets of parts that stay ----
    for f in b.GetFootprints():
        for p in f.Pads():
            k = (f.GetReference(), p.GetNetname())
            if k in RENET:
                p.SetNet(net(b, RENET[k]))
    # ---- diodes next to the CN3 input end, on the underside ----
    inp = [p.GetPosition() for p in cn3.Pads() if p.GetNumber() == "2"][0]
    ix, iy = inp.x / 1e6 - 150, inp.y / 1e6 - 100
    taken = []
    for f in b.GetFootprints():
        if f.GetReference() in DROP or f.GetReference() in ("D5", "D6") or f in remove:
            continue
        if f.IsFlipped():
            taken.append(bbox_cy(f))
        for p in f.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                q = p.GetPosition(); s = p.GetSize(pcbnew.F_Cu).x / 2e6 + 0.3
                taken.append((q.x / 1e6 - 150 - s, q.y / 1e6 - 100 - s, q.x / 1e6 - 150 + s, q.y / 1e6 - 100 + s))
    for z in b.Zones():                      # the ESP32 antenna keep-out
        if z.GetIsRuleArea():
            zb = z.GetBoundingBox()
            taken.append((zb.GetLeft() / 1e6 - 150 - 0.3, zb.GetTop() / 1e6 - 100 - 0.3, zb.GetRight() / 1e6 - 150 + 0.3, zb.GetBottom() / 1e6 - 100 + 0.3))
    for ref in ("D5", "D6"):
        best = None
        for i in range(-24, 25):
            for j in range(-24, 25):
                x, y = ix + i * 0.5, iy + j * 0.5
                for rot in (0, 90):
                    w, h = (5.6, 2.4) if rot == 0 else (2.4, 5.6)
                    r = (x - w / 2 - 0.2, y - h / 2 - 0.2, x + w / 2 + 0.2, y + h / 2 + 0.2)
                    if any(not (r[2] <= t[0] or r[0] >= t[2] or r[3] <= t[1] or r[1] >= t[3]) for t in taken):
                        continue
                    d = (x - ix) ** 2 + (y - iy) ** 2
                    if best is None or d < best[0]:
                        best = (d, x, y, rot, r)
        _, x, y, rot, r = best
        place(b, placed[ref], "B", x, y, rot)
        taken.append(bbox_cy(placed[ref]))
        print("%s at (%.1f, %.1f) rot %d" % (ref, x, y, rot))
    # ---- rip copper ----
    n = 0
    for t in list(b.GetTracks()):
        if t.GetNetname() in RIP_NETS:
            b.Remove(t)
            n += 1
    for f in remove:                 # last: removing footprints before the other edits crashes KiCad
        b.Remove(f)
    # the emptied nets (+5V, /L5_*) are left in the net list; KiCad drops them on the next update
    pcbnew.SaveBoard(OUT, b)
    for ref, fp in placed.items():
        print(ref, "side", "B" if fp.IsFlipped() else "F", "courtyard", tuple(round(v, 2) for v in bbox_cy(fp)),
              [(p.GetNumber(), p.GetNetname()) for p in fp.Pads()][:5])
    print("ripped %d tracks/vias, removed %d footprints" % (n, len(remove)))


main()
