"""Add a battery-voltage divider to the ROUTED v3 board (and to the schematic) without re-routing the rest.

The v3 board had no way to measure the battery: /VBAT only went to the P-MOS switch. The user agreed (2026-12-05)
to add one before ordering. Circuit, taken AFTER the power switch (+12V) so that nothing drains the pack when the
robot is off:

    +12V --R24 100k 1%--+--R25 22k 1%-- GND        V(IO3) = V(+12V) * 22 / 122
                         |                         3S: 12.6 V -> 2.27 V, 9.0 V -> 1.62 V
                         +-- /VBAT_SENSE -> U2 pad 15 = IO3 (ADC1_CH2)

No filter capacitor: the only free spots for one sit above the SY8205 module CN2 (bottom side), where there is no
ground pour on B.Cu and the F.Cu pour breaks into an island (tried 2026-12-05). The divider's 18 kOhm source
impedance is fine for the ESP32-S3 ADC; the firmware averages many samples instead.

IO3 is a strapping pin only for the JTAG source and only when EFUSE_STRAP_JTAG_SEL is burnt (it is not by default);
IO1 / IO18 stay free for the motor bench (HX711). Parts are 0603 on the top side, in the only free spots near the
nets (found by a grid scan of copper + courtyards): R25 / R24 side by side in the strip between C10 and D1.

Run once with KiCad's python, then route and check (see pcb/v3 README notes in the script's main()):

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" add_vbat_sense_v3.py
"""
import os
import re
import sys
import uuid as uuidlib

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
PARTS = ["R24", "R25"]
ROOT_PATH = "/ff3e354e-1086-4269-8dde-b7f7a105b051"     # root sheet uuid of MIPI_Nextgen_v3.kicad_sch
NET = "/VBAT_SENSE"

# schematic: symbol origin of each new part (vertical, pins at y -+3.81); free area right of the ESP32 sheet part
SCH_X, SCH_Y = 160.02, 154.94


def u():
    return str(uuidlib.uuid4())


def sch_block(text, ref):
    for m in re.finditer(r'\n\t\(symbol\n\t\t\(lib_id "([^"]+)"\)(.*?)\n\t\)', text, re.S):
        if re.search(r'\(property "Reference" "%s"' % re.escape(ref), m.group(2)):
            return m.group(0)
    raise KeyError(ref)


def clone(template, ref, value, footprint, x, y, angle=None):
    """Copy a placed symbol: new uuids, moved to (x, y), new reference / value / footprint."""
    m = re.search(r'\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\)', template)
    ox, oy = float(m.group(1)), float(m.group(2))
    dx, dy = x - ox, y - oy

    def move(mt):
        return "(at %s %s %s)" % (round(float(mt.group(1)) + dx, 4), round(float(mt.group(2)) + dy, 4), mt.group(3))

    s = re.sub(r'\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\)', move, template)
    s = re.sub(r'\(uuid "[0-9a-f-]+"\)', lambda _: '(uuid "%s")' % u(), s)
    old_ref = re.search(r'\(property "Reference" "([^"]+)"', s).group(1)
    s = s.replace('"%s"' % old_ref, '"%s"' % ref)
    if value is not None:
        s = re.sub(r'\(property "Value" "[^"]*"', '(property "Value" "%s"' % value, s, count=1)
    if footprint is not None:
        s = re.sub(r'\(property "Footprint" "[^"]*"', '(property "Footprint" "%s"' % footprint, s, count=1)
    s = re.sub(r'\(project "[^"]+"', '(project "MIPI_Nextgen_v3"', s)
    return s


def wire(x0, y0, x1, y1):
    return ('\n\t(wire\n\t\t(pts\n\t\t\t(xy %s %s) (xy %s %s)\n\t\t)\n\t\t(stroke\n\t\t\t(width 0)\n\t\t\t(type default)\n'
            '\t\t)\n\t\t(uuid "%s")\n\t)' % (x0, y0, x1, y1, u()))


def junction(x, y):
    return '\n\t(junction\n\t\t(at %s %s)\n\t\t(diameter 0)\n\t\t(color 0 0 0 0)\n\t\t(uuid "%s")\n\t)' % (x, y, u())


def label(name, x, y, angle):
    just = "right bottom" if angle == 180 else "left bottom"
    return ('\n\t(label "%s"\n\t\t(at %s %s %d)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n'
            '\t\t\t(justify %s)\n\t\t)\n\t\t(uuid "%s")\n\t)' % (name, x, y, angle, just, u()))


def note(text, x, y):
    return ('\n\t(text "%s"\n\t\t(exclude_from_sim no)\n\t\t(at %s %s 0)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n'
            '\t\t\t)\n\t\t\t(justify left bottom)\n\t\t)\n\t\t(uuid "%s")\n\t)' % (text, x, y, u()))


def next_pwr(text, n):
    nums = [int(v) for v in re.findall(r'"#PWR0*(\d+)"', text)]
    start = max(nums) + 1
    return ["#PWR%d" % (start + i) for i in range(n)]


def add_to_schematic():
    sch = open(bb.SCH, encoding="utf-8").read()
    if "VBAT_SENSE" in sch:
        print("schematic already has VBAT_SENSE")
        return sch
    r_t = sch_block(sch, "R23")
    p12_t, gnd_t = sch_block(sch, "#PWR0100"), sch_block(sch, "#PWR119")
    X, Y = SCH_X, SCH_Y
    pwr = next_pwr(sch, 2)
    add = []
    add.append(clone(r_t, "R24", "100K", "Resistor_SMD:R_0603_1608Metric", X, Y))
    add.append(clone(p12_t, pwr[0], None, None, X, round(Y - 3.81, 2)))
    add.append(clone(r_t, "R25", "22K", "Resistor_SMD:R_0603_1608Metric", X, round(Y + 10.16, 2)))
    add.append(clone(gnd_t, pwr[1], None, None, X, round(Y + 13.97, 2)))
    yn = round(Y + 5.08, 2)
    add.append(wire(X, round(Y + 3.81, 2), X, round(Y + 6.35, 2)))
    add.append(wire(X, yn, round(X + 12.7, 2), yn))
    add.append(junction(X, yn))
    add.append(label("VBAT_SENSE", round(X + 12.7, 2), yn, 0))
    add.append(note("Battery sense (after the switch): V(IO3) = V(+12V) x 22/122, 12.6 V -> 2.27 V",
                    round(X - 7.62, 2), round(Y - 10.16, 2)))
    # U2 IO3 (pin 15) ends at (93.98, 39.37): a stub and the label, as the other ESP32 signals
    add.append(wire(93.98, 39.37, 91.44, 39.37))
    add.append(label("VBAT_SENSE", 91.44, 39.37, 180))
    i = sch.rindex("\n\t(sheet_instances") if "\n\t(sheet_instances" in sch else sch.rindex("\n)")
    sch = sch[:i] + "".join("\n" + a if a.startswith("\t") else a for a in add) + sch[i:]
    open(bb.SCH, "w", encoding="utf-8", newline="\n").write(sch)
    print("schematic: R24, R25, %s, label VBAT_SENSE on U2 IO3" % ", ".join(pwr))
    return sch


def main():
    sch = add_to_schematic()
    b = pcbnew.LoadBoard(bb.DST)
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    if "R24" in fps:
        print("divider parts are already on the board")
        return 0
    uuid = {}
    for m in re.finditer(r'\(symbol\s+\(lib_id "[^"]+"\)(.*?)\(property "Reference" "([^"]+)"', sch, re.S):
        found = re.findall(r'\(uuid "([0-9a-f-]+)"\)', m.group(1))
        if found:
            uuid[m.group(2)] = found[-1]

    def net(name):
        n = b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(b, name)
            b.Add(n)
        return n

    for pad in fps["U2"].Pads():
        if pad.GetNumber() == "15":
            pad.SetNet(net(bb.RENET["U2.15"]))
    for ref in PARTS:
        lib, name, value, pads = bb.NEW[ref]
        fp = pcbnew.FootprintLoad(os.path.join(bb.LIB, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(value)
        x, y, a = bb.PLACE[ref]
        fp.SetPosition(bb.P(x, y))       # position first, then the pads keep their place on it
        fp.SetOrientationDegrees(a)
        for pad in fp.Pads():
            if pad.GetNumber() in pads:
                pad.SetNet(net(pads[pad.GetNumber()]))
        if ref in uuid:
            fp.SetPath(pcbnew.KIID_PATH("/" + uuid[ref]))
        fp.SetField("Description", "Resistor")
        b.Add(fp)
        fps[ref] = fp
    # stitching vias (no track attached) that the new parts would sit on
    tracks = [x for x in b.GetTracks() if x.GetClass() != "PCB_VIA"]
    gone = []
    for ref in PARTS:
        x, y, _ = bb.PLACE[ref]
        for v in [t for t in b.GetTracks() if t.GetClass() == "PCB_VIA"]:
            q = v.GetPosition()
            vx, vy = mm(q.x) - bb.OX, mm(q.y) - bb.OY
            if abs(vx - x) < 2.0 and abs(vy - y) < 1.2 and not any(t.GetStart() == q or t.GetEnd() == q for t in tracks):
                gone.append("(%.1f, %.1f)" % (vx, vy))
                b.Remove(v)
    print("stitching vias removed under the new parts:", " ".join(gone) or "none")
    # courtyard check against every other top part (and the ESP32 module body)
    boxes = {}
    for f in b.GetFootprints():
        crt = [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]
        if crt and f.GetLayer() == pcbnew.F_Cu:
            boxes[f.GetReference()] = (min(mm(r.GetLeft()) for r in crt) - bb.OX, max(mm(r.GetRight()) for r in crt) - bb.OX,
                                       min(mm(r.GetTop()) for r in crt) - bb.OY, max(mm(r.GetBottom()) for r in crt) - bb.OY)
    boxes["U2body"] = (-34.1, -7.6, -11.2, 8.4)
    bad = 0
    for ref in PARTS:
        for other, box in boxes.items():
            if other != ref and other != "U2" and bb.overlap(boxes[ref], box, -0.01):
                print("!! courtyards overlap: %s %s x %s %s" % (ref, boxes[ref], other, box))
                bad += 1
    for ref in PARTS:
        print("  %-4s at %s  pads: %s" % (ref, bb.PLACE[ref], " ".join("%s[%s](%.2f,%.2f)" % (
            q.GetNumber(), q.GetNetname(), mm(q.GetPosition().x) - bb.OX, mm(q.GetPosition().y) - bb.OY)
            for q in fps[ref].Pads())))
    pcbnew.SaveBoard(bb.DST, b)
    bb.write_project_rules()
    print("saved, %d placement problems" % bad)
    print("next: kicad-cli drc --refill-zones --save-board, patch_route_v3.py, refill + drc, fab_export_v3.py")
    print("(2026-12-05 run: patch_route put the +12V via inside R24 pad 1; it was moved to (2.92, 10.98), see")
    print(" build/backup_before_vbat/fix_vbat_vias.py)")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
