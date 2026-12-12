"""Board part of the 2S power change, step 1: placement only (no routing). Run with KiCad's python:

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" place_power_2s_v3.py [source board] [stage board]

Reads the routed v3 board and writes build/stage_2s.kicad_pcb:
  * the two buck modules CN1 / CN2 leave the underside
  * the four converters of power_2s.py are placed on the UNDERSIDE (their parts are under 3.5 mm tall,
    the deck posts leave 6 mm), the charge LED D2 on top beside the USB socket
  * Q1 output and R24 go to /VBAT_SW, the USB VBUS pins to /VBUS
  * the ESP32 module moves 2.5 mm outwards and the board is cut away under what is left of the antenna

Each block below is drawn as seen from the UNDERSIDE (footprints not mirrored): ref -> (x, y, rotation) around
the IC; BLOCKS gives where the IC sits on the board (bx, by) and how the block is turned.
"""
import os
import re
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_board_v3 as bb
import power_2s as pw

MM, mm = pcbnew.FromMM, pcbnew.ToMM
SRC = sys.argv[1] if len(sys.argv) > 1 else bb.DST
STAGE = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "build", "stage_2s.kicad_pcb")
U2_SHIFT = -2.5                     # the ESP32 module moves this far in bx (the lid opening leaves 3 mm per side)
NOTCH_BY = (-10.9, 8.0)             # board cut away under the antenna between these by

LAYOUT = {
    "U13": {  # boost: inductor to the left (on the board: right under the switch Q1), output capacitors to the right
        "U13": (0, 0, 0), "L1": (-8.7, 0, 0), "C21": (-8.8, -4.78, 180), "C22": (-1.0, 6.95, 0),
        "C30": (3.3, 1.03, 270), "C27": (5.3, 1.73, 270), "C28": (7.7, 1.73, 270), "C29": (10.1, 1.73, 270), "R28": (12.2, 1.0, 270),
        "R30": (5.0, -2.3, 0), "C31": (8.1, -2.3, 0), "R27": (5.4, -3.9, 0), "R29": (8.5, -3.9, 0),
        "C24": (-0.75, -4.25, 90), "R26": (-3.1, -4.4, 180), "R32": (1.1, -4.3, 90), "R31": (2.7, -4.3, 90),
        "C25": (-3.0, 4.4, 180), "C23": (-0.7, 4.25, 270), "C26": (1.0, 4.25, 270)},
    "U16": {  # logic buck: inductor and output to the left, input to the right
        "U16": (0, 0, 0), "L4": (-6.7, -1.9, 180), "D3": (-3.6, -6.5, 0), "C50": (1.6, -3.6, 180), "D4": (6.2, -3.95, 0),
        "C49": (5.3, -1.2, 0), "R41": (5.3, 0.64, 0), "C48": (5.5, 2.6, 0), "R40": (-5.3, 1.7, 180), "C53": (-8.4, 1.7, 180),
        "R43": (-5.3, 3.3, 180), "R42": (-2.2, 3.6, 180), "C51": (-11.0, -3.0, 90), "C52": (-11.0, 0.6, 270)},
}
# IC -> (bx, by, turn of the whole block). Seen from the top a block appears mirrored left-right.
# the boost sits in the rear strip, between the MPU socket pins and the USB socket, beside the switch Q1;
# the logic buck front right, where the Mini-360 module used to be
BLOCKS = {"U13": (0.6, 27.1, 0), "U16": (15.3, -6.93, 0)}
TOP = {}
# the servo module stays where it always was: ref -> (bx, by, rotation). Tried and dropped on 2026-12-09: 3 mm to
# the left (its battery pad lands on the ESP32's thermal vias), turned round (13 open connections instead of 6)
MODULES = {"CN2": (-2.5, 7.5, 0)}
RENET = {"Q1.5": "/VBAT_SW", "Q1.6": "/VBAT_SW", "Q1.7": "/VBAT_SW", "Q1.8": "/VBAT_SW", "R24.1": "/VBAT_SW"}


def board_xy(ic, x, y):
    bx0, by0, turn = BLOCKS[ic]
    rx, ry = bb.rot_pt(x, y, turn)
    return bx0 - rx, by0 + ry          # mirrored: the block is looked at from below


def main():
    # CN1 / CN2 are cut out of the file text: removing footprints through the API leaves this KiCad build's
    # board object in a bad state (Pads() stops working)
    text = open(SRC, encoding="utf-8").read()
    start = 0
    while True:
        i = text.find("\n\t(footprint ", start)
        if i < 0:
            break
        depth, j = 0, i + 2
        while True:
            c = text[j]
            depth += c == "("
            depth -= c == ")"
            j += 1
            if depth == 0:
                break
        if re.search(r'\(property "Reference" "(CN1)"', text[i:j]):
            text = text[:i] + text[j:]
        else:
            start = j
    tmp = os.path.join(HERE, "_no_modules.kicad_pcb")
    open(tmp, "w", encoding="utf-8", newline="\n").write(text)
    b = pcbnew.LoadBoard(tmp)
    os.remove(tmp)
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    sch = open(bb.SCH, encoding="utf-8").read()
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

    for spec, name in RENET.items():
        ref, num = spec.split(".")
        for pad in fps[ref].Pads():
            if pad.GetNumber() == num:
                pad.SetNet(net(name))
    # ---- ESP32 outwards ----
    u2 = fps["U2"]
    p = u2.GetPosition()
    if abs(mm(p.x) - bb.OX - bb.PLACE["U2"][0]) < 0.01:
        u2.SetPosition(pcbnew.VECTOR2I(p.x + MM(U2_SHIFT), p.y))
        for i in range(b.GetAreaCount()):
            z = b.GetArea(i)
            if z.GetZoneName() == "antenna keep-out":
                z.Move(pcbnew.VECTOR2I(MM(U2_SHIFT), 0))
    u2_min_pad = min(mm(q.GetBoundingBox().GetLeft()) for q in u2.Pads()) - bb.OX
    print("ESP32 now at bx %.2f; its leftmost pad edge is at bx %.2f" % (mm(u2.GetPosition().x) - bb.OX, u2_min_pad))

    # ---- new parts ----
    where = {}
    for ic, parts in LAYOUT.items():
        for ref, (x, y, r) in parts.items():
            where[ref] = (ic, x, y, r)
    placed = {}
    for ref, (kind, value, fpname, pins, _) in pw.PARTS.items():
        lib, name = (fpname or pw.ICS[kind][0]).split(":")
        fp = pcbnew.FootprintLoad(os.path.join(bb.LIB, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(value)
        p1 = [q for q in fp.Pads() if q.GetNumber() == "1"][0].GetPosition()
        l1 = (mm(p1.x), mm(p1.y))                       # pad 1 in the footprint's own frame
        b.Add(fp)                                       # on the board first: flipping a loose footprint crashes
        if ref in TOP:
            bx, by, a = TOP[ref]
            fp.SetPosition(bb.P(bx, by))
            fp.SetOrientationDegrees(a)
        else:
            ic, x, y, r = where[ref]
            bx, by = board_xy(ic, x, y)
            dx, dy = bb.rot_pt(l1[0], l1[1], r)
            want = board_xy(ic, x + dx, y + dy)        # where pad 1 has to end up
            fp.SetPosition(bb.P(bx, by))
            fp.Flip(fp.GetPosition(), False)
            best = None
            for a in (0, 90, 180, 270):
                fp.SetOrientationDegrees(a)
                q = [q for q in fp.Pads() if q.GetNumber() == "1"][0].GetPosition()
                d = abs(mm(q.x) - bb.OX - want[0]) + abs(mm(q.y) - bb.OY - want[1])
                if best is None or d < best[0]:
                    best = (d, a)
            fp.SetOrientationDegrees(best[1])
            if best[0] > 0.02:
                print("!! %s: pad 1 is %.2f mm from where the layout wants it" % (ref, best[0]))
        for pad in fp.Pads():
            if pad.GetNumber() in pins:
                pad.SetNet(net(pins[pad.GetNumber()]))
        if ref in uuid:
            fp.SetPath(pcbnew.KIID_PATH("/" + uuid[ref]))
        fps[ref] = fp
        placed[ref] = fp
    # ---- modules ----
    for ref, (bx, by, a) in MODULES.items():
        lib, name = pw.MODULES[ref][0].split(":")
        if ref in fps:
            fp = fps[ref]
            fp.SetPosition(bb.P(bx, by))
            fp.SetOrientationDegrees(a)
        else:
            fp = pcbnew.FootprintLoad(os.path.join(HERE, lib + ".pretty"), name)
            fp.SetFPID(pcbnew.LIB_ID(lib, name))
            fp.SetReference(ref)
            b.Add(fp)
            fp.SetPosition(bb.P(bx, by))
            fp.Flip(fp.GetPosition(), False)
            fp.SetOrientationDegrees(a)
            if ref in uuid:
                fp.SetPath(pcbnew.KIID_PATH("/" + uuid[ref]))
        fp.SetValue(pw.MODULES[ref][1])
        for pad in fp.Pads():
            pad.SetNet(net(pw.MODULES[ref][2][pad.GetNumber()]))
            r_ = pad.GetBoundingBox()
            print("  %s.%s %-10s bx %6.2f..%6.2f by %6.2f..%6.2f" % (ref, pad.GetNumber(), pad.GetNetname(), mm(r_.GetLeft()) - bb.OX,
                  mm(r_.GetRight()) - bb.OX, mm(r_.GetTop()) - bb.OY, mm(r_.GetBottom()) - bb.OY))
        fps[ref] = fp
        placed[ref] = fp
    missing = [r for r in pw.PARTS if r not in where and r not in TOP]
    if missing:
        print("!! not in a layout:", missing)

    # ---- checks: courtyards against each other, against through-hole pads and against the outline ----
    def crt(f, layer):
        rs = [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == layer]
        if not rs:
            return None
        return (min(mm(r.GetLeft()) for r in rs) - bb.OX, max(mm(r.GetRight()) for r in rs) - bb.OX,
                min(mm(r.GetTop()) for r in rs) - bb.OY, max(mm(r.GetBottom()) for r in rs) - bb.OY)

    bad = 0
    bot = {r: crt(f, pcbnew.B_CrtYd) for r, f in placed.items() if f.GetLayer() == pcbnew.B_Cu}
    refs = sorted(bot)
    for i, a in enumerate(refs):
        for c in refs[i + 1:]:
            if bb.overlap(bot[a], bot[c], -0.005):
                print("!! courtyards overlap: %s x %s" % (a, c))
                bad += 1
    tht = []
    for f in b.GetFootprints():
        if f.GetReference().startswith("MB") or f.GetReference() in placed:
            continue
        for q in f.Pads():
            if q.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) and mm(q.GetDrillSize().x) > 0.45:
                r = q.GetBoundingBox()
                tht.append((f.GetReference() + "." + q.GetNumber(), (mm(r.GetLeft()) - bb.OX, mm(r.GetRight()) - bb.OX,
                                                                     mm(r.GetTop()) - bb.OY, mm(r.GetBottom()) - bb.OY)))
    for a in refs:
        for name, box in tht:
            if bb.overlap(bot[a], box, 0.15):
                print("!! %s is within 0.15 mm of the through-hole pad %s" % (a, name))
                bad += 1
        x0, x1, y0, y1 = bot[a]
        on_tab = x0 >= -25.7 and x1 <= 7.2 and y1 <= 35.5          # the rear tab, in front of the USB / switch pins
        if not (x0 >= -33.7 and x1 <= 33.7 and y0 >= -17.7 and (y1 <= 30.85 or on_tab)):
            print("!! %s leaves the board: %s" % (a, tuple(round(v, 2) for v in bot[a])))
            bad += 1
    top = {f.GetReference(): crt(f, pcbnew.F_CrtYd) for f in b.GetFootprints() if f.GetLayer() == pcbnew.F_Cu}
    for a in TOP:
        for c, box in top.items():
            if c != a and box and bb.overlap(top[a], box, -0.005):
                print("!! top courtyards overlap: %s x %s" % (a, c))
                bad += 1
    for ic in LAYOUT:
        boxes = [bot[r] for r in LAYOUT[ic]]
        print("  block %-4s bx %6.2f..%6.2f  by %6.2f..%6.2f" % (ic, min(v[0] for v in boxes), max(v[1] for v in boxes),
                                                             min(v[2] for v in boxes), max(v[3] for v in boxes)))
    os.makedirs(os.path.dirname(STAGE), exist_ok=True)
    pcbnew.SaveBoard(STAGE, b)

    # ---- outline: cut the board away under the antenna (text edit: the API cannot remove drawings safely) ----
    notch_x = round(u2_min_pad - 0.7, 2)
    text = open(STAGE, encoding="utf-8").read()
    xl = bb.OX - 34.0
    done = 0
    for m in re.finditer(r'\n\t\(gr_line\n\t\t\(start ([-\d.]+) ([-\d.]+)\)\n\t\t\(end ([-\d.]+) ([-\d.]+)\)(.*?)\n\t\)', text, re.S):
        x0, y0, x1, y1 = (float(m.group(k)) for k in (1, 2, 3, 4))
        if '"Edge.Cuts"' in m.group(5) and abs(x0 - xl) < 1e-3 and abs(x1 - xl) < 1e-3 and min(y0, y1) < bb.OY + NOTCH_BY[0] and max(y0, y1) > bb.OY + NOTCH_BY[1]:
            ya, yb = bb.OY + NOTCH_BY[0], bb.OY + NOTCH_BY[1]
            lo, hi = min(y0, y1), max(y0, y1)
            pts = [(xl, lo), (xl, ya), (bb.OX + notch_x, ya), (bb.OX + notch_x, yb), (xl, yb), (xl, hi)]
            new = ""
            for (ax, ay), (cx, cy) in zip(pts, pts[1:]):
                seg = m.group(0)
                seg = seg.replace("(start %s %s)" % (m.group(1), m.group(2)), "(start %s %s)" % (round(ax, 4), round(ay, 4)))
                seg = seg.replace("(end %s %s)" % (m.group(3), m.group(4)), "(end %s %s)" % (round(cx, 4), round(cy, 4)))
                seg = re.sub(r'\(uuid "[0-9a-f-]+"\)', lambda _: '(uuid "%s")' % __import__("uuid").uuid4(), seg)
                new += seg
            text = text[:m.start()] + new + text[m.end():]
            done = 1
            break
    open(STAGE, "w", encoding="utf-8", newline="\n").write(text)
    print("antenna notch: bx -34..%.2f, by %.1f..%.1f %s" % (notch_x, NOTCH_BY[0], NOTCH_BY[1], "" if done else "!! left edge line not found"))
    import shutil
    shutil.copyfile(bb.DST.replace(".kicad_pcb", ".kicad_pro"), STAGE.replace(".kicad_pcb", ".kicad_pro"))
    print("saved %s, %d placement problems" % (STAGE, bad + (0 if done else 1)))
    return 0 if bad == 0 and done else 1


if __name__ == "__main__":
    sys.exit(main())
