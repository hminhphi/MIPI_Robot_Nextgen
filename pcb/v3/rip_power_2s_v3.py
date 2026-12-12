"""2S power change, step 2: take away the old copper that is in the way. Run with KiCad's python:

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" rip_power_2s_v3.py [stage board] [work board]

build/stage_2s.kicad_pcb -> build/work_2s.kicad_pcb
  * every track and via of the old supply nets goes (they are laid out again for the new converters)
  * a track or via of another net goes when it touches a pad of a new part or of the moved ESP32
  * all copper pours go (ground is poured again after routing); rule areas stay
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
STAGE = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "build", "stage_2s.kicad_pcb")
WORK = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "build", "work_2s.kicad_pcb")
# The old supply copper stays wherever it is still right (the servo rail, the 5 V net round the regulator and the
# USB socket, the +12V runs to the two drivers): those paths are known to fit between the signals. What goes is the
# old +12V copper that is battery voltage now - (bx0, bx1, by0, by1) boxes, a track with an end inside goes:
#   the spur from C11 round the ESP32 to the servo module's input, and the run from Q1 past R24 to C10
SUPPLY = {"+12V", "+6V_SERVO"}          # +5V and /VBAT keep their old copper
OLD_12V_GONE = [(-26.2, -15.0, -0.5, 11.5), (1.5, 6.0, 10.5, 24.5)]
GAP = 0.2


def seg_box_dist(ax, ay, bx_, by_, box):
    """Distance from a segment to an axis-aligned box (0 when it touches)."""
    x0, x1, y0, y1 = box
    best = 1e9
    n = max(1, int(((bx_ - ax) ** 2 + (by_ - ay) ** 2) ** 0.5 / 0.05))
    for k in range(n + 1):
        px, py = ax + (bx_ - ax) * k / n, ay + (by_ - ay) * k / n
        dx = max(x0 - px, 0.0, px - x1)
        dy = max(y0 - py, 0.0, py - y1)
        best = min(best, (dx * dx + dy * dy) ** 0.5)
    return best


def main():
    b = pcbnew.LoadBoard(STAGE)
    pads = []          # (net, layers, box)
    for f in b.GetFootprints():
        ref = f.GetReference()
        if ref not in pw.PARTS and ref not in pw.MODULES and ref not in ("U2", "Q1", "R24"):
            continue
        for q in f.Pads():
            r = q.GetBoundingBox()
            lay = [k for k, L in ((0, pcbnew.F_Cu), (1, pcbnew.B_Cu)) if q.IsOnLayer(L)]
            if q.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                lay = [0, 1]
            pads.append((q.GetNetname(), lay, (mm(r.GetLeft()), mm(r.GetRight()), mm(r.GetTop()), mm(r.GetBottom()))))
    # Saving the stage board lets KiCad hand a pad's net to an old track that happens to touch it. So every
    # track is compared with what it was on the board before the change (build/board_now.json, dumped from
    # the untouched board); one that changed its net is in the way of a new pad and goes.
    import json
    orig = json.load(open(os.path.join(HERE, "build", "board_now.json")))
    was = {}
    for x0, y0, x1, y1, w, l, n, lock in orig["tracks"]:
        was[(round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3), l)] = n
    for x, y, w, n in orig["vias"]:
        was[(round(x, 3), round(y, 3))] = n
    gone = {"supply": 0, "pad": 0, "renamed": 0}
    nets = {}
    kill = []
    for t in b.GetTracks():
        net = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            q = t.GetPosition()
            key = (round(mm(q.x) - bb.OX, 3), round(mm(q.y) - bb.OY, 3))
        else:
            q, e = t.GetStart(), t.GetEnd()
            key = (round(mm(q.x) - bb.OX, 3), round(mm(q.y) - bb.OY, 3), round(mm(e.x) - bb.OX, 3), round(mm(e.y) - bb.OY, 3),
                   0 if t.GetLayer() == pcbnew.F_Cu else 1)
        if key not in was:
            print("!! a track that was not on the old board:", key, net)
        elif was[key] != net:
            kill.append(t)
            gone["renamed"] += 1
            nets["%s->%s" % (was[key], net)] = nets.get("%s->%s" % (was[key], net), 0) + 1
            continue
        if net in SUPPLY:
            kill.append(t)
            gone["supply"] += 1
            continue
        if net == "+12V":
            ends = [key[:2]] if len(key) == 2 else [key[:2], key[2:4]]
            if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in ends for x0, x1, y0, y1 in OLD_12V_GONE):
                kill.append(t)
                gone["supply"] += 1
                continue
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            ax = bx_ = mm(p.x)
            ay = by_ = mm(p.y)
            half, lay = mm(t.GetWidth(pcbnew.F_Cu)) / 2.0, (0, 1)
        else:
            s, e = t.GetStart(), t.GetEnd()
            ax, ay, bx_, by_ = mm(s.x), mm(s.y), mm(e.x), mm(e.y)
            half, lay = mm(t.GetWidth()) / 2.0, ((0,) if t.GetLayer() == pcbnew.F_Cu else (1,))
        for pnet, play, box in pads:
            if pnet == net and net:
                continue
            if not set(lay) & set(play):
                continue
            if box[0] - 3 > max(ax, bx_) or box[1] + 3 < min(ax, bx_) or box[2] - 3 > max(ay, by_) or box[3] + 3 < min(ay, by_):
                continue
            if seg_box_dist(ax, ay, bx_, by_, box) < half + GAP:
                kill.append(t)
                gone["pad"] += 1
                nets[net] = nets.get(net, 0) + 1
                break
    for t in kill:
        b.Remove(t)
    pcbnew.SaveBoard(WORK, b)

    # pours: cut from the file text (the API cannot remove zones safely)
    text = open(WORK, encoding="utf-8").read()
    start, zones = 0, 0
    while True:
        i = text.find("\n\t(zone", start)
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
        if "(keepout" in text[i:j]:
            start = j
        else:
            text = text[:i] + text[j:]
            zones += 1
    open(WORK, "w", encoding="utf-8", newline="\n").write(text)
    import shutil
    shutil.copyfile(bb.DST.replace(".kicad_pcb", ".kicad_pro"), WORK.replace(".kicad_pcb", ".kicad_pro"))
    print("removed: %d supply tracks/vias, %d tracks/vias at new pads, %d that KiCad had re-netted, %d pours" % (gone["supply"], gone["pad"], gone["renamed"], zones))
    print("nets touched at pads:", ", ".join("%s x%d" % kv for kv in sorted(nets.items(), key=lambda kv: -kv[1])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
