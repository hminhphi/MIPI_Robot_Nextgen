"""2S power change, step 3: a few short tracks drawn by hand and locked before the autorouter gets the board.
Run with KiCad's python:

    "C:\Program Files\KiCad\10.0\bin\python.exe" trunks_2s_v3.py [work board] [output board]

They are the supply pins of the two converter ICs and the boost's bootstrap pin: left to itself the router
runs a neighbour's track past the end of such a pin and then cannot reach it any more.

An old track of another net that is in the way of a trunk is removed (the router lays it again).
Coordinates are board (bx, by) in mm, see build_board_v3.py.
"""
import math
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
WORK = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "build", "work_2s.kicad_pcb")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "build", "work_2s_t.kicad_pcb")
F, B = 0, 1
# net -> [(layer, width, [(bx, by), ...])]
TRUNKS = {
    "/VBAT_SW": [
        (B, 0.3, [(10.5, -4.7), (10.0, -5.2), (10.0, -7.3), (10.6, -7.9)]),      # logic buck: C48 -> C49, between R41's pads
        (B, 0.4, [(10.77, -8.0), (11.6, -7.56), (12.8, -7.56)]),                 # C49 -> VIN pin 7 of U16
        (B, 0.16, [(2.25, 28.85), (2.78, 28.85), (2.78, 29.7), (2.0, 30.5), (1.5, 30.57)]),      # boost: VIN pin 9 -> C23
    ],
    "/BST_BOOT": [(B, 0.16, [(2.25, 28.35), (3.12, 28.35), (3.12, 31.1)])],      # boost: BOOT pin 8 -> C25
}
VIAS = {}
VIA_D, VIA_DRILL = 0.8, 0.4
GAP = 0.2


def seg_dist(p, q, a, c):
    """Smallest distance between segments p-q and a-c (sampled)."""
    best = 1e9
    n = max(1, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.1))
    dx, dy = c[0] - a[0], c[1] - a[1]
    L2 = dx * dx + dy * dy
    for k in range(n + 1):
        x, y = p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
        best = min(best, math.hypot(x - a[0] - t * dx, y - a[1] - t * dy))
    return best


def main():
    b = pcbnew.LoadBoard(WORK)
    shapes = []                # (net, layers, a, c, half width)
    for net, items in TRUNKS.items():
        for layer, w, pts in items:
            for a, c in zip(pts, pts[1:]):
                shapes.append((net, (layer,), a, c, w / 2.0))
    for net, vs in VIAS.items():
        for v in vs:
            shapes.append((net, (F, B), v, v, VIA_D / 2.0))
    kill, hit = [], {}
    for t in b.GetTracks():
        net = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            q = t.GetPosition()
            p0 = p1 = (mm(q.x) - bb.OX, mm(q.y) - bb.OY)
            half, lay = mm(t.GetWidth(pcbnew.F_Cu)) / 2.0, (F, B)
        else:
            s, e = t.GetStart(), t.GetEnd()
            p0, p1 = (mm(s.x) - bb.OX, mm(s.y) - bb.OY), (mm(e.x) - bb.OX, mm(e.y) - bb.OY)
            half, lay = mm(t.GetWidth()) / 2.0, ((F,) if t.GetLayer() == pcbnew.F_Cu else (B,))
        for snet, slay, a, c, sh in shapes:
            if snet == net or not set(lay) & set(slay):
                continue
            if seg_dist(p0, p1, a, c) < half + sh + GAP:
                kill.append(t)
                hit[net] = hit.get(net, 0) + 1
                break
    for t in kill:
        b.Remove(t)
    # pads of other nets a trunk would touch: a mistake in the table above, report it
    bad = 0
    for f in b.GetFootprints():
        if f.GetReference().startswith("MB"):
            continue
        for q in f.Pads():
            r = q.GetBoundingBox()
            box = (mm(r.GetLeft()) - bb.OX, mm(r.GetRight()) - bb.OX, mm(r.GetTop()) - bb.OY, mm(r.GetBottom()) - bb.OY)
            th = q.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
            lay = (F, B) if th else tuple(k for k, L in ((F, pcbnew.F_Cu), (B, pcbnew.B_Cu)) if q.IsOnLayer(L))
            for snet, slay, a, c, sh in shapes:
                if snet == q.GetNetname() or not set(lay) & set(slay):
                    continue
                cx, cy = (box[0] + box[1]) / 2.0, (box[2] + box[3]) / 2.0
                hx, hy = (box[1] - box[0]) / 2.0, (box[3] - box[2]) / 2.0
                n = max(1, int(math.hypot(c[0] - a[0], c[1] - a[1]) / 0.1))
                d = min(math.hypot(max(abs(a[0] + (c[0] - a[0]) * k / n - cx) - hx, 0.0),
                                   max(abs(a[1] + (c[1] - a[1]) * k / n - cy) - hy, 0.0)) for k in range(n + 1))
                if d < sh + 0.16:
                    print("!! %s trunk (%s -> %s) is %.2f mm from pad %s.%s [%s]" % (snet, a, c, d - sh, f.GetReference(), q.GetNumber(), q.GetNetname()))
                    bad += 1
    made = 0
    for net, items in TRUNKS.items():
        ni = b.FindNet(net)
        for layer, w, pts in items:
            for a, c in zip(pts, pts[1:]):
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(bb.P(*a))
                t.SetEnd(bb.P(*c))
                t.SetWidth(MM(w))
                t.SetLayer(pcbnew.F_Cu if layer == F else pcbnew.B_Cu)
                t.SetNet(ni)
                t.SetLocked(True)
                b.Add(t)
                made += 1
        for x, y in VIAS.get(net, []):
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(bb.P(x, y))
            v.SetWidth(pcbnew.F_Cu, MM(VIA_D))
            v.SetDrill(MM(VIA_DRILL))
            v.SetNet(ni)
            v.SetLocked(True)
            b.Add(v)
    pcbnew.SaveBoard(OUT, b)
    import shutil
    shutil.copyfile(WORK.replace(".kicad_pcb", ".kicad_pro"), OUT.replace(".kicad_pcb", ".kicad_pro"))
    print("trunks: %d locked segments, %d vias; old tracks removed from their way: %s; %d pad conflicts" % (
        made, sum(len(v) for v in VIAS.values()), hit or "none", bad))
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
