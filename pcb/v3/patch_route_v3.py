"""Close the few connections the autorouter leaves open (it gives up on them however often it is run).
A small two-layer grid router: reads the unconnected items from a DRC report, searches a path on a
0.1 mm grid that keeps the board clearance to every other net, and adds the tracks / vias.
Ground is skipped: the pours added by finish_board_v3.py take care of it.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" patch_route_v3.py
"""
import heapq
import json
import math
import os
import re
import subprocess
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
REPORT = os.path.join(bb.HERE, "drc_patch.json")
G = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1       # grid
CLEAR = 0.15            # board clearance
MARGIN = float(sys.argv[3]) if len(sys.argv) > 3 else 0.06   # on top of it, for the grid
WIDTH = {"GND": 0.25, "+3.3V": 0.25, "+5V": 0.4, "/SPK_P": 0.4, "/SPK_N": 0.4, "+12V": float(os.environ.get("PATCH_W12", "0.4")), "+6V_SERVO": float(os.environ.get("PATCH_W6", "0.4"))}
VIA_D, VIA_DRILL = 0.5, 0.3
VIA_COST = 30.0
WINDOW = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0


def drc():
    subprocess.run([CLI, "pcb", "drc", "--severity-all", "--format", "json", "-o", REPORT, bb.DST], capture_output=True, text=True)
    return json.load(open(REPORT, encoding="utf-8"))


def item_layers(desc):
    if "PTH pad" in desc or desc.startswith("Via"):
        return (0, 1)
    return (1,) if "B.Cu" in desc else (0,)


def islands(b, net):
    """Same-net copper grouped into connected islands: list of lists of (layers, kind, geometry, exact point)."""
    items = []
    for t in b.GetTracks():
        if t.GetNetname() != net:
            continue
        if t.GetClass() == "PCB_VIA":
            q = t.GetPosition()
            items.append((t, (0, 1), [(mm(q.x) - bb.OX, mm(q.y) - bb.OY)]))
        else:
            s, e = t.GetStart(), t.GetEnd()
            ax, ay, ex, ey = mm(s.x) - bb.OX, mm(s.y) - bb.OY, mm(e.x) - bb.OX, mm(e.y) - bb.OY
            n = max(1, int(math.hypot(ex - ax, ey - ay) / (G / 2.0)))
            items.append((t, (0,) if t.GetLayer() == pcbnew.F_Cu else (1,), [(ax + (ex - ax) * k / n, ay + (ey - ay) * k / n) for k in range(n + 1)]))
    for f in b.GetFootprints():
        for pad in f.Pads():
            if pad.GetNetname() == net:
                q = pad.GetPosition()
                lay = (0, 1) if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH else tuple(k for k, L in ((0, pcbnew.F_Cu), (1, pcbnew.B_Cu)) if pad.IsOnLayer(L))
                items.append((pad, lay, [(mm(q.x) - bb.OX, mm(q.y) - bb.OY)]))
    parent = list(range(len(items)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, (oi, li, pi) in enumerate(items):
        ends = [pi[0], pi[-1]]
        for j, (oj, lj, pj) in enumerate(items):
            if i == j or not set(li) & set(lj):
                continue
            for e in ends:
                if oj.HitTest(pcbnew.VECTOR2I(MM(bb.OX + e[0]), MM(bb.OY + e[1]))):
                    parent[find(i)] = find(j)
                    break
    groups = {}
    for i, it in enumerate(items):
        groups.setdefault(find(i), []).append((it[1], it[2]))
    return list(groups.values())


def route(b, net, a, la, c, lc):
    """a, c: (bx, by) end points; la, lc: layers they may be left / entered on. Returns list of (layer, [(x, y), ...])."""
    w = WIDTH.get(net, 0.16)
    x0, x1 = min(a[0], c[0]) - WINDOW, max(a[0], c[0]) + WINDOW
    y0, y1 = min(a[1], c[1]) - WINDOW, max(a[1], c[1]) + WINDOW
    nx, ny = int((x1 - x0) / G) + 1, int((y1 - y0) / G) + 1
    blocked = [bytearray(nx * ny), bytearray(nx * ny)]       # for a track centre line
    noviac = bytearray(nx * ny)                              # for a via centre
    r_t = w / 2.0 + CLEAR + MARGIN
    r_v = VIA_D / 2.0 + CLEAR + MARGIN

    def paint(grid, shape, r):
        kind = shape[0]
        if kind == "seg":
            _, ax, ay, bx_, by_, hw = shape
            lo_x, hi_x, lo_y, hi_y = min(ax, bx_) - hw - r, max(ax, bx_) + hw + r, min(ay, by_) - hw - r, max(ay, by_) + hw + r
        else:
            _, lo_x, hi_x, lo_y, hi_y = shape
            lo_x, hi_x, lo_y, hi_y = lo_x - r, hi_x + r, lo_y - r, hi_y + r
        i0, i1 = max(0, int(math.floor((lo_x - x0) / G))), min(nx - 1, int(math.ceil((hi_x - x0) / G)))
        j0, j1 = max(0, int(math.floor((lo_y - y0) / G))), min(ny - 1, int(math.ceil((hi_y - y0) / G)))
        for j in range(j0, j1 + 1):
            py = y0 + j * G
            for i in range(i0, i1 + 1):
                px = x0 + i * G
                if kind == "seg":
                    dx, dy = bx_ - ax, by_ - ay
                    L2 = dx * dx + dy * dy
                    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
                    if math.hypot(px - ax - t * dx, py - ay - t * dy) > hw + r:
                        continue
                grid[j * nx + i] = 1

    shapes = []          # (layers, shape)
    for t in b.GetTracks():
        if t.GetNetname() == net:
            continue
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            px, py, rr = mm(p.x) - bb.OX, mm(p.y) - bb.OY, mm(t.GetWidth(pcbnew.F_Cu)) / 2.0
            shapes.append(((0, 1), ("seg", px, py, px, py, rr)))
        else:
            s, e = t.GetStart(), t.GetEnd()
            shapes.append(((0,) if t.GetLayer() == pcbnew.F_Cu else (1,),
                           ("seg", mm(s.x) - bb.OX, mm(s.y) - bb.OY, mm(e.x) - bb.OX, mm(e.y) - bb.OY, mm(t.GetWidth()) / 2.0)))
    for f in b.GetFootprints():
        for pad in f.Pads():
            if pad.GetNetname() == net and net:
                continue
            box = pad.GetBoundingBox()
            sh = ("box", mm(box.GetLeft()) - bb.OX, mm(box.GetRight()) - bb.OX, mm(box.GetTop()) - bb.OY, mm(box.GetBottom()) - bb.OY)
            lay = tuple(k for k, L in ((0, pcbnew.F_Cu), (1, pcbnew.B_Cu)) if pad.IsOnLayer(L))
            if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                lay = (0, 1)
            shapes.append((lay, sh))
    kx0, kx1, ky0, ky1 = bb.ANTENNA_KEEPOUT
    shapes.append(((0, 1), ("box", kx0 - 1.0, kx1, ky0, ky1)))
    for lay, sh in shapes:
        for k in lay:
            paint(blocked[k], sh, r_t)
        paint(noviac, sh, r_v)
    # the board edge
    for j in range(ny):
        for i in range(nx):
            px, py = x0 + i * G, y0 + j * G
            if not bb.inside_outline((px - 0.45, px + 0.45, py - 0.45, py + 0.45), 0.0):
                blocked[0][j * nx + i] = blocked[1][j * nx + i] = 1
                noviac[j * nx + i] = 1

    def cell(p):
        return int(round((p[0] - x0) / G)), int(round((p[1] - y0) / G))

    isl = islands(b, net)

    def near(group):
        return min(math.hypot(q[0] - a[0], q[1] - a[1]) for _, pts in group for q in pts)

    isl.sort(key=near)
    src, exact = {}, {}
    for n_, group in enumerate(isl):
        for lay, pts in group:
            for q in pts:
                if not (x0 <= q[0] <= x1 and y0 <= q[1] <= y1):
                    continue
                ci, cj = cell(q)
                if not (0 <= ci < nx and 0 <= cj < ny):
                    continue
                for k in lay:
                    blocked[k][cj * nx + ci] = 0                    # copper of this net: always enterable
                    key = (ci, cj, k)
                    if n_ == 0:
                        src[key] = q
                    elif key not in src:
                        exact[key] = q
    print('     islands %d (sizes %s), source cells %d, target cells %d' % (len(isl), [len(g) for g in isl][:8], len(src), len(exact)))
    if not src or not exact:
        return None
    dist = {}
    prev = {}
    heap = []
    for key in src:
        dist[key] = 0.0
        heapq.heappush(heap, (0.0,) + key)
    goal = None
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    while heap:
        d, i, j, k = heapq.heappop(heap)
        if d > dist.get((i, j, k), 1e18):
            continue
        if (i, j, k) in exact:
            goal = (i, j, k)
            break
        for di, dj, cst in moves:
            a2, b2 = i + di, j + dj
            if not (0 <= a2 < nx and 0 <= b2 < ny) or blocked[k][b2 * nx + a2]:
                continue
            if di and dj and (blocked[k][j * nx + a2] or blocked[k][b2 * nx + i]):
                continue
            nd = d + cst
            if nd < dist.get((a2, b2, k), 1e18):
                dist[(a2, b2, k)] = nd
                prev[(a2, b2, k)] = (i, j, k)
                heapq.heappush(heap, (nd, a2, b2, k))
        k2 = 1 - k
        if not noviac[j * nx + i] and not blocked[k2][j * nx + i]:
            nd = d + VIA_COST
            if nd < dist.get((i, j, k2), 1e18):
                dist[(i, j, k2)] = nd
                prev[(i, j, k2)] = (i, j, k)
                heapq.heappush(heap, (nd, i, j, k2))
    if goal is None:
        xs = [x0 + k_[0] * G for k_ in dist]; ys = [y0 + k_[1] * G for k_ in dist]
        print('     reached %d cells (bx %.1f..%.1f, by %.1f..%.1f; back layer %d), none of them a target' % (
            len(dist), min(xs), max(xs), min(ys), max(ys), sum(1 for k_ in dist if k_[2] == 1)))
        return None
    path = [goal]
    while path[-1] in prev:
        path.append(prev[path[-1]])
    path.reverse()
    runs, vias = [], []
    cur = [path[0]]
    for q in path[1:]:
        if q[2] != cur[-1][2]:
            runs.append(cur)
            vias.append((x0 + q[0] * G, y0 + q[1] * G))
            cur = [q]
        else:
            cur.append(q)
    runs.append(cur)
    out = []
    for n, run in enumerate(runs):
        pts = [(x0 + i * G, y0 + j * G) for i, j, _ in run]
        if n == 0:
            pts = [src[path[0]]] + pts
        if n == len(runs) - 1:
            pts = pts + [exact[goal]]
        keep = [pts[0]]
        for p_, q_, r_ in zip(pts, pts[1:], pts[2:]):         # drop points on a straight run
            if abs((q_[0] - p_[0]) * (r_[1] - q_[1]) - (q_[1] - p_[1]) * (r_[0] - q_[0])) > 1e-9:
                keep.append(q_)
        keep.append(pts[-1])
        out.append((run[0][2], keep))
    return out, vias, w


def main():
    rep = drc()
    todo = []
    for x in rep.get("unconnected_items", []):
        its = x["items"]
        d0 = its[0]["description"]
        net = d0[d0.find("[") + 1:d0.find("]")]
        if (net == "GND" and not os.environ.get("PATCH_GND")) or "Zone" in d0:      # PATCH_GND=1: also close ground gaps the pours leave
            continue
        ends = [((it["pos"]["x"] - bb.OX, it["pos"]["y"] - bb.OY), item_layers(it["description"])) for it in its[:2]]
        todo.append((net, ends))
    # PATCH_PAIR="net;x0,y0,layer;x1,y1,layer" (layer 0 = top, 1 = bottom): one more connection, given by hand -
    # for a gap DRC only reports as "zone to zone", which carries no usable position
    if os.environ.get("PATCH_PAIR"):
        net, e0, e1 = os.environ["PATCH_PAIR"].split(";")
        ends = []
        for e in (e0, e1):
            x, y, l = e.split(",")
            ends.append(((float(x), float(y)), (int(l),)))
        todo.append((net, ends))
    print("%d open connections to close by hand: %s" % (len(todo), [t[0] for t in todo]))
    done = 0
    for net, ((a, la), (c, lc)) in todo:
        if os.environ.get('PATCH_SWAP'):
            a, la, c, lc = c, lc, a, la
        b = pcbnew.LoadBoard(bb.DST)
        res = route(b, net, a, la, c, lc)
        if res is None:
            print("  %-8s (%.2f, %.2f) -> (%.2f, %.2f): NO PATH" % (net, a[0], a[1], c[0], c[1]))
            continue
        runs, vias, w = res
        ni = b.FindNet(net)
        length = 0.0
        for layer, pts in runs:
            for p_, q_ in zip(pts, pts[1:]):
                if math.hypot(q_[0] - p_[0], q_[1] - p_[1]) < 1e-6:
                    continue
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(bb.P(*p_))
                t.SetEnd(bb.P(*q_))
                t.SetWidth(MM(w))
                t.SetLayer(pcbnew.F_Cu if layer == 0 else pcbnew.B_Cu)
                t.SetNet(ni)
                b.Add(t)
                length += math.hypot(q_[0] - p_[0], q_[1] - p_[1])
        for vx, vy in vias:
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(bb.P(vx, vy))
            v.SetWidth(pcbnew.F_Cu, MM(VIA_D))
            v.SetDrill(MM(VIA_DRILL))
            v.SetNet(ni)
            b.Add(v)
        pcbnew.SaveBoard(bb.DST, b)
        done += 1
        print("  %-8s (%.2f, %.2f) -> (%.2f, %.2f): %.1f mm, %d vias" % (net, a[0], a[1], c[0], c[1], length, len(vias)))
    rep = drc()
    left = {}
    for x in rep.get("unconnected_items", []):
        d0 = x["items"][0]["description"]
        n = d0[d0.find("[") + 1:d0.find("]")]
        left[n] = left.get(n, 0) + 1
    new_err = [x for x in rep.get("violations", []) if x.get("type") in ("clearance", "shorting_items", "tracks_crossing", "hole_clearance", "copper_edge_clearance")
               and not all(re.search(r"of (U5|U6|J1)\b", i.get("description", "")) for i in x.get("items", []))]
    print("closed %d of %d; still unconnected: %s; clearance-type errors outside the fine-pitch footprints: %d" % (done, len(todo), left, len(new_err)))
    for x in new_err[:8]:
        print("    %s | %s" % (x.get("description", "")[:70], " ; ".join(i.get("description", "")[:50] for i in x.get("items", []))))


if __name__ == "__main__":
    main()
