"""Make the power tracks as wide as the board allows, step by step: every segment of the power nets is tried at
2.0 mm, then the ones that break a clearance rule fall back to the next width (1.6 ... 0.4), down to
what they had. Segments next to fine-pitch pins (motor drivers, USB-C, mux) keep their width. The ground pours are
taken out first (they would count as clearance errors against the wider copper) and put back by
finish_board_v3.py afterwards.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" widen_power_v3.py
"""
import json
import os
import subprocess
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
REPORT = os.path.join(bb.HERE, "drc_widen.json")
NETS = ("+12V", "+6V_SERVO", "/VBAT", "/VBAT_SW", "/VBUS", "+5V", "/BST_SW", "/SRV_LX", "/CHG_LX", "/L5_SW", "/CHG_VSYS")
STEPS = (2.0, 1.6, 1.2, 1.0, 0.8, 0.6, 0.5, 0.4)
CAP = {"+5V": 1.2}                 # the logic rail carries under 1 A
FINE = ("U5", "U6", "J1", "U3", "U8", "Q1", "U2")
BAD = ("clearance", "shorting_items", "copper_edge_clearance", "hole_clearance", "tracks_crossing", "solder_mask_bridge")


def strip_pours():
    text = open(bb.DST, encoding="utf-8").read()
    start, n = 0, 0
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
        blk = text[i:j]
        if ('(net_name "GND")' in blk or '(net "GND")' in blk) and "(keepout" not in blk:
            text = text[:i] + text[j:]
            n += 1
        else:
            start = j
    open(bb.DST, "w", encoding="utf-8").write(text)
    return n


def violations():
    subprocess.run([CLI, "pcb", "drc", "--severity-error", "--format", "json", "-o", REPORT, bb.DST], capture_output=True, text=True)
    r = json.load(open(REPORT, encoding="utf-8"))
    out = set()
    for x in r.get("violations", []):
        if x.get("type") in BAD:
            for it in x.get("items", []):
                out.add(it.get("uuid"))
    return out


def main():
    print("ground pours taken out:", strip_pours())
    b = pcbnew.LoadBoard(bb.DST)
    fine = [p.GetPosition() for f in b.GetFootprints() if f.GetReference() in FINE for p in f.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
    base_bad = violations()

    def near_fine(t):
        for q in (t.GetStart(), t.GetEnd()):
            for p in fine:
                if abs(q.x - p.x) < MM(1.6) and abs(q.y - p.y) < MM(1.6):
                    return True
        return False

    orig, cand = {}, []
    for t in b.GetTracks():
        if t.GetClass() != "PCB_VIA" and t.GetNetname() in NETS and not near_fine(t):
            orig[t.m_Uuid.AsString()] = t.GetWidth()
            cand.append(t.m_Uuid.AsString())
    level = {u: 0 for u in cand}                      # index into STEPS
    for rnd in range(len(STEPS) + 6):               # the extra rounds: a segment can be hit again after its neighbour shrank
        b = pcbnew.LoadBoard(bb.DST)
        changed = 0
        for t in b.GetTracks():
            u = t.m_Uuid.AsString()
            if u in level:
                cap = CAP.get(t.GetNetname(), 9.0)
                w = MM(min(STEPS[level[u]], cap)) if level[u] < len(STEPS) else orig[u]
                w = max(w, orig[u])
                if t.GetWidth() != w:
                    t.SetWidth(w)
                    changed += 1
        pcbnew.SaveBoard(bb.DST, b)
        bad = violations() - base_bad
        hit = [u for u in level if u in bad]
        print("round %d: %d segments changed, %d too wide" % (rnd, changed, len(hit)))
        if not hit:
            break
        for u in hit:
            level[u] += 1
    b = pcbnew.LoadBoard(bb.DST)
    summary = {}
    for t in b.GetTracks():
        if t.GetClass() != "PCB_VIA" and t.GetNetname() in NETS:
            k = (t.GetNetname(), round(mm(t.GetWidth()), 2))
            summary[k] = summary.get(k, 0.0) + mm(t.GetLength())
    for (n, w), L in sorted(summary.items()):
        print("  %-10s %.2f mm wide: %5.1f mm" % (n, w, L))


if __name__ == "__main__":
    main()
