"""Extra vias beside every via of the power nets (where both layers have that net's copper all round), so the
current changes layer through several barrels instead of one. Run after power_pours_v3.py with the zones filled
(kicad-cli pcb drc --refill-zones --save-board); vias DRC rejects are taken out again.

    "C:\Program Files\KiCad\10.0\bin\python.exe" power_vias_v3.py
"""
import json
import math
import os
import subprocess
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

MM, mm = pcbnew.FromMM, pcbnew.ToMM
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
NETS = ("+12V", "+6V_SERVO", "/VBAT", "/VBAT_SW", "/VBUS", "+5V")
REPORT = os.path.join(bb.HERE, "drc_vias.json")


def main():
    b = pcbnew.LoadBoard(bb.DST)
    fills = {}
    for z in b.Zones():
        if z.GetNetname() in NETS and not z.GetIsRuleArea():
            fills.setdefault((z.GetNetname(), z.GetLayer()), []).append(z.GetFilledPolysList(z.GetLayer()))

    def covered(net, x, y, r=0.75):
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            ok = any(all(ps.Contains(pcbnew.VECTOR2I(MM(150 + x + dx), MM(100 + y + dy))) for dx, dy in
                         ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r), (.7 * r, .7 * r), (-.7 * r, .7 * r), (.7 * r, -.7 * r), (-.7 * r, -.7 * r)))
                     for ps in fills.get((net, L), []))
            if not ok:
                return False
        return True

    vias = [v for v in b.GetTracks() if v.GetClass() == "PCB_VIA" and v.GetNetname() in NETS]
    taken = [(mm(v.GetPosition().x) - 150, mm(v.GetPosition().y) - 100) for v in b.GetTracks() if v.GetClass() == "PCB_VIA"]
    new = set()
    for v in vias:
        net = v.GetNetname()
        x0, y0 = mm(v.GetPosition().x) - 150, mm(v.GetPosition().y) - 100
        n = 0
        for k in range(8):
            a = math.radians(45 * k)
            x, y = x0 + 1.1 * math.cos(a), y0 + 1.1 * math.sin(a)
            if any(math.hypot(x - p, y - q) < 1.05 for p, q in taken):
                continue
            if covered(net, x, y):
                nv = pcbnew.PCB_VIA(b)
                nv.SetPosition(bb.P(x, y))
                nv.SetWidth(pcbnew.F_Cu, MM(0.6))
                nv.SetDrill(MM(0.3))
                nv.SetNet(v.GetNet())
                b.Add(nv)
                new.add(nv.m_Uuid.AsString())
                taken.append((x, y))
                n += 1
                if n >= 3:
                    break
    pcbnew.SaveBoard(bb.DST, b)
    subprocess.run([CLI, "pcb", "drc", "--severity-error", "--refill-zones", "--save-board", "--format", "json", "-o", REPORT, bb.DST], capture_output=True)
    r = json.load(open(REPORT, encoding="utf-8"))
    bad = {it.get("uuid") for x in r.get("violations", []) for it in x.get("items", [])} & new
    if bad:
        b = pcbnew.LoadBoard(bb.DST)
        for t in [t for t in b.GetTracks() if t.m_Uuid.AsString() in bad]:
            b.Remove(t)
        pcbnew.SaveBoard(bb.DST, b)
    print("power vias added: %d (%d dropped by DRC)" % (len(new) - len(bad), len(bad)))


if __name__ == "__main__":
    main()
