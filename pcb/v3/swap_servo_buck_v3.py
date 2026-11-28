"""Routed v3 board: the servo buck becomes the SY8205 module (30.5 x 20, set to 6 V) and the logic buck CN1
moves into the old servo-buck place to make room. The tracks of the three rails they touch (+12V, +5V,
+6V_SERVO) are taken up so that they can be routed again (Freerouting with every other track locked,
then patch_route_v3.py, finish_board_v3.py and silk_v3.py).

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" swap_servo_buck_v3.py
"""
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_board_v3 as bb

mm = pcbnew.ToMM
RAILS = ("+12V", "+5V", "+5V_SERVO", "+6V_SERVO")


def main():
    b = pcbnew.LoadBoard(bb.DST)
    fps = {f.GetReference(): f for f in b.GetFootprints()}

    def net(name):
        n = b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(b, name)
            b.Add(n)
        return n

    old = fps["CN2"]
    path = old.GetPath()
    b.Remove(old)
    lib, name, value, pads = bb.NEW["CN2"]
    fp = pcbnew.FootprintLoad(os.path.join(bb.HERE, lib + ".pretty"), name)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    fp.SetReference("CN2")
    fp.SetValue(value)
    fp.SetPath(path)
    for pad in fp.Pads():
        if pad.GetNumber() in pads:
            pad.SetNet(net(pads[pad.GetNumber()]))
    b.Add(fp)
    fps["CN2"] = fp
    for spec in ("J6.2", "J7.2"):
        ref, num = spec.split(".")
        for pad in fps[ref].Pads():
            if pad.GetNumber() == num:
                pad.SetNet(net("+6V_SERVO"))
    # both modules under the board, centred as in build_board_v3.BOTTOM
    for ref in ("CN2", "CN1"):
        f = fps[ref]
        if f.GetLayer() == pcbnew.F_Cu:
            f.Flip(f.GetPosition(), False)
        bx, by, a = bb.BOTTOM[ref]
        f.SetOrientationDegrees(a)
        f.SetPosition(bb.P(0, 0))
        xs = [mm(q.GetPosition().x) - bb.OX for q in f.Pads()]
        ys = [mm(q.GetPosition().y) - bb.OY for q in f.Pads()]
        f.SetPosition(bb.P(bx - (min(xs) + max(xs)) / 2.0, by - (min(ys) + max(ys)) / 2.0))
        print("%s: %s" % (ref, " ".join("%s[%s](%.2f,%.2f)" % (q.GetNumber(), q.GetNetname(), mm(q.GetPosition().x) - bb.OX,
                                                                mm(q.GetPosition().y) - bb.OY) for q in f.Pads())))
    # take up the rails that change
    gone = [t for t in b.GetTracks() if t.GetNetname() in RAILS]
    for t in gone:
        b.Remove(t)
    print("removed %d tracks/vias of %s" % (len(gone), ", ".join(RAILS)))
    pcbnew.SaveBoard(bb.DST, b)
    bb.write_project_rules()


if __name__ == "__main__":
    main()
