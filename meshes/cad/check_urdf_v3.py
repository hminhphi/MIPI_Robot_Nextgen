"""Check mipi_robot_v3.urdf against the leg geometry: forward kinematics (mimic joints applied) over the
hip range. Prints how far the 4-bar opens (shin end T vs upper-link end), where the wheel axle is
compared with the exact 4-bar, the L/R mirror symmetry, and the mass budget.

    python meshes/cad/check_urdf_v3.py
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
U = ET.parse(os.path.join(REPO, "mipi_robot_v3.urdf")).getroot()
PIN, LT, LR, LK, Q0 = (26.07, 28.67), 20.0, 74.5, 70.0, 0.359317


def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def T(R, t):
    m = np.eye(4)
    m[:3, :3] = R
    m[:3, 3] = t
    return m


J = {}
for j in U.findall("joint"):
    o = j.find("origin")
    xyz = [float(v) * 1000 for v in o.get("xyz").split()]
    rpy = [float(v) for v in o.get("rpy").split()]
    mim = j.find("mimic")
    J[j.get("name")] = dict(parent=j.find("parent").get("link"), child=j.find("child").get("link"), O=T(rpy_m(*rpy), xyz),
                           axis=np.array([float(v) for v in (j.find("axis").get("xyz").split() if j.find("axis") is not None else "0 0 1".split())]),
                           mimic=(mim.get("joint"), float(mim.get("multiplier"))) if mim is not None else None,
                           limit=j.find("limit"))
child_of = {v["child"]: k for k, v in J.items()}


def axis_rot(a, th):
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def fk(link, q):
    if link == "base_link":
        return np.eye(4)
    jn = child_of[link]
    j = J[jn]
    v = q.get(jn, 0.0)
    if j["mimic"]:
        v = q.get(j["mimic"][0], 0.0) * j["mimic"][1]
    return fk(j["parent"], q) @ j["O"] @ T(axis_rot(j["axis"], v), [0, 0, 0])


def pt(link, q, local):
    return (fk(link, q) @ np.array(list(local) + [1.0]))[:3]


def exact(qh):
    K = np.array([LK * math.cos(qh), -LK * math.sin(qh)])
    P = np.array(PIN)
    d = P - K
    D = np.linalg.norm(d)
    a = (LT ** 2 - LR ** 2 + D ** 2) / (2 * D)
    h = math.sqrt(max(LT ** 2 - a ** 2, 0))
    u = d / D
    best = None
    for s in (1, -1):
        Tp = K + a * u + s * h * np.array([u[1], -u[0]])
        W = K + LK * (K - Tp) / LT
        if best is None or W[1] < best[1][1]:
            best = (Tp, W)
    return best


worst_gap = worst_w = worst_mirror = 0.0
for k in range(21):
    lim = J["hip_lower_R"]["limit"]
    lo, hi = float(lim.get("lower")), float(lim.get("upper"))
    th = lo + (hi - lo) * k / 20.0
    q = {"hip_lower_R": th, "hip_lower_L": -th}
    for side in ("R", "L"):
        t_shin = pt("leg_coupler_" + side, q, (-LT, 0, 0))           # the shin's T pin, 20 mm behind the knee
        t_link = pt("leg_upper_" + side, q, (LR, 0, 0))              # the far end of the upper link
        worst_gap = max(worst_gap, math.hypot(t_shin[0] - t_link[0], t_shin[2] - t_link[2]))
        w = pt("wheel_" + side, q, (0, 0, 0))
        Tex, Wex = exact(Q0 + th)
        worst_w = max(worst_w, math.hypot(w[0] - Wex[0], w[2] - Wex[1]))
    wr, wl = pt("wheel_R", q, (0, 0, 0)), pt("wheel_L", q, (0, 0, 0))
    worst_mirror = max(worst_mirror, float(np.linalg.norm(wr - wl * np.array([1, -1, 1]))))
w0 = pt("wheel_R", {}, (0, 0, 0))
print("zero pose: wheel R axle at (%.2f, %.2f, %.2f) mm, exact 4-bar (%.2f, -, %.2f)" % (w0[0], w0[1], w0[2], *exact(Q0)[1]))
_lim = J["hip_lower_R"]["limit"]
print("hip_lower_R limits %s .. %s -> wheel axle %.1f .. %.1f mm below the hip axis" % (_lim.get("lower"), _lim.get("upper"),
      -pt("wheel_R", {"hip_lower_R": float(_lim.get("lower"))}, (0, 0, 0))[2], -pt("wheel_R", {"hip_lower_R": float(_lim.get("upper"))}, (0, 0, 0))[2]))
print("over the hip range: 4-bar opens by at most %.2f mm, wheel axle off the exact 4-bar by at most %.2f mm, L vs mirrored R %.3f mm"
      % (worst_gap, worst_w, worst_mirror))
tot = 0.0
for l in U.findall("link"):
    m = float(l.find("inertial/mass").get("value"))
    tot += m
    print("  %-15s %7.1f g" % (l.get("name"), m * 1000))
print("  total           %7.1f g" % (tot * 1000))
# wheel height under the hip at the zero pose: ground contact
print("ground under the hip axis at the zero pose: %.1f mm (tyre radius 32.5)" % (-(w0[2] - 32.5)))
