"""MIPI robot v3: link meshes + URDF (mipi_robot_v3.urdf at the repo root).

Run inside FreeCAD with the robot document open and the v3 body built (v3_stage: App._mipi_v3):
    exec(open(r".../meshes/cad/build_urdf_v3.py").read())

Same links, joints and frame conventions as the old mipi_robot.urdf:
  base frame  origin on the hip axis mid-body, +X toward the knees (the robot's FRONT is -X), +Y toward
              the R leg, +Z up; the hip angle q is measured so that the knee is at 70*(cos q, -sin q)
  leg_lower_x thigh (servo-driven)    joint hip_lower_x  (servo)
  leg_coupler_x shin (carries the wheel) joint inner_x (mimic of the hip: the 4-bar, linearised)
  leg_upper_x upper link (rocker)     joint pin_x        (mimic of the hip)
  wheel_x     motor + hub + tyre      joint wheel_x_joint (continuous)
  imu_link    MPU6050 on the GY-521 module
The zero pose is the old one: hip angle Q0 = 0.359317 rad. Each mesh is written in its own link frame
(millimetres, scale 0.001 in the URDF), so every <visual> origin is zero.

Masses: printed parts from the slicer (Anycubic Slicer Next, Kobra X 0.4, PETG, 0.20 mm, 4 walls, 20 %
grid infill, no supports - meshes/cad/slice_mass.py); battery 160 g and servos 42.5 g given by the user;
the rest are estimates (see HARDWARE). Each part's mass is spread uniformly over its solid model for the
centre of mass and the inertia.
"""
import json
import math
import os

import FreeCAD as App
import MeshPart
import Part

V = App.Vector
REPO = r"C:\Users\admin\Documents\VKU\DATN\MIPI_Robot_Nextgen"
OUT = os.path.join(REPO, "meshes", "urdf_v3")
URDF = os.path.join(REPO, "mipi_robot_v3.urdf")
os.makedirs(OUT, exist_ok=True)

PRINTED = {   # grams, from the slicer
    "Shell_Center": 63.03, "SidePlate_L": 15.31, "SidePlate_R": 16.16, "Lid": 14.69, "Deck": 6.9, "Visor": 3.52,
    "Rear_Inlay": 2.8, "HipRing_L": 0.28, "HipRing_R": 0.28, "Switch_Cap": 0.12,
    "Thigh": 9.89, "Shin": 8.93, "UpperLink": 4.55,
    "WheelHub": 13.23, "WheelTire": 13.16}     # the tyre with the user's TPU 95A preset, everything else PETG
HARDWARE = {  # grams
    "Battery": 160.0,          # user
    "Servo": 42.5,             # user, each (horn included)
    "PCB": 35.0,               # estimate: bare board ~11 g, ESP32 module, connectors, the two buck modules, IMU + mic modules
    "Display": 10.0,           # estimate: 1.77" TFT module
    "Speaker": 7.0,            # estimate: N3 35 x 16 x 5
    "Fasteners": 15.0,         # estimate: screws, heat-set inserts, wiring inside the body (spread over the printed body)
    "Encoder": 2.0,            # estimate: AS5600 board on each shin
    # wheel motor: 2208 90KV gimbal motor, 39 g (user). Split (estimate): the stator, base and leads stay on the
    # shin; the bell with its magnets turns with the wheel.
    "MotorStator": 22.0,
    "MotorRotor": 17.0,
    "WheelSmall": 2.0,         # estimate: encoder magnet + hub screws
}
# 2208 90KV on the 3S pack (11.1 V nominal): no-load speed ~ 90 rpm/V x 11.1 V = 999 rpm = 105 rad/s;
# Kt ~ 60 / (2 pi 90) = 0.106 N.m/A, phase-to-phase resistance 12.5 .. 16.4 ohm (forum measurements), so about
# 0.8 A and ~0.08 N.m at stall with the full 12 V across the winding. Estimates - measure the winding to refine.
WHEEL_EFFORT, WHEEL_VEL = 0.08, 100.0
MOTOR_ROTOR = (14.5, 11.0, -6.0, 4.5)      # bell outer / inner radius, local Y span in the wheel frame (29 mm motor)
MOTOR_STATOR = (11.0, -9.5, -1.0)          # stator radius, local Y span
Q0 = 0.359317
# working range (user, 2026-11-28): wheel axle 40 .. 120 mm below the hip axis -> hip angle from leg_fourbar.py
import importlib.util as _ilu
_spec = _ilu.spec_from_file_location("leg_fourbar", os.path.join(REPO, "meshes", "cad", "leg_fourbar.py"))
fb = _ilu.module_from_spec(_spec)
_spec.loader.exec_module(fb)
HIP_LIMIT = (fb.Q_RANGE[0] - Q0, fb.Q_RANGE[1] - Q0)      # R leg, about Q0 (the L leg is mirrored)
# NEEBRC NB-H015: 23.4 kgf.cm = 2.295 N.m; 0.18 s/60 deg at 6.0 V = 5.82 rad/s (0.15 s/60 deg at 7.4 V = 6.98 rad/s)
HIP_EFFORT, HIP_VEL = 2.295, 5.82
# the mimic joints move up to 2.5x (inner) and 1.0x (pin) as fast as the hip over the range: velocity limits 15 / 6.5 rad/s
Y_THIGH, Y_SHIN, Y_UPPER = 49.25, 63.25, 58.25     # plate faces of the links (base Y, R side)
WHEEL_DY = 9.55                # wheel mid-plane beyond the shin face (tyre 65.3 .. 80.3)
TIRE_R, TIRE_W = 32.5, 15.0
IMU_POS = (26.7, 2.2, 36.9)    # GY-521 centre on its socket (chip about 1 mm above the module board)
DEFL = 0.05

doc = App.getDocument("MIPIRobot")
body = doc.getObject("Body")
M = App.Matrix(-1, 0, 0, 0, 0, 0, 1, -47, 0, 1, 0, 0, 0, 0, 0, 1)
to_base = App.Placement(M).multiply(body.getGlobalPlacement().inverse())
sh = App._mipi_v3
ns = App._mipi_v3_ns
lg = {"__name__": "legs_v3"}
exec(compile(open(os.path.join(REPO, "meshes", "cad", "build_legs_v3.py"), encoding="utf-8").read(), "build_legs_v3.py", "exec"), lg)
legs = lg["build_leg_shapes"]()
log = []


def base_shape(label):
    for o in doc.Objects:
        if o.Label == label and hasattr(o, "Shape") and not o.Shape.isNull():
            s = o.Shape.copy()
            s.Placement = to_base.multiply(o.getGlobalPlacement())
            return s
    raise KeyError(label)


# ------------------------------ kinematics (the 4-bar of build_legs_v3) -----------------------
def roty(a):
    return App.Rotation(V(0, 1, 0), math.degrees(a))


def ang(dx, dz):
    """Rotation about +Y that turns +X into (dx, 0, dz)."""
    return math.atan2(-dz, dx)


def leg_points(q):
    K = (70.0 * math.cos(q), -70.0 * math.sin(q))
    T = lg["solve_T"](K)
    W = (K[0] + 70.0 * (K[0] - T[0]) / 20.0, K[1] + 70.0 * (K[1] - T[1]) / 20.0)
    return K, T, W


def frames_R(q):
    K, T, W = leg_points(q)
    P = lg["PIN"]
    f = {"leg_lower": App.Placement(V(0, Y_THIGH, 0), roty(q)),
         "leg_coupler": App.Placement(V(K[0], Y_SHIN, K[1]), roty(ang(W[0] - K[0], W[1] - K[1]))),
         "leg_upper": App.Placement(V(P[0], Y_UPPER, P[1]), roty(ang(T[0] - P[0], T[1] - P[1])))}
    f["wheel"] = f["leg_coupler"].multiply(App.Placement(V(70.0, WHEEL_DY, 0), App.Rotation()))
    return f


MY = App.Matrix(1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
MZ = App.Matrix(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1)


def frames(q, side):
    f = frames_R(q)
    if side == "R":
        return f
    return {k: App.Placement(MY.multiply(p.toMatrix()).multiply(MZ)) for k, p in f.items()}


def joint_values(q):
    """URDF joint values of the R leg for hip angle q (the L leg: all three negated)."""
    f0, f = frames_R(Q0), frames_R(q)
    rel = lambda fr, a, b: ang(*(lambda v: (v.x, v.z))(fr[a].Rotation.inverted().multiply(fr[b].Rotation).multVec(V(1, 0, 0))))
    hip = q - Q0
    inner = rel(f, "leg_lower", "leg_coupler") - rel(f0, "leg_lower", "leg_coupler")
    pin = ang(*(lambda v: (v.x, v.z))(f["leg_upper"].Rotation.multVec(V(1, 0, 0)))) - ang(*(lambda v: (v.x, v.z))(f0["leg_upper"].Rotation.multVec(V(1, 0, 0))))
    return hip, inner, pin


qs = [Q0 + HIP_LIMIT[0] + (HIP_LIMIT[1] - HIP_LIMIT[0]) * k / 200.0 for k in range(201)]
vals = [joint_values(q) for q in qs]
h = 1e-4
k_in = (joint_values(Q0 + h)[1] - joint_values(Q0 - h)[1]) / (2 * h)
k_pin = (joint_values(Q0 + h)[2] - joint_values(Q0 - h)[2]) / (2 * h)
# slope through zero (the zero pose stays exact) that keeps the worst error over the hip range smallest
k_in = fb.minimax_slope([v[0] for v in vals], [v[1] for v in vals])[0]
k_pin = fb.minimax_slope([v[0] for v in vals], [v[2] for v in vals])[0]
# exact angles (closed form in leg_fourbar.py) and 5th-order fits through zero, for controllers / sim plugins
poly_in = fb.polyfit([v[0] for v in vals], [v[1] for v in vals], 5, True)
poly_pin = fb.polyfit([v[0] for v in vals], [v[2] for v in vals], 5, True)
assert max(abs(a - b) for a, b in zip((v[1] for v in vals), (fb.joints(q)[1] for q in qs))) < 1e-6, "4-bar mismatch with leg_fourbar.py"
err_in = max(abs(v[1] - k_in * v[0]) for v in vals)
err_pin = max(abs(v[2] - k_pin * v[0]) for v in vals)
inner_rng = (min(v[1] for v in vals), max(v[1] for v in vals))
pin_rng = (min(v[2] for v in vals), max(v[2] for v in vals))
log.append("mimic inner = %.6f x hip (worst %.4f rad off over the hip range), pin = %.6f x hip (worst %.4f rad)" % (k_in, err_in, k_pin, err_pin))


# ------------------------------ mass properties -----------------------------------------------
def solids(s):
    return [q for q in s.Solids if q.Volume > 1e-6] or [s]


def props(items):
    """items: [(shape in base mm, grams)] -> (grams, COM V, 3x3 inertia about COM, g.mm2) in base."""
    m, c = 0.0, V(0, 0, 0)
    parts = []
    for s, g in items:
        ss = solids(s)
        vol = sum(q.Volume for q in ss)
        for q in ss:
            mi = g * q.Volume / vol
            parts.append((mi, q.CenterOfMass, q.MatrixOfInertia, g / vol))
            m += mi
            c += q.CenterOfMass * mi
    c = c * (1.0 / m)
    I = [[0.0] * 3 for _ in range(3)]
    for mi, ci, Mi, rho in parts:
        d = ci - c
        dv = (d.x, d.y, d.z)
        for i in range(3):
            for j in range(3):
                I[i][j] += Mi.A[4 * i + j] * rho + mi * ((d.x ** 2 + d.y ** 2 + d.z ** 2) * (i == j) - dv[i] * dv[j])
    return m, c, I


def inertial_xml(items, frame):
    m, c, I = props(items)
    R = frame.Rotation.toMatrix()
    Rm = [[R.A[4 * i + j] for j in range(3)] for i in range(3)]
    Il = [[sum(Rm[k][i] * I[k][l] * Rm[l][j] for k in range(3) for l in range(3)) for j in range(3)] for i in range(3)]
    cl = frame.inverse().multVec(c)
    k = 1e-9                                   # g.mm2 -> kg.m2
    return m, ('    <inertial>\n      <origin xyz="%.6g %.6g %.6g" rpy="0 0 0" />\n      <mass value="%.6g" />\n'
               '      <inertia ixx="%.6g" ixy="%.6g" ixz="%.6g" iyy="%.6g" iyz="%.6g" izz="%.6g" />\n    </inertial>\n'
               % (cl.x / 1000, cl.y / 1000, cl.z / 1000, m / 1000, Il[0][0] * k, Il[0][1] * k, Il[0][2] * k, Il[1][1] * k, Il[1][2] * k, Il[2][2] * k))


# ------------------------------ meshes --------------------------------------------------------
def write_mesh(shape, frame, name, defl=DEFL):
    s = shape.copy()
    s.Placement = frame.inverse().multiply(s.Placement)
    m = MeshPart.meshFromShape(Shape=s, LinearDeflection=defl, AngularDeflection=0.2, Relative=False)
    m.write(os.path.join(OUT, name + ".stl"))
    return m.CountFacets


def rgba(c):
    return "%.3g %.3g %.3g 1" % c


def visual(name, color, mat):
    return ('    <visual>\n      <origin xyz="0 0 0" rpy="0 0 0" />\n      <geometry>\n        <mesh filename="meshes/urdf_v3/%s.stl" scale="0.001 0.001 0.001" />\n'
            '      </geometry>\n      <material name="%s">\n        <color rgba="%s" />\n      </material>\n    </visual>\n' % (name, mat, rgba(color)))


def collision_mesh(name):
    return ('    <collision>\n      <origin xyz="0 0 0" rpy="0 0 0" />\n      <geometry>\n        <mesh filename="meshes/urdf_v3/%s.stl" scale="0.001 0.001 0.001" />\n'
            '      </geometry>\n    </collision>\n' % name)


def origin_xml(p):
    ax, an = p.Rotation.Axis, p.Rotation.Angle
    if abs(an) < 1e-12 or (abs(ax.x) < 1e-9 and abs(ax.z) < 1e-9):        # a turn about Y only: write it as a pitch
        th = an * (1.0 if ax.y >= 0 else -1.0)
        th = math.atan2(math.sin(th), math.cos(th))
        b = [0.0 if abs(v) < 1e-9 else v / 1000 for v in (p.Base.x, p.Base.y, p.Base.z)]
        return '<origin xyz="%.6g %.6g %.6g" rpy="0 %.8g 0" />' % (b[0], b[1], b[2], th)
    yaw, pitch, roll = p.Rotation.toEuler()
    r = [math.radians(a) for a in (roll, pitch, yaw)]
    r = [0.0 if abs(a) < 1e-9 else a for a in r]
    b = [0.0 if abs(v) < 1e-9 else v / 1000 for v in (p.Base.x, p.Base.y, p.Base.z)]
    return '<origin xyz="%.6g %.6g %.6g" rpy="%.8g %.8g %.8g" />' % (b[0], b[1], b[2], r[0], r[1], r[2])


links, joints, facets = [], [], {}
WHITE, ORANGE, DARK, GREY = (0.90, 0.89, 0.86), (1.0, 0.36, 0.08), (0.08, 0.08, 0.09), (0.30, 0.32, 0.35)
COL = ns["COLORS"]

# ---- base_link -------------------------------------------------------------------------------
I0 = App.Placement()
extra = HARDWARE["Fasteners"] / sum(PRINTED[k] for k in sh if k in PRINTED)
items, vis = [], ""
for k in ("Shell_Center", "SidePlate_L", "SidePlate_R", "Lid", "Visor", "Rear_Inlay", "Deck", "HipRing_L", "HipRing_R", "Switch_Cap"):
    items.append((sh[k], PRINTED[k] * (1.0 + extra)))
    facets[k] = write_mesh(sh[k], I0, "body_" + k)
    vis += visual("body_" + k, COL.get(k, WHITE), "body_" + k)
hw = [("Battery_3S", "Battery", HARDWARE["Battery"], (0.15, 0.35, 0.75)),
      ("Servo_23KG_L", "Servo_L", HARDWARE["Servo"], (0.10, 0.10, 0.11)),
      ("Servo_23KG_R", "Servo_R", HARDWARE["Servo"], (0.10, 0.10, 0.11))]
for label, name, g, col in hw:
    s = base_shape(label)
    items.append((s, g))
    facets[name] = write_mesh(s, I0, "body_" + name, 0.1)
    vis += visual("body_" + name, col, "body_" + name)
pcb = doc.getObject("V3_REF_PCB").Shape.copy()
pcb.Placement = to_base.multiply(doc.getObject("V3_REF_PCB").getGlobalPlacement())
items.append((pcb, HARDWARE["PCB"]))
facets["PCB"] = write_mesh(pcb, I0, "body_PCB", 0.4)
vis += visual("body_PCB", (0.05, 0.38, 0.20), "body_PCB")
ref = ns["reference_shapes"]()
disp = Part.makeCompound([ref["REF_Display"], ref["REF_Display_Glass"]])
items += [(disp, HARDWARE["Display"]), (ref["REF_Speaker"], HARDWARE["Speaker"])]
facets["Display"] = write_mesh(disp, I0, "body_Display")
facets["Speaker"] = write_mesh(ref["REF_Speaker"], I0, "body_Speaker")
vis += visual("body_Display", (0.05, 0.25, 0.70), "body_Display") + visual("body_Speaker", (0.12, 0.12, 0.14), "body_Speaker")
hull = sh["Shell_Center"].fuse([sh["SidePlate_L"], sh["SidePlate_R"], sh["Lid"], sh["Visor"], sh["Rear_Inlay"]])
facets["collision"] = write_mesh(hull, I0, "body_collision", 1.2)
m_base, inert = inertial_xml(items, I0)
links.append('  <link name="base_link">\n' + inert + vis + collision_mesh("body_collision") + "  </link>\n")
log.append("base_link %.1f g" % m_base)
masses = {"base_link": m_base}

# ---- legs -------------------------------------------------------------------------------------
q_doc = {}
for side in ("R", "L"):
    o = doc.getObject("V3_Thigh_%s" % side)
    X = to_base.multiply(o.Placement).Rotation.multVec(V(1, 0, 0))
    q_doc[side] = math.atan2(X.z, -X.x)        # the pose the wheels and horns are drawn in
for side in ("L", "R"):
    F = frames(Q0, side)
    Fd = frames(q_doc[side], side)
    idx = 0 if side == "R" else 1
    for link, part in (("leg_lower", "Thigh"), ("leg_coupler", "Shin"), ("leg_upper", "UpperLink")):
        shape = legs[part][idx].copy()
        shape.Placement = lg["side_placement"](part, Q0, side)
        name = "%s_%s" % (part, side)
        facets[name] = write_mesh(shape, F[link], name)
        col = lg["COLORS"][part]
        it = [(shape, PRINTED[part])]
        vis = visual(name, col, part)
        if part == "Thigh":
            horn = base_shape("ServoHorn_D21_%s" % side)
            horn.Placement = F[link].multiply(Fd[link].inverse()).multiply(horn.Placement)   # rides on the thigh
            facets["Horn_" + side] = write_mesh(horn, F[link], "Horn_" + side)
            vis += visual("Horn_" + side, (0.75, 0.75, 0.78), "horn")
        if part == "Shin":
            enc = Part.makeBox(20.0, 2.0, 20.0, V(60.0, -1.0 if side == "R" else -1.0, -10.0))
            enc.Placement = F[link].multiply(enc.Placement)                                   # AS5600 board at the wheel end
            it.append((enc, HARDWARE["Encoder"]))
            rs, y0, y1 = MOTOR_STATOR                                                          # motor stator, fixed to the shin
            stator = Part.makeCylinder(rs, y1 - y0, V(0, y0, 0), V(0, 1, 0))
            stator.Placement = F["wheel"].multiply(stator.Placement)
            it.append((stator, HARDWARE["MotorStator"]))
        m, inert = inertial_xml(it, F[link])
        masses["%s_%s" % (link, side)] = m
        links.append('  <link name="%s_%s">\n' % (link, side) + inert + vis + collision_mesh(name) + "  </link>\n")
    # wheel: motor + hub + tyre, drawn in the document's pose -> wheel frame
    names = {"R": ("BLDC_R", "Wheel_IN_L001", "Tire_L001"), "L": ("BLDC_L", "Wheel_IN_L", "Tire_L")}[side]
    vis = ""
    wit = []
    for label, short, col in zip(names, ("BLDC", "Hub", "Tire"), ((0.55, 0.55, 0.58), (0.90, 0.89, 0.86), (0.06, 0.06, 0.06))):
        s = base_shape(label)
        s.Placement = F["wheel"].multiply(Fd["wheel"].inverse()).multiply(s.Placement)
        nm = "Wheel%s_%s" % (short, side)
        facets[nm] = write_mesh(s, F["wheel"], nm, 0.08)
        vis += visual(nm, col, "wheel_" + short.lower())
        if short in ("Hub", "Tire"):
            wit.append((s, PRINTED["Wheel" + short]))
    ro, ri, y0, y1 = MOTOR_ROTOR                                    # the motor bell turns with the wheel
    bell = Part.makeCylinder(ro, y1 - y0, V(0, y0, 0), V(0, 1, 0)).cut(Part.makeCylinder(ri, y1 - y0 - 1.0, V(0, y0, 0), V(0, 1, 0)))
    bell.Placement = F["wheel"].multiply(bell.Placement)
    wit.append((bell, HARDWARE["MotorRotor"] + HARDWARE["WheelSmall"]))
    m_wheel, inert = inertial_xml(wit, F["wheel"])
    r = TIRE_R / 1000.0
    w = TIRE_W / 1000.0
    col_xml = ('    <collision>\n      <origin xyz="0 0 0" rpy="1.57079633 0 0" />\n      <geometry>\n        <cylinder radius="%.4f" length="%.4f" />\n'
               '      </geometry>\n    </collision>\n' % (r, w))
    links.append('  <link name="wheel_%s">\n' % side + inert + vis + col_xml + "  </link>\n")
    masses["wheel_" + side] = m_wheel
    # joints
    sgn = 1.0 if side == "R" else -1.0
    lim_hip = HIP_LIMIT if side == "R" else (-HIP_LIMIT[1], -HIP_LIMIT[0])
    rng = lambda r_: (min(sgn * r_[0], sgn * r_[1]) - 0.05, max(sgn * r_[0], sgn * r_[1]) + 0.05)
    li, lp = rng(inner_rng), rng(pin_rng)
    J = lambda name, typ, parent, child, org, extra_: (
        '  <joint name="%s" type="%s">\n    <parent link="%s" />\n    <child link="%s" />\n    %s\n    <axis xyz="0 1 0" />\n%s  </joint>\n'
        % (name, typ, parent, child, org, extra_))
    joints.append(J("hip_lower_%s" % side, "revolute", "base_link", "leg_lower_" + side, origin_xml(F["leg_lower"]),
                    '    <limit lower="%.4f" upper="%.4f" effort="%.4g" velocity="%.4g" />\n    <dynamics damping="0.02" friction="0" />\n'
                    % (lim_hip[0], lim_hip[1], HIP_EFFORT, HIP_VEL)))
    joints.append(J("inner_%s" % side, "revolute", "leg_lower_" + side, "leg_coupler_" + side, origin_xml(F["leg_lower"].inverse().multiply(F["leg_coupler"])),
                    '    <limit lower="%.4f" upper="%.4f" effort="5" velocity="15" />\n    <mimic joint="hip_lower_%s" multiplier="%.8g" offset="0" />\n'
                    '    <dynamics damping="0.02" friction="0" />\n' % (li[0], li[1], side, k_in)))
    joints.append(J("pin_%s" % side, "revolute", "base_link", "leg_upper_" + side, origin_xml(F["leg_upper"]),
                    '    <limit lower="%.4f" upper="%.4f" effort="2" velocity="6.5" />\n    <mimic joint="hip_lower_%s" multiplier="%.8g" offset="0" />\n'
                    '    <dynamics damping="0.02" friction="0" />\n' % (lp[0], lp[1], side, k_pin)))
    joints.append(J("wheel_%s_joint" % side, "continuous", "leg_coupler_" + side, "wheel_" + side, origin_xml(F["leg_coupler"].inverse().multiply(F["wheel"])),
                    '    <limit effort="%.3g" velocity="%.4g" />\n    <dynamics damping="0.005" friction="0" />\n' % (WHEEL_EFFORT, WHEEL_VEL)))

# ---- IMU ---------------------------------------------------------------------------------------
links.append('  <link name="imu_link">\n    <inertial>\n      <origin xyz="0 0 0" rpy="0 0 0" />\n      <mass value="0.001" />\n'
             '      <inertia ixx="1e-08" ixy="0" ixz="0" iyy="1e-08" iyz="0" izz="1e-08" />\n    </inertial>\n'
             '    <visual>\n      <origin xyz="0 0 0" rpy="0 0 0" />\n      <geometry>\n        <box size="0.0156 0.02 0.0016" />\n      </geometry>\n'
             '      <material name="imu">\n        <color rgba="0.10 0.10 0.10 1.0" />\n      </material>\n    </visual>\n  </link>\n')
joints.insert(0, '  <joint name="imu_joint" type="fixed">\n    <parent link="base_link" />\n    <child link="imu_link" />\n'
                 '    <origin xyz="%.4f %.4f %.4f" rpy="0 0 0" />\n  </joint>\n' % tuple(v / 1000 for v in IMU_POS))

gz = ""
for side in ("L", "R"):
    gz += ('  <gazebo reference="leg_lower_%s">\n    <selfCollide>false</selfCollide>\n  </gazebo>\n'
           '  <gazebo reference="wheel_%s">\n    <mu1>1.0</mu1>\n    <mu2>1.0</mu2>\n  </gazebo>\n' % (side, side))
head = ('<?xml version="1.0" encoding="utf-8"?>\n<!-- MIPI robot v3, generated by meshes/cad/build_urdf_v3.py: body v3, legs v3, PCB v3.\n'
        '     Base frame: hip axis mid-body, +X toward the knees (robot front is -X), +Y toward the R leg, +Z up.\n'
        '     Zero pose: hip angle %.6f rad. Working range: wheel axle %.0f .. %.0f mm below the hip axis\n'
        '     = hip angle %.4f .. %.4f rad (%.2f .. %.2f deg) = hip_lower_R %.4f .. %.4f (hip_lower_L mirrored).\n'
        '     URDF mimics are linear: inner_x / pin_x worst error over the range %.4f / %.4f rad. The exact 4-bar\n'
        '     (meshes/cad/leg_fourbar.py) as polynomials of the hip joint value h (R leg; L: negate all three):\n'
        '       inner = %s\n'
        '       pin   = %s\n'
        '     (worst fit error below 2e-4 rad). Total mass %.1f g. -->\n<robot name="mipi_robot_nextgen_v3">\n'
        % (Q0, fb.D_RANGE[0], fb.D_RANGE[1], fb.Q_RANGE[0], fb.Q_RANGE[1], math.degrees(fb.Q_RANGE[0]), math.degrees(fb.Q_RANGE[1]),
           HIP_LIMIT[0], HIP_LIMIT[1], err_in, err_pin,
           " ".join("%+.6f*h^%d" % (c, i) for i, c in enumerate(poly_in) if i),
           " ".join("%+.6f*h^%d" % (c, i) for i, c in enumerate(poly_pin) if i),
           sum(masses.values()) + 1.0))
open(URDF, "w", encoding="utf-8").write(head + "".join(links) + "".join(joints) + gz + "</robot>\n")
json.dump({"masses_g": masses, "printed_g": PRINTED, "hardware_g": HARDWARE, "facets": facets, "mimic": {"inner": k_in, "pin": k_pin, "inner_poly": poly_in, "pin_poly": poly_pin},
           "range": {"depth_mm": fb.D_RANGE, "hip_angle_rad": fb.Q_RANGE, "hip_joint_R": HIP_LIMIT}},
          open(os.path.join(OUT, "mass_report.json"), "w"), indent=1)
log.append("links: " + ", ".join("%s %.1f g" % (k, v) for k, v in sorted(masses.items())))
log.append("total %.1f g; meshes %d files, %d facets" % (sum(masses.values()) + 1.0, len(facets), sum(facets.values())))
print("\n".join(log))
