"""Re-lay out the MIPI board for the v3 body. Run with KiCad's python:

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" build_board_v3.py

It starts from the v2 board (footprints + nets), throws the old tracks away, gives the board its
new outline, adds the power-switch parts, swaps four connectors for versions that fit under the
lid, places every part and pours the ground zones. Routing is done afterwards (Freerouting),
then finish_board_v3.py (pours, DRC) and silk_v3.py (silkscreen).

Board coordinates used below (mm): bx = robot Y (right leg +), by = robot X (rear +); the robot
front is at the top of the board. KiCad position = (OX + bx, OY + by).

  main body   bx -34..34, by -18..31      (drops in through the 68 x 74 lid opening)
  rear tab    bx -26..7.5, by 31..39.5    (inside the shell, in front of the rear wall)
  tongue      switch part to by 41.5, USB-C part to by 44 (goes through the rear wall)
"""
import math
import os
import re
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "MIPI_Nextgen_v2.kicad_pcb")
SRC_GIT = "f5c962b:pcb/MIPI_Nextgen_v2.kicad_pcb"     # the v2 board left the tree; a rebuild reads it from git
DST = os.environ.get("MIPI_PCB") or os.path.join(HERE, "MIPI_Nextgen_v3.kicad_pcb")     # MIPI_PCB: work on a staging copy
SCH = os.path.join(HERE, "MIPI_Nextgen_v3.kicad_sch")
LIB = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
OX, OY = 150.0, 100.0
MM = pcbnew.FromMM
mm = pcbnew.ToMM

OUTLINE = [(-34, -18), (34, -18), (34, 31), (7.5, 31), (7.5, 39.5), (6.2, 39.5), (6.2, 44.0), (-6.2, 44.0),
           (-6.2, 41.5), (-18.0, 41.5), (-18.0, 39.5), (-26, 39.5), (-26, 31), (-34, 31),
           (-34, 8.0), (-27.61, 8.0), (-27.61, -10.9), (-34, -10.9)]       # the last four: notch under the ESP32 antenna (2S change)
# corner radius at every OUTLINE vertex. The two front corners are concentric with the screws H1/H2; the
# inner corners get the 0.5 mm a 1 mm router bit leaves anyway.
FILLET = [3.4, 3.4, 3.0, 1.0, 0.8, 0.5, 1.0, 1.0, 0.5, 1.0, 0.5, 1.5, 1.0, 3.0, 0.5, 0.5, 0.5, 0.5]
PASSIVE_GAP = 0.5              # free space kept round every automatically placed passive (room for tracks)

# ---- project rules (written into the .kicad_pro) -------------------------------------------------
NETCLASSES = {
    "Power": (0.4, 0.7, 0.4, ["+12V", "/VBAT", "/VBAT_SW", "/VBUS", "/BST_SW", "/SRV_LX", "/CHG_LX", "/L5_SW", "/CHG_VSYS", "+5V", "+6V_SERVO", "/SPK_P", "/SPK_N", "Net-(J10-Pin_1)", "Net-(J10-Pin_2)", "Net-(J10-Pin_3)",
                              "Net-(J11-Pin_1)", "Net-(J11-Pin_2)", "Net-(J11-Pin_3)"]),      # 0.4: the DRV8313 pins are 0.65 pitch
    "Rail": (0.25, 0.5, 0.3, ["+3.3V", "GND"]),         # has to pass between the 0.65 mm driver pins (EN1-3 sit between IN1-3)
}
# 0.15 mm gaps, 0.16 mm signal tracks, 0.5/0.3 vias: still a standard two-layer process (6 mil), and the only way
# this board routes on two layers now that two modules and their pins sit under it
RULES = {"min_track_width": 0.15, "min_copper_edge_clearance": 0.25, "min_via_annular_width": 0.05, "min_clearance": 0.15,
         "min_hole_clearance": 0.2, "min_resolved_spokes": 1}
SEVERITY = {"lib_footprint_mismatch": "ignore", "lib_footprint_issues": "ignore"}             # the v2 custom libraries are not on this PC
# bx0, bx1, by0, by1: no copper under the ESP32 antenna. 2026-12-09: the module sits 2.5 mm further out and the
# board is cut away under the antenna (bx -34..-30.11), see place_power_2s_v3.py
ANTENNA_KEEPOUT = (-36.5, -29.8, -11.0, 8.2)

# ---- fixed placements: ref -> (bx, by, rotation) ---------------------------------------------
# The wheel-motor wires enter the body through the side plates at robot X 28.75 (board by 28.75), level
# with the PCB. So each motor header sits on its side edge at the rear, pins pointing to the rear: the
# plug ends about 4 mm in front of the wire hole. The driver is right beside its header, outputs first.
PLACE = {
    "U2": (-23.7, -1.4, 90),      # ESP32-S3: antenna sticks out over the left edge (moved 2.5 mm out on 2026-12-09)
    "J1": (0.0, 40.27, 0),        # USB-C, mouth at the tongue end
    "SW3": (-14.0, 39.35, 0),     # slide switch, lever through the rear wall
    # front edge, all lying down, plugs go in from the front: servo L, SPI display (8 pins), I2C display, servo R
    "J6": (-25.0, -16.4, 90), "J12": (1.75, -16.4, -90), "J4": (13.3, -16.4, -90), "J7": (17.2, -16.4, 90),
    # The wheel-motor wires enter through the side plates at robot X 28.75. Motor and encoder connectors
    # stand upright side by side on the side edge just in front of that hole; the driver is beside them.
    "J10": (26.0, 14.3, 0), "J3": (26.0, 20.5, 0), "U5": (17.0, 11.0, 180),
    "C7": (19.6, 18.0, 90), "C8": (21.9, 18.0, 90), "R10": (9.8, 6.45, 0), "R12": (9.8, 8.93, 0), "R13": (9.8, 11.4, 180),
    "C9": (17.0, 2.2, 0), "C13": (10.5, 4.3, 0),
    "J11": (-31.0, 15.5, 0), "J2": (-31.6, 21.9, 0), "U6": (-17.0, 14.6, 0), "C14": (-14.5, 21.6, 0),
    # ESP32 supply and EN parts by hand: left alone the placer drops them into the output channel of the driver
    "C3": (-28.4, 9.75, 0), "C4": (-32.2, 9.75, 0), "C5": (-5.2, 10.3, 0), "C6": (-8.3, 10.9, 90), "R1": (-10.5, 10.9, 90),
    "C11": (-23.6, 11.57, 0), "C12": (-23.6, 9.32, 180), "R14": (-9.8, 19.15, 180), "R15": (-9.8, 16.67, 180), "R16": (-9.8, 14.2, 0),
    "C10": (-3.0, 5.0, 180),
    "U7": (-0.2, -7.0, 0),        # round 14 mm microphone module
    "U4": (-6.7, 20.2, -90),      # MPU6050 module (20 x 15.5) on its socket, body to the REAR of its pin row
    # under the MPU module only small parts nobody has to reach: 3.3 V regulator, power-switch FET
    "U1": (-1.5, 26.5, 90),
    "Q1": (9.0, 26.5, 90),        # source pins to the rear, right beside the battery terminal
    "U3": (15.5, -8.0, 0),        # I2C multiplexer (above the servo buck module: SMD parts only there)
    "J9": (15.4, 25.0, 0),        # battery terminal, wires leave to the rear
    "BOOT": (2.0, 14.95, 90), "EN": (5.8, 14.95, 90),    # upright: their pads are wider than their courtyard
    "D1": (-3.5, 15.8, 0),
    "J8": (30.5, 1.9, 90),        # UART header on the right edge
    # speaker amplifier in the free rear-left corner: outputs face the jack, VDD caps in front of the IC
    "U8": (-14.0, 33.0, 180), "J13": (-20.5, 34.0, 180), "C16": (-12.0, 29.3, 0), "C15": (-12.0, 26.9, 0), "R23": (-12.0, 24.5, 0),
    # battery sense divider (add_vbat_sense_v3.py, 2026-12-05): the only free spots near +12V and IO3
    "R25": (-1.8, 10.0, 180), "R24": (1.4, 10.0, 180),
    "H1": (-30.6, -14.5, 0), "H2": (30.6, -14.5, 0), "H3": (30.6, 7.9, 0), "H4": (-19.0, 26.5, 0),      # every screw reachable with the lid off (not under a lid tab)
}
# modules soldered under the board (the deck posts leave 5 mm there): ref -> centre of the body (bx, by), rotation
BOTTOM = {
    # SY8205 module (servo-header end snapped off, 30.5 x 20), set to 6 V for the two servos only; its back lies flat
    # against the board and its parts reach down through a window in the deck. IN end toward the 12 V switch.
    "CN2": (-5.6, 7.5, 0),       # 3.1 mm left of where it was: room for the MP1584EN module (2S change)
    "CN1": (18.6, -3.0, 90),      # MP1584EN module (22.1 x 16.8), 5 V for the logic
}
BOTTOM_BODY = {"CN2": (30.5, 20.0), "CN1": (22.1, 16.8)}
# passives: placed automatically next to these pads (ref -> pads it should sit beside)
NEAR = {
    "C1": ["U1.2"], "C2": ["U1.3"], 
    "R2": ["BOOT.1", "U2.27"], "R3": ["J1.A5"], "R4": ["J1.B5"],
    "R5": ["U3.3"], "R6": ["U3.23"], "R7": ["U3.22"], "R8": ["U3.1"], "R9": ["U3.2"], "R11": ["U3.21"],
    "R17": ["U3.5"], "R18": ["U3.4"], "R19": ["U3.7"], "R20": ["U3.6"],
    "R21": ["Q1.4"], "R22": ["Q1.4", "SW3.2"],
}
# pads that change net against v2. The DRV8313's V3P3 pin is the OUTPUT of its own 3.3 V regulator:
# v2 tied it to the board's +3.3V rail, so three regulators fought over that rail at power-up.
RENET = {"U5.15": "/V3P3_R", "U6.15": "/V3P3_L",
         # J11 is mirrored in the v3 schematic (pins 1 and 3 swapped): with the header on the left edge its
         # pad order ran against the pin order of the driver and the three phases would have had to cross.
         "U6.5": "Net-(J11-Pin_1)", "U6.9": "Net-(J11-Pin_3)",
         # the servos get their own 6 V (CN2); SPI display on six spare GPIOs
         "J6.2": "+6V_SERVO", "J7.2": "+6V_SERVO",
         # speaker amplifier (separate I2S port from the microphone): BCLK, LRCLK, DIN
         "U2.23": "/SPK_BCLK", "U2.24": "/SPK_LRCLK", "U2.18": "/SPK_DIN",
         "U2.32": "/LCD_SCK", "U2.33": "/LCD_MOSI", "U2.34": "/LCD_RST", "U2.35": "/LCD_DC", "U2.31": "/LCD_CS", "U2.38": "/LCD_BLK",
         # battery sense: +12V (after the switch) / 122k * 22k -> IO3 = ADC1_CH2
         "U2.15": "/VBAT_SENSE"}
# locked joins from the two +3.3V bars to a +3.3V pad (the autorouter does not tie into locked tracks)
JOINS = [("+3.3V", [(-11.85, 11.675), (-10.5, 11.81)]),
         ("+3.3V", [(11.85, 13.925), (11.0, 13.1), (8.89, 13.1), (8.89, 11.4)])]
SWAP = {   # connectors that would stand too tall under the lid with a plug in them
    "J6": ("Connector_PinHeader_2.54mm", "PinHeader_1x03_P2.54mm_Horizontal"),
    "J7": ("Connector_PinHeader_2.54mm", "PinHeader_1x03_P2.54mm_Horizontal"),
    "J4": ("Connector_PinSocket_2.54mm", "PinSocket_1x04_P2.54mm_Horizontal"),
    "J8": ("Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical"),
    "J2": ("Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical"),
    "J3": ("Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical"),
    "J10": ("Connector_JST", "JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical"),
    "J11": ("Connector_JST", "JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical"),
}
NEW = {    # ref -> (lib, footprint, value, {pad: net})
    "Q1": ("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "AO4407A",
           {"1": "/VBAT", "2": "/VBAT", "3": "/VBAT", "4": "/PWR_GATE", "5": "+12V", "6": "+12V", "7": "+12V", "8": "+12V"}),
    "R21": ("Resistor_SMD", "R_0805_2012Metric", "100K", {"1": "/VBAT", "2": "/PWR_GATE"}),
    "R22": ("Resistor_SMD", "R_0805_2012Metric", "10K", {"1": "/PWR_GATE", "2": "/PWR_SW"}),
    "SW3": ("Button_Switch_THT", "SW_Slide_SPDT_Angled_CK_OS102011MA1Q", "PWR", {"1": "GND", "2": "/PWR_SW", "3": "unconnected-(SW3-C-Pad3)"}),
    "C13": ("Capacitor_SMD", "C_0805_2012Metric", "470nF", {"1": "/V3P3_R", "2": "GND"}),
    "C14": ("Capacitor_SMD", "C_0805_2012Metric", "470nF", {"1": "/V3P3_L", "2": "GND"}),
    "J12": ("Connector_PinSocket_2.54mm", "PinSocket_1x08_P2.54mm_Horizontal", "LCD_SPI",
            {"1": "GND", "2": "+3.3V", "3": "/LCD_SCK", "4": "/LCD_MOSI", "5": "/LCD_RST", "6": "/LCD_DC", "7": "/LCD_CS", "8": "/LCD_BLK"}),
    "CN2": ("MIPI", "Module_SY8205_30x20", "SY8205_7V4_SERVO", {"1": "GND", "2": "/VBAT_SW", "3": "GND", "4": "+6V_SERVO"}),
    # MAX98357A pinout: datasheet Rev 7 p. 15 (1 DIN, 2 GAIN_SLOT, 3/11/15 GND, 4 SD_MODE, 7/8 VDD, 9 OUTP, 10 OUTN,
    # 14 LRCLK, 16 BCLK, 5/6/12/13 NC, EP to ground). GAIN_SLOT open = 9 dB.
    "U8": ("Package_DFN_QFN", "TQFN-16-1EP_3x3mm_P0.5mm_EP1.23x1.23mm_ThermalVias", "MAX98357A",
           {"1": "/SPK_DIN", "3": "GND", "4": "/SPK_SDMODE", "7": "+5V", "8": "+5V", "9": "/SPK_P", "10": "/SPK_N",
            "11": "GND", "14": "/SPK_LRCLK", "15": "GND", "16": "/SPK_BCLK", "17": "GND"}),
    "C15": ("Capacitor_SMD", "C_0805_2012Metric", "10uF", {"1": "+5V", "2": "GND"}),
    "C16": ("Capacitor_SMD", "C_0805_2012Metric", "100nF", {"1": "+5V", "2": "GND"}),
    # SD_MODE through R_LARGE from 3.3 V: (L+R)/2 mode, standby by itself when BCLK stops (IO18 could not be
    # reached through the ESP32's bottom pad row)
    "R23": ("Resistor_SMD", "R_0805_2012Metric", "634K", {"1": "+3.3V", "2": "/SPK_SDMODE"}),
    "J13": ("Connector_JST", "JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", "Speaker", {"1": "/SPK_P", "2": "/SPK_N"}),
    # battery sense divider, 0603 (add_vbat_sense_v3.py): V(IO3) = V(+12V) * 22 / 122 (12.6 V -> 2.27 V); no filter cap
    "R24": ("Resistor_SMD", "R_0603_1608Metric", "100K", {"1": "+12V", "2": "/VBAT_SENSE"}),
    "R25": ("Resistor_SMD", "R_0603_1608Metric", "22K", {"1": "/VBAT_SENSE", "2": "GND"}),
}
HOLES = ["H1", "H2", "H3", "H4"]
# module bodies that hover over the board: (ref, local box x0, x1, y0, y1) - nothing tall may sit under them
SHADOW = {"U4": (-1.3, 14.3, -18.9, 1.1), "U7": (-7.2, 7.2, -7.2, 7.2)}
# parts whose courtyard is missing or is really a keep-out drawing: body box in local coordinates
BODY = {"U2": (-9.6, 9.6, -12.9, 13.4)}
# CN1 (4-5 mm tall) is allowed under the MPU module: that module stands about 10 mm up on its socket
TALL = {"J13", "C9", "C10", "J1", "J2", "J3", "J4", "J6", "J7", "J8", "J9", "J10", "J11", "U2", "U7", "U4", "SW3", "EN", "BOOT"}


def P(bx, by):
    return pcbnew.VECTOR2I(MM(OX + bx), MM(OY + by))


def rot_pt(x, y, a):
    """Footprint-local (x, y) -> board offset for KiCad rotation a (degrees)."""
    a = a % 360
    return {0: (x, y), 90: (y, -x), 180: (-x, -y), 270: (-y, x)}[a]


def local_box(fp):
    """Box of a footprint in its own frame: its courtyard and its pads (+0.25), or BODY."""
    ref = fp.GetReference()
    if ref in BODY:
        return BODY[ref]
    pos, ang = fp.GetPosition(), fp.GetOrientationDegrees()
    fp.SetOrientationDegrees(0)
    xs, ys = [], []
    crt = [g for g in fp.GraphicalItems() if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd)]
    for items, grow in ((crt, 0.0), (list(fp.Pads()), 0.25 if crt else 0.5)):
        for it in items:
            bb = it.GetBoundingBox()
            xs += [mm(bb.GetLeft() - pos.x) - grow, mm(bb.GetRight() - pos.x) + grow]
            ys += [mm(bb.GetTop() - pos.y) - grow, mm(bb.GetBottom() - pos.y) + grow]
    fp.SetOrientationDegrees(ang)
    return min(xs), max(xs), min(ys), max(ys)


def placed_box(box, bx, by, a):
    pts = [rot_pt(x, y, a) for x in box[:2] for y in box[2:]]
    return (bx + min(p[0] for p in pts), bx + max(p[0] for p in pts), by + min(p[1] for p in pts), by + max(p[1] for p in pts))


def overlap(a, b, gap=0.0):
    return a[0] < b[1] + gap and b[0] < a[1] + gap and a[2] < b[3] + gap and b[2] < a[3] + gap


def inside_outline(box, margin=0.5):
    x0, x1, y0, y1 = box
    if y1 <= 31 - margin:
        return x0 >= -34 + margin and x1 <= 34 - margin and y0 >= -18 + margin
    return x0 >= -26 + margin and x1 <= 7.5 - margin and y1 <= 39.5 - margin and y0 >= -18 + margin


def outline_items():
    """The rounded outline as ("L", p0, p1) and ("A", start, mid, end) pieces, in board coordinates."""
    n = len(OUTLINE)
    corners = []
    for i, v in enumerate(OUTLINE):
        p, q, r = OUTLINE[i - 1], OUTLINE[(i + 1) % n], FILLET[i]
        u = (p[0] - v[0], p[1] - v[1])
        w = (q[0] - v[0], q[1] - v[1])
        lu, lw = math.hypot(*u), math.hypot(*w)
        u, w = (u[0] / lu, u[1] / lu), (w[0] / lw, w[1] / lw)
        t1 = (v[0] + u[0] * r, v[1] + u[1] * r)
        t2 = (v[0] + w[0] * r, v[1] + w[1] * r)
        c = (v[0] + (u[0] + w[0]) * r, v[1] + (u[1] + w[1]) * r)
        d = math.hypot(v[0] - c[0], v[1] - c[1])
        mid = (c[0] + (v[0] - c[0]) / d * r, c[1] + (v[1] - c[1]) / d * r)
        corners.append((t1, mid, t2))
    items = []
    for i, (t1, mid, t2) in enumerate(corners):
        items.append(("A", t1, mid, t2))
        nxt = corners[(i + 1) % n][0]
        if math.hypot(nxt[0] - t2[0], nxt[1] - t2[1]) > 1e-6:
            items.append(("L", t2, nxt))
    return items


def draw_outline(b):
    for it in outline_items():
        s = pcbnew.PCB_SHAPE(b)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(MM(0.1))
        if it[0] == "L":
            s.SetShape(pcbnew.SHAPE_T_SEGMENT)
            s.SetStart(P(*it[1]))
            s.SetEnd(P(*it[2]))
        else:
            s.SetShape(pcbnew.SHAPE_T_ARC)
            s.SetArcGeometry(P(*it[1]), P(*it[2]), P(*it[3]))
        b.Add(s)


def write_project_rules():
    """Net classes, their nets and the design rules live in the .kicad_pro."""
    import json
    path = DST.replace(".kicad_pcb", ".kicad_pro")
    pro = json.load(open(path, encoding="utf-8"))
    ns = pro.setdefault("net_settings", {})
    classes = [c for c in ns.get("classes", []) if c.get("name") == "Default"]
    default = classes[0]
    default.update({"track_width": 0.16, "clearance": 0.15, "via_diameter": 0.5, "via_drill": 0.3})
    patterns = []
    for i, (name, (w, vd, vh, nets)) in enumerate(NETCLASSES.items()):
        c = dict(default)
        c.update({"name": name, "track_width": w, "via_diameter": vd, "via_drill": vh, "priority": i})
        classes.append(c)
        patterns += [{"netclass": name, "pattern": n} for n in nets]
    ns["classes"] = classes
    ns["netclass_patterns"] = patterns
    ds = pro.setdefault("board", {}).setdefault("design_settings", {})
    ds.setdefault("rules", {}).update(RULES)
    ds.setdefault("rule_severities", {}).update(SEVERITY)
    json.dump(pro, open(path, "w", encoding="utf-8"), indent=2)
    print("project rules written:", os.path.basename(path))


def main():
    # the old zones, tracks and outline are dropped from the file text before loading (removing
    # zones through the Python API leaves this KiCad build's board object in a bad state)
    if os.path.exists(SRC):
        text = open(SRC, encoding="utf-8").read()
    else:
        import subprocess
        text = subprocess.run(["git", "show", SRC_GIT], cwd=HERE, capture_output=True, check=True).stdout.decode("utf-8")
    for head, must in (("\n\t(zone", ""), ("\n\t(segment", ""), ("\n\t(via", ""), ("\n\t(arc", ""), ("\n\t(dimension", ""),
                       ("\n\t(gr_", '(layer "Edge.Cuts")'), ("\n\t(gr_", '(layer "F.Cu")'), ("\n\t(gr_", '(layer "B.Cu")'),
                       ("\n\t(gr_", '(layer "F.SilkS")'), ("\n\t(gr_", '(layer "B.SilkS")'), ("\n\t(group", "")):
        start = 0
        while True:
            i = text.find(head, start)
            if i < 0:
                break
            depth, j = 0, i + 2                      # i + 2 is the opening bracket of the block
            while True:
                c = text[j]
                depth += c == "("
                depth -= c == ")"
                j += 1
                if depth == 0:
                    break
            if must in text[i:j]:
                text = text[:i] + text[j:]
            else:
                start = j
    tmp = os.path.join(HERE, "_stripped.kicad_pcb")
    open(tmp, "w", encoding="utf-8").write(text)
    b = pcbnew.LoadBoard(tmp)
    os.remove(tmp)
    fps = {f.GetReference(): f for f in b.GetFootprints()}

    def net(name):
        n = b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(b, name)
            b.Add(n)
        return n

    # symbol uuids, so the new footprints stay linked to their schematic symbols
    sch = open(SCH, encoding="utf-8").read()
    uuid = {}
    for m in re.finditer(r'\(symbol\s+\(lib_id "[^"]+"\)(.*?)\(property "Reference" "([^"]+)"', sch, re.S):
        u = re.findall(r'\(uuid "([0-9a-f-]+)"\)', m.group(1))
        if u:
            uuid[m.group(2)] = u[-1]

    def load(lib, name):
        fp = pcbnew.FootprintLoad(os.path.join(HERE if lib == "MIPI" else LIB, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        return fp

    # ---- battery input goes through the switch -------------------------------------------------
    for pad in fps["J9"].Pads():
        if pad.GetNumber() == "1":
            pad.SetNet(net("/VBAT"))
    for spec, name in RENET.items():
        ref, num = spec.split(".")
        for pad in fps[ref].Pads():
            if pad.GetNumber() == num:
                pad.SetNet(net(name))
    for ref in ("U5", "U6"):          # the via holes inside the exposed pad are ground like the pad itself (v2 left them netless)
        for pad in fps[ref].Pads():
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                pad.SetNumber("29")                          # part of the exposed pad, pin 29 of the symbol
                pad.SetNet(net("GND"))
            if pad.GetNumber() == "29":
                pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    for ref, (lib, name, value, pads) in NEW.items():
        fp = load(lib, name)
        fp.SetReference(ref)
        fp.SetValue(value)
        for pad in fp.Pads():
            if pad.GetNumber() in pads:
                pad.SetNet(net(pads[pad.GetNumber()]))
        if ref in uuid:
            fp.SetPath(pcbnew.KIID_PATH("/" + uuid[ref]))
        b.Add(fp)
        fps[ref] = fp
    for ref in HOLES:
        fp = load("MountingHole", "MountingHole_3.2mm_M3")
        fp.SetReference(ref)
        fp.SetValue("M3")
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        b.Add(fp)
        fps[ref] = fp
    for ref, (lib, name) in SWAP.items():
        old = fps[ref]
        fp = load(lib, name)
        fp.SetReference(ref)
        fp.SetValue(old.GetValue())
        fp.SetPath(old.GetPath())
        nets = {p.GetNumber(): p.GetNet() for p in old.Pads()}
        for pad in fp.Pads():
            if pad.GetNumber() in nets:
                pad.SetNet(nets[pad.GetNumber()])
        b.Remove(old)
        b.Add(fp)
        fps[ref] = fp

    # ---- outline ----------------------------------------------------------------------------------
    draw_outline(b)

    # ---- fixed placements -------------------------------------------------------------------------
    boxes = {}
    for ref, (bx, by, a) in PLACE.items():
        fp = fps[ref]
        if fp.GetLayer() != pcbnew.F_Cu:
            fp.Flip(fp.GetPosition(), False)
        fp.SetOrientationDegrees(0)
        box = local_box(fp)
        fp.SetPosition(P(bx, by))
        fp.SetOrientationDegrees(a)
        boxes[ref] = placed_box(box, bx, by, a)
    shadows = {ref: placed_box(SHADOW[ref], *PLACE[ref]) for ref in SHADOW}

    # ---- modules under the board ---------------------------------------------------------------------
    bottom_rect = {}
    for ref, (bx, by, a) in BOTTOM.items():
        fp = fps[ref]
        if fp.GetLayer() == pcbnew.F_Cu:
            fp.Flip(fp.GetPosition(), False)
        fp.SetOrientationDegrees(a)
        fp.SetPosition(P(0, 0))
        xs = [mm(q.GetPosition().x) - OX for q in fp.Pads()]
        ys = [mm(q.GetPosition().y) - OY for q in fp.Pads()]
        fp.SetPosition(P(bx - (min(xs) + max(xs)) / 2.0, by - (min(ys) + max(ys)) / 2.0))
        w, h = BOTTOM_BODY[ref]
        if a in (90, 270, -90):
            w, h = h, w
        bottom_rect[ref] = (bx - w / 2.0, bx + w / 2.0, by - h / 2.0, by + h / 2.0)
        for n, q in enumerate(fp.Pads()):
            if q.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:               # its pins come up through the board
                qx, qy = mm(q.GetPosition().x) - OX, mm(q.GetPosition().y) - OY
                boxes["%s.%d" % (ref, n)] = (qx - 0.95, qx + 0.95, qy - 0.95, qy + 0.95)
        print("  under the board: %s body bx %.2f..%.2f by %.2f..%.2f | %s" % ((ref,) + bottom_rect[ref] + (
            " ".join("%s[%s](%.1f,%.1f)" % (q.GetNumber(), q.GetNetname(), mm(q.GetPosition().x) - OX, mm(q.GetPosition().y) - OY) for q in fp.Pads()),)))

    def pad_pos(spec):
        ref, num = spec.split(".")
        for pad in fps[ref].Pads():
            if pad.GetNumber() == num:
                p = pad.GetPosition()
                return mm(p.x) - OX, mm(p.y) - OY
        raise KeyError(spec)

    # ---- passives: nearest free spot beside the pad(s) they belong to ---------------------------------
    keep = placed_box((ANTENNA_KEEPOUT[0], ANTENNA_KEEPOUT[1], ANTENNA_KEEPOUT[2], ANTENNA_KEEPOUT[3]), 0, 0, 0)
    for ref, targets in NEAR.items():
        fp = fps[ref]
        fp.SetOrientationDegrees(0)
        box = local_box(fp)
        pts = [pad_pos(t) for t in targets]
        tx, tz = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        best = None
        for r10 in range(0, 260, 5):
            r = r10 / 10.0
            n = max(1, int(2 * math.pi * r / 0.5))
            for k in range(n):
                ang = 2 * math.pi * k / n
                cx, cy = round((tx + r * math.cos(ang)) * 4) / 4.0, round((tz + r * math.sin(ang)) * 4) / 4.0
                for a in (0, 90):
                    pb = placed_box(box, cx, cy, a)
                    if not inside_outline(pb) or overlap(pb, keep):
                        continue
                    if any(overlap(pb, ob, PASSIVE_GAP) for ob in boxes.values()):
                        continue
                    best = (cx, cy, a, pb)
                    break
                if best:
                    break
            if best:
                break
        if best is None:
            print("!! no room for", ref)
            continue
        fp.SetPosition(P(best[0], best[1]))
        fp.SetOrientationDegrees(best[2])
        boxes[ref] = best[3]

    # ---- checks -----------------------------------------------------------------------------------
    refs = sorted(boxes)
    bad = 0
    for i, a in enumerate(refs):
        if not inside_outline(boxes[a], 0.0) and a not in ("J1", "SW3", "J11", "J6", "J4", "J7", "J10", "J2", "J3", "J9", "H1", "H2", "H3", "U2", "J8", "J12"):
            print("!! %s courtyard leaves the outline: %s" % (a, tuple(round(v, 2) for v in boxes[a])))
            bad += 1
        for c in refs[i + 1:]:
            if overlap(boxes[a], boxes[c], -0.01):
                print("!! courtyards overlap: %s %s x %s %s" % (a, tuple(round(v, 1) for v in boxes[a]), c, tuple(round(v, 1) for v in boxes[c])))
                bad += 1
    for m, sb in shadows.items():
        for a in refs:
            if a != m and a in TALL and overlap(sb, boxes[a], -0.01):
                print("!! tall part %s sits under module %s" % (a, m))
                bad += 1
    for ref, (x0_, x1_, y0_, y1_) in bottom_rect.items():       # no pin of a top-side part may come down into a module
        for f in b.GetFootprints():
            if f.GetReference() == ref:
                continue
            for q in f.Pads():
                if q.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) and mm(q.GetDrillSize().x) > 0.6:   # thermal vias are flush
                    qx, qy = mm(q.GetPosition().x) - OX, mm(q.GetPosition().y) - OY
                    r = mm(q.GetBoundingBox().GetWidth()) / 2.0
                    if x0_ - r < qx < x1_ + r and y0_ - r < qy < y1_ + r:
                        print("!! pin %s.%s comes down into %s under the board" % (f.GetReference(), q.GetNumber(), ref))
                        bad += 1
    missing = [f.GetReference() for f in b.GetFootprints() if f.GetReference() not in boxes and f.GetReference() not in BOTTOM]
    print("placed %d footprints, %d problems, not placed: %s" % (len(boxes), bad, missing))

    # ---- keep the board in step with the schematic -------------------------------------------------
    for old, new in (("BOOT", "SW1"), ("EN", "SW2")):       # v2 had the button names in the reference field
        fps[old].SetReference(new)
    for ref in list(NEW) + list(SWAP):
        m = re.search(r'\(property "Reference" "%s".*?(?=\n\t\(symbol|\n\t\(sheet_instances|\Z)' % re.escape(ref), sch, re.S)
        if not m:
            continue
        for field in ("Description", "Datasheet"):
            v = re.search(r'\(property "%s" "([^"]*)"' % field, m.group(0))
            if v and v.group(1):
                try:
                    fps[ref].SetField(field, v.group(1))
                except Exception:
                    pass

    # ---- escape routing of the motor drivers, done by hand and locked -------------------------------
    # EN1-3 (pins 22, 24, 26, all +3.3V) alternate with IN1-3 (23, 25, 27). Left to itself the
    # autorouter links two EN pins right in front of an IN pin and traps it. So: every IN pin drops
    # straight into a via, every EN pin runs on between those vias into a common bar behind them.
    def seg(x0, y0, x1, y1, w, netinfo):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(P(x0, y0))
        t.SetEnd(P(x1, y1))
        t.SetWidth(MM(w))
        t.SetLayer(pcbnew.F_Cu)
        t.SetNet(netinfo)
        t.SetLocked(True)
        b.Add(t)

    for ref in ("U5", "U6"):
        pad = {p.GetNumber(): p for p in fps[ref].Pads()}
        pos = {n: (mm(pad[n].GetPosition().x) - OX, mm(pad[n].GetPosition().y) - OY) for n in ("22", "23", "24", "25", "26", "27")}
        c = fps[ref].GetPosition()
        cx, cy = mm(c.x) - OX, mm(c.y) - OY
        # unit step away from the chip, square to the pin row (whatever way the driver is turned)
        if abs(pos["22"][0] - pos["26"][0]) < 0.01:
            ux, uy = (1.0 if pos["22"][0] > cx else -1.0), 0.0
        else:
            ux, uy = 0.0, (1.0 if pos["22"][1] > cy else -1.0)
        for n in ("23", "25", "27"):
            x, y = pos[n]
            seg(x, y, x + 1.35 * ux, y + 1.35 * uy, 0.2, pad[n].GetNet())
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(P(x + 1.35 * ux, y + 1.35 * uy))
            v.SetWidth(pcbnew.F_Cu, MM(0.5))
            v.SetDrill(MM(0.3))
            v.SetNet(pad[n].GetNet())
            v.SetLocked(True)
            b.Add(v)
        for n in ("22", "24", "26"):
            x, y = pos[n]
            seg(x, y, x + 2.25 * ux, y + 2.25 * uy, 0.25, pad[n].GetNet())
        seg(pos["22"][0] + 2.25 * ux, pos["22"][1] + 2.25 * uy, pos["26"][0] + 2.25 * ux, pos["26"][1] + 2.25 * uy, 0.25, pad["22"].GetNet())

    # The ESP32 footprint carries Espressif's ideal keep-out: the antenna plus 15 mm to either side, i.e.
    # nearly the whole left edge of this board, where the left motor header and a mounting screw have
    # to be. It is cut down to the antenna itself (otherwise nothing could be routed to those pads);
    # the footprint's courtyard is left as drawn, so DRC still lists what sits inside the ideal clearance.
    x0, x1, y0, y1 = ANTENNA_KEEPOUT
    for z in fps["U2"].Zones():
        o = z.Outline()
        o.RemoveAllContours()
        o.NewOutline()
        for x, y in ((x0 - 0.5, y0), (x1, y0), (x1, y1), (x0 - 0.5, y1)):
            o.Append(P(x, y).x, P(x, y).y)
        print("ESP32 footprint keep-out cut down to the antenna: tracks %s, vias %s, pads %s" % (
            not z.GetDoNotAllowTracks(), not z.GetDoNotAllowVias(), not z.GetDoNotAllowPads()))

    # (the silkscreen is written last, by silk_v3.py)
    for name, pts in JOINS:
        for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
            seg(xa, ya, xb, yb, 0.25, net(name))

    # ---- nothing under the antenna (the ground pours are added after routing: finish_board_v3.py) ----
    k = pcbnew.ZONE(b)
    k.SetIsRuleArea(True)
    k.SetLayerSet(pcbnew.LSET.AllCuMask())
    k.SetDoNotAllowTracks(True)
    k.SetDoNotAllowVias(True)
    k.SetDoNotAllowZoneFills(True)
    k.SetDoNotAllowPads(False)
    k.SetDoNotAllowFootprints(False)
    k.SetZoneName("antenna keep-out")
    o = k.Outline()
    o.NewOutline()
    x0, x1, y0, y1 = ANTENNA_KEEPOUT
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        o.Append(P(x, y).x, P(x, y).y)
    b.Add(k)

    b.SetFileName(DST)
    pcbnew.SaveBoard(DST, b)
    print("saved", DST)
    write_project_rules()
    for ref in sorted(boxes):
        if ref not in fps:
            continue
        f = fps[ref]
        p = f.GetPosition()
        print("  %-5s bx %7.2f by %7.2f rot %5.0f" % (ref, mm(p.x) - OX, mm(p.y) - OY, f.GetOrientationDegrees()))
    return 0 if bad == 0 and not missing else 1


if __name__ == "__main__":
    sys.exit(main())
