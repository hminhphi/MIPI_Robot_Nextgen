"""Last step of the v3 board: the rounded outline and the whole silkscreen. Run with KiCad's python,
after build_board_v3.py -> autoroute -> finish_board_v3.py:

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" silk_v3.py

It can be run again at any time: it removes the outline and every board-level silkscreen item and
writes them anew. What it writes:
  top    - a function name and one label per pin at every connector, button names, battery polarity,
           the name of the board; reference designators where there is room for them (the others are
           hidden - the assembly drawing has them all)
  bottom - which way round the two buck modules go, their terminals, and the GPIO map

Text: 0.8 mm high with 0.15 mm strokes (narrower glyphs, 0.7 wide, in three tight spots; 1.0 / 0.18 for the
board name), which every board house prints.
No text sits on a pad, under a part or closer than 0.4 mm to the board edge - the script checks that and
names every label that does not fit.
"""
import math
import os
import re
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_board_v3 as bb
import finish_board_v3 as fin

MM, mm, P, OX, OY = bb.MM, bb.mm, bb.P, bb.OX, bb.OY
F, B = pcbnew.F_SilkS, pcbnew.B_SilkS
EDGE_GAP = 0.4
FRONT_Y = -15.45              # pin labels of the front connectors start here (their pads end at -15.55)

# ---- labels: (text, bx, by, angle, size, anchor, parts it may lie under) -------------------------
# anchor: which point of the text box sits at (bx, by): c centre, n front edge, s rear edge, w left, e right
TOP = []


def row(pairs, by, ang, size=0.8, anchor="c", under=()):
    for text, bx in pairs:
        TOP.append((text, bx, by, ang, size, anchor, under))


# front edge: servo L, SPI display, I2C display, servo R (plugs go in from the front). Narrow letters: the
# labels have to end before the parts 2.5 mm behind the pads. Two labels of J4 stand a little beside their
# pin, because a pin of the servo buck module comes up through the board right behind that connector.
N = 0.7
row([("GND", -25.0), ("6V", -22.46), ("IO11", -19.92)], FRONT_Y, 90, N, "n", ("J6",))
row([("GND", 1.75), ("3V3", -0.79), ("SCK", -3.33), ("MOSI", -5.87), ("RST", -8.41), ("DC", -10.95), ("CS", -13.49), ("BLK", -16.03)],
    FRONT_Y, 90, N, "n", ("J12", "U7", "R18"))
row([("SDA", 13.3), ("SCL", 10.76), ("3V3", 8.32), ("GND", 5.40)], FRONT_Y, 90, N, "n", ("J4", "R18"))
row([("IO4", 17.2), ("6V", 19.74), ("GND", 22.28)], FRONT_Y, 90, N, "n", ("J7",))
# (0.6 wide letters: the name has to end before the pads of the ESP32)
TOP += [("SERVO L", -26.6, FRONT_Y, 90, 0.6, "n", ("J6",)), ("SERVO R", 23.6, FRONT_Y, 90, 0.6, "n", ("J7",)),
        ("LCD SPI", -12.2, -12.2, 0, 0.8, "c", ()), ("OLED", 9.7, -12.2, 0, N, "c", ())]
# left edge: motor L (phases in the order of the driver outputs), encoder L
# v3.2: motor L = 2.54 header along the edge (pin 1 at the top), encoder L = JST GH 1.25 turned 90 deg
for text, by in (("U", 13.05), ("V", 15.59), ("W", 18.13)):
    TOP.append((text, -30.0, by, 0, N, "w", ()))
for text, by in (("SDA", 26.88), ("SCL", 25.62), ("GND", 24.38), ("3V3", 23.12)):
    TOP.append((text, -26.2, by, 0, N, "w", ()))
TOP += [("MOTOR L", -27.9, 15.6, 90, N, "c", ()), ("ENC L", -22.9, 25.0, 90, 0.8, "c", ())]
# right edge: motor R, encoder R, UART
for text, by in (("W", 13.55), ("V", 16.09), ("U", 18.63)):
    TOP.append((text, 30.3, by, 0, N, "e", ()))
for text, by in (("SDA", 27.38), ("SCL", 26.12), ("GND", 24.88), ("3V3", 23.62)):
    TOP.append((text, 26.1, by, 0, N, "e", ()))
TOP += [("MOTOR R", 28.2, 16.1, 90, N, "c", ()), ("ENC R", 23.95, 25.5, 90, N, "c", ())]
for text, by in (("G", -0.1), ("RX", -2.1), ("TX", -4.1)):       # "G": a module pin is 1.8 mm beside it
    TOP.append((text, 28.1, by, 0, N, "e", ()))
TOP.append(("UART", 31.0, -7.4, 0, 0.8, "c", ()))
# battery terminal, buttons, LED, IMU socket, microphone, USB, power switch, board name
TOP += [("BAT 2S", 15.5, 17.1, 0, 0.8, "c", ()), ("6-8.4V", 15.5, 18.3, 0, 0.8, "c", ()),
        ("BOOT", 2.0, 10.8, 0, 0.8, "c", ()), ("RST", 5.8, 10.8, 0, 0.8, "c", ()), ("RGB", -3.5, 12.3, 0, 0.8, "c", ()),
        ("GY-521", -5.5, 31.9, 0, 0.8, "c", ("U4",)), ("MIC", -0.2, -2.3, 0, N, "c", ("U7",)),
        # pins of the microphone module, clear of the plastic of its two pin strips
        ("LR", -2.5, -9.54, 0, N, "w", ("U7",)), ("WS", -2.5, -7.0, 0, N, "w", ("U7",)), ("SCK", -2.5, -4.46, 0, N, "w", ("U7",)),
        ("GND", 2.1, -9.54, 0, N, "e", ("U7",)), ("VCC", 2.1, -7.0, 0, N, "e", ("U7",)), ("SD", 2.1, -4.46, 0, N, "e", ("U7",)),
        ("USB-C", -0.6, 34.6, 0, 0.8, "c", ()),
        ("ON", -15.7, 36.0, 0, N, "c", ()), ("PWR", -13.0, 36.0, 0, N, "c", ()), ("OFF", -10.3, 36.0, 0, N, "c", ()),
        # speaker jack (pin 1 = +, on the right) and amplifier
        # (v4, 2026-12-12: the charger jack J18 took the strip under J13; the speaker labels moved to the underside)
        ]
# IMU socket: the pins the board uses (the three unused ones in between have the regulator's tab right behind them)
row([("VCC", 11.08), ("GND", 8.54), ("SCL", 6.0), ("SDA", 3.46), ("INT", -6.7)], 22.2, 0, size=N)
# graphics on the top: (x0, y0, x1, y1, width, dashed)
TOP_LINES = [(14.9, 19.65, 15.9, 19.65, 0.15, False), (15.4, 19.15, 15.4, 20.15, 0.15, False),      # battery +
             (19.9, 20.05, 20.9, 20.05, 0.15, False),                                               # battery -
             (-7.8, 23.2, -7.8, 31.0, 0.12, True), (12.2, 23.2, 12.2, 30.4, 0.12, True)]             # sides of the IMU module

BOT = []
# the two buck modules: which way round, their terminals. CN2 is the SY8205 module set to 6 V (its back lies on
# these labels once it is soldered on); the logic 5 V buck (U16) and the 12 V boost (U13) are loose parts on the underside since the 2S change.
# v3.2 (2026-12-12): CN2 = FlyingRC 5A BEC for the servos (jumper 7.4V -> 6.9 V), CN3 = MP1584EN 3.3 V module for the logic.
# Both lie flat on the underside (Kapton between); their terminals are joined to these pads by short bent wires.
BOT += [("CN2 BEC 5A", 9.5, 4.0, 0, 0.8, "c", ("CN2",)), ("SERVO 6.9V", 9.5, 5.5, 0, 0.8, "c", ("CN2",)),
        ("JUMPER 7.4V ONLY", 9.5, 7.0, 0, 0.8, "c", ("CN2",)),
        ("BAT+", -7.6, 13.0, 0, 0.8, "e", ("CN2",)), ("BAT-", -7.6, 16.3, 0, 0.8, "e", ("CN2",)),
        ("OUT+", 26.6, 13.0, 0, 0.8, "w", ("CN2",)), ("OUT-", 26.6, 16.3, 0, 0.8, "w", ("CN2",)),
        ("CN3 MP1584", -16.2, -5.2, 0, 0.8, "c", ("CN3",)), ("3V3 LOGIC", -16.2, -3.7, 0, 0.8, "c", ("CN3",)),
        ("IN", -16.2, 8.8, 0, 0.8, "c", ("CN3",)), ("OUT 3V3", -16.2, -9.8, 0, 0.8, "c", ("CN3",))]
# GPIO map in two blocks, read from the bottom side (columns anchored on their right in board coordinates):
# behind the servo buck module, and in front of it (where the ESP32's thermal vias leave room)
GPIO_A = [("MOTOR R", "IO5 IO6 IO7"), ("MOTOR L", "IO12 IO13 IO14"), ("SERVO L R", "IO11  IO4"), ("I2C MUX", "SDA IO8  SCL IO9"),
          ("MUX CH0/1", "ENC+OLED / ENC+IMU"), ("MIC I2S", "WS15 SCK16 SD17"), ("SPK I2S", "BCLK21 LRC47 DIN10")]
GPIO_B = [("LCD SPI", "SCK39 MOSI40 CS38"), ("LCD CTRL", "DC42 RST41 BLK2"), ("LED BOOT", "RGB IO48  BOOT IO0"), ("UART0", "TX IO43  RX IO44"),
          ("BATT ADC", "VBAT IO3")]
# 2S change (2026-12-09): the boost converter took the rear strip where the first half of the GPIO map was
# printed; there is no other free area that size on the underside, so GPIO_A is no longer printed (it is in the
# schematic and in the README).
# speaker jack J13, and the charger jack J18 below it (labels on the underside, the top has no room):
# J18 1 = USB 5 V, 2 = GND; the charger's 8.4 V output goes to the battery terminal J9
# (v4, 2026-12-12 evening: J13 is a JST SH 1.0 6 pin cable to an off-board MAX98357A module, pins 1..6 read left to right
# from the underside: LRC BCLK DIN SD GND 3V3)
BOT += [("SPK AMP", -18.0, 31.3, 0, N, "c", ()), ("1:LRC 2:BCK 3:DIN", -18.0, 32.5, 0, 0.7, "c", ()), ("4:SD 5:G 6:3V3", -18.0, 33.6, 0, 0.7, "c", ()),
        ("5V", -19.52, 36.4, 0, N, "c", ()), ("GND", -22.06, 36.4, 0, N, "c", ())]
BOT += [("MIPI ROBOT NEXTGEN", 24.0, 27.7, 0, 1.0, "c", ()), ("MAIN V4 2S  2026-12", 24.0, 29.4, 0, 0.8, "c", ())]
for i, (name, pins) in enumerate(GPIO_B):
    BOT += [(name, 25.0, -12.6 + 1.2 * i, 0, 0.8, "e", ()), (pins, 17.6, -12.6 + 1.2 * i, 0, 0.8, "e", ())]
BOT_LINES = []

# footprints named by a label instead of their reference (all connectors, switches, modules), or needing none
NO_REF = ("H1", "H2", "H3", "H4", "CN1", "CN2", "CN3", "U4", "U7", "J1", "J2", "J3", "J4", "J6", "J7", "J8", "J9", "J10", "J11", "J12", "J13", "J18",
          "SW1", "SW2", "SW3")
TO_FAB = {"U4": "text", "U7": "all"}          # footprint silk this script replaces: pin names of the IMU, all of the microphone's
MOVED = os.path.join(HERE, "silk_moved.json")  # what an earlier run took off the silkscreen (put back before every run)


def strip_board_graphics():
    """Outline and board-level silkscreen out of the file text (removing drawings through the API
    leaves this KiCad build's board object in a bad state)."""
    text = open(bb.DST, encoding="utf-8").read()
    # With the break-off encoder boards on (add_encoders_v3.py has run) the outline is the panel's, not
    # bb.OUTLINE: it stays, and so does the silkscreen of the encoder boards (everything behind the main
    # board's rear edge, right of the USB tongue). 2026-12-09: a run without this took both away.
    panel = '(property "Reference" "U9"' in text

    def on_panel(blk):
        pts = re.findall(r"\((?:at|start|end|center|mid|xy) ([-\d.]+) ([-\d.]+)", blk)
        return bool(pts) and all(float(x) - bb.OX > 8.0 and float(y) - bb.OY > 31.2 for x, y in pts)

    for head, must in (("\n\t(gr_", '(layer "Edge.Cuts")'), ("\n\t(gr_", '(layer "F.SilkS")'), ("\n\t(gr_", '(layer "B.SilkS")')):
        start = 0
        while True:
            i = text.find(head, start)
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
            keep = panel and ("Edge.Cuts" in must or on_panel(text[i:j]))
            if must in text[i:j] and not keep:
                text = text[:i] + text[j:]
            else:
                start = j
    tmp = os.path.join(HERE, "_silk_tmp.kicad_pcb")
    open(tmp, "w", encoding="utf-8").write(text)
    b = pcbnew.LoadBoard(tmp)
    os.remove(tmp)
    for ext in (".kicad_prl", ".kicad_pro"):
        if os.path.exists(tmp.replace(".kicad_pcb", ext)):
            os.remove(tmp.replace(".kicad_pcb", ext))
    return b


def box_of(item):
    r = item.GetBoundingBox()
    return (mm(r.GetLeft()) - OX, mm(r.GetRight()) - OX, mm(r.GetTop()) - OY, mm(r.GetBottom()) - OY)


def ink_box(t):
    """Box of the strokes of a text. KiCad's own bounding box is a full line height (1.8 x the letter
    height); across the text this takes the letters themselves instead."""
    x0, x1, y0, y1 = box_of(t)
    p = t.GetPosition()
    px, py = mm(p.x) - OX, mm(p.y) - OY
    half = (mm(t.GetTextSize().y) + mm(t.GetTextThickness())) / 2.0
    if abs(t.GetTextAngleDegrees()) % 180 < 45:
        return (x0, x1, py - half, py + half)
    return (px - half, px + half, y0, y1)


def style(t, size, layer, ang):
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(max(size, 0.8))))         # 0.7 = narrow letters, still 0.8 high
    t.SetTextThickness(MM(0.18 if size >= 1.0 else 0.15))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
    t.SetItalic(False)
    t.SetBold(False)
    t.SetMirrored(layer == B)
    t.SetTextAngleDegrees(ang)


def move_to(t, x, y, anchor):
    """Put the text so that the named point of its box is at (x, y); returns the box."""
    t.SetPosition(P(x, y))
    x0, x1, y0, y1 = ink_box(t)
    dx = (x - x0) if "w" in anchor else (x - x1) if "e" in anchor else x - (x0 + x1) / 2.0
    dy = (y - y0) if "n" in anchor else (y - y1) if "s" in anchor else y - (y0 + y1) / 2.0
    t.SetPosition(P(x + dx, y + dy))
    return ink_box(t)


class Space:
    """What a text on one side of the board must stay clear of."""

    def __init__(self, b, side):
        self.rects, self.circles, self.texts = [], [], []
        front = side == F
        for f in b.GetFootprints():
            ref = f.GetReference()
            on_side = (f.GetLayer() == pcbnew.F_Cu) == front
            for q in f.Pads():
                tht = q.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
                if not (tht or on_side):
                    continue
                x0, x1, y0, y1 = box_of(q)
                if ref in bb.HOLES:                       # screw head on top, deck post underneath
                    self.circles.append(((x0 + x1) / 2.0, (y0 + y1) / 2.0, 2.75 if front else 3.4, ref))
                else:
                    self.rects.append((x0 - 0.05, x1 + 0.05, y0 - 0.05, y1 + 0.05, "pad of " + ref))
            if not on_side or ref in bb.HOLES:
                continue
            if ref == "U2":
                bx, by, a = bb.PLACE["U2"]
                self.rects.append(bb.placed_box(bb.BODY["U2"], bx, by, a) + (ref,))
                continue
            if ref == "CN1":
                bx, by, _ = bb.BOTTOM[ref]
                w, h = bb.BOTTOM_BODY[ref]
                self.rects.append((bx - w / 2.0, bx + w / 2.0, by - h / 2.0, by + h / 2.0, ref))
                continue
            crt = [g for g in f.GraphicalItems() if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd)]
            if crt:
                bs = [box_of(g) for g in crt]
                self.rects.append((min(k[0] for k in bs), max(k[1] for k in bs), min(k[2] for k in bs), max(k[3] for k in bs), ref))
            else:                                         # the IMU socket: the strip of plastic round its pins
                bs = [box_of(q) for q in f.Pads()]
                self.rects.append((min(k[0] for k in bs) - 0.5, max(k[1] for k in bs) + 0.5, min(k[2] for k in bs) - 0.5,
                                   max(k[3] for k in bs) + 0.5, ref + " socket"))
        pts = []
        for it in bb.outline_items():
            if it[0] == "L":
                pts.append(it[1])
            else:
                pts += [it[1], it[2]]
        self.poly = pts

    def edge_ok(self, box, gap=EDGE_GAP):
        x0, x1, y0, y1 = box
        n = len(self.poly)
        for px, py in ((x0, y0), (x1, y0), (x0, y1), (x1, y1), ((x0 + x1) / 2.0, (y0 + y1) / 2.0)):
            inside = False
            for i in range(n):
                (ax, ay), (cx, cy) = self.poly[i], self.poly[(i + 1) % n]
                if (ay > py) != (cy > py) and px < ax + (py - ay) * (cx - ax) / (cy - ay):
                    inside = not inside
                # distance from the point to this piece of the edge
                vx, vy = cx - ax, cy - ay
                k = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy)))
                if math.hypot(px - ax - k * vx, py - ay - k * vy) < gap:
                    return False
            if not inside:
                return False
        return True

    def hit(self, box, under=(), gap=0.1):
        x0, x1, y0, y1 = box
        if not self.edge_ok(box):
            return "board edge"
        for a0, a1, c0, c1, name in self.rects:
            if name in under:
                continue
            g = 0.0 if name.startswith("pad") else gap * 0.5
            if x0 < a1 + g and a0 - g < x1 and y0 < c1 + g and c0 - g < y1:
                return name
        for cx, cy, r, name in self.circles:
            if math.hypot(cx - max(x0, min(cx, x1)), cy - max(y0, min(cy, y1))) < r:
                return "screw " + name
        for a0, a1, c0, c1, name in self.texts:
            if x0 < a1 + gap and a0 - gap < x1 and y0 < c1 + gap and c0 - gap < y1:
                return "text " + name
        return None


def main():
    b = strip_board_graphics()
    if not any(f.GetReference() == "U9" for f in b.GetFootprints()):       # with the encoder boards on, the outline stays
        bb.draw_outline(b)
    tb = b.GetTitleBlock()
    tb.SetTitle("MIPI Robot NextGen - main board")
    tb.SetRevision("3.0")
    tb.SetDate("2026-11-28")
    fps = {f.GetReference(): f for f in b.GetFootprints()}

    # footprint silk an earlier run moved to the fab layer comes back first, so that every run starts the same
    import json
    silk_of = {pcbnew.F_Fab: F, pcbnew.B_Fab: B}
    fab_of = {F: pcbnew.F_Fab, B: pcbnew.B_Fab}
    before = set(json.load(open(MOVED))) if os.path.exists(MOVED) else set()
    for f in fps.values():
        for g in f.GraphicalItems():
            if g.m_Uuid.AsString() in before and g.GetLayer() in silk_of:
                g.SetLayer(silk_of[g.GetLayer()])
    moved_ids, moved = [], {}

    def to_fab(ref, g):
        g.SetLayer(fab_of[g.GetLayer()])
        moved_ids.append(g.m_Uuid.AsString())
        moved[ref] = moved.get(ref, 0) + 1

    # footprint silk that is replaced by the labels below
    for ref, what in TO_FAB.items():
        for g in list(fps[ref].GraphicalItems()):
            if g.GetLayer() == F and g.GetClass() != "PCB_FIELD" and (what == "all" or g.GetClass() in ("PCB_TEXT", "PCB_TEXTBOX")):
                to_fab(ref, g)
    for ref in [r for r in ("CN1", "CN2", "CN3") if r in fps]:                 # their own terminal names would sit under the labels written here
        for g in list(fps[ref].GraphicalItems()):
            if g.GetLayer() == B and g.GetClass() in ("PCB_TEXT", "PCB_TEXTBOX"):
                to_fab(ref, g)

    space = {F: Space(b, F), B: Space(b, B)}

    # the frame of the logic buck module runs across its own solder pads: redrawn here with gaps at the pads
    for g in (list(fps["CN1"].GraphicalItems()) if "CN1" in fps else []):
        if g.GetLayer() == B and g.GetClass() == "PCB_SHAPE" and g.GetShape() == pcbnew.SHAPE_T_RECT:
            x0, x1, y0, y1 = box_of(g)
            w = mm(g.GetWidth())
            x0, x1, y0, y1 = x0 + w / 2.0, x1 - w / 2.0, y0 + w / 2.0, y1 - w / 2.0
            to_fab("CN1", g)
            pads = [k for k in space[B].rects if k[4] == "pad of CN1"]
            for ax, ay, cx, cy in ((x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)):
                n = int(round(math.hypot(cx - ax, cy - ay) / 0.1))
                run = None
                for i in range(n + 1):
                    px, py = ax + (cx - ax) * i / n, ay + (cy - ay) * i / n
                    free = not any(k[0] - 0.2 < px < k[1] + 0.2 and k[2] - 0.2 < py < k[3] + 0.2 for k in pads)
                    if free and run is None:
                        run = (px, py)
                    if run is not None and (not free or i == n):
                        s = pcbnew.PCB_SHAPE(b)
                        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
                        s.SetStart(P(*run))
                        s.SetEnd(P(px, py))
                        s.SetLayer(B)
                        s.SetWidth(MM(0.12))
                        b.Add(s)
                        run = None
    problems = []
    for layer, labels, lines in ((F, TOP, TOP_LINES), (B, BOT, BOT_LINES)):
        for text, x, y, ang, size, anchor, under in labels:
            t = pcbnew.PCB_TEXT(b)
            t.SetText(text)
            style(t, size, layer, ang)
            box = move_to(t, x, y, anchor)
            why = space[layer].hit(box, under)
            if why:
                problems.append("%s '%s' at (%.1f, %.1f) box %.2f..%.2f / %.2f..%.2f: %s" % (
                    "top" if layer == F else "bottom", text, x, y, box[0], box[1], box[2], box[3], why))
            space[layer].texts.append(box + (text,))
            b.Add(t)
        for x0, y0, x1, y1, w, dashed in lines:
            n = max(1, int(round(math.hypot(x1 - x0, y1 - y0) / 1.6))) if dashed else 1      # dashes: 1 mm on, 0.6 off
            for i in range(n):
                k0, k1 = i / float(n), (i + (1.0 / 1.6 if dashed else 1.0)) / float(n)
                s = pcbnew.PCB_SHAPE(b)
                s.SetShape(pcbnew.SHAPE_T_SEGMENT)
                s.SetStart(P(x0 + (x1 - x0) * k0, y0 + (y1 - y0) * k0))
                s.SetEnd(P(x0 + (x1 - x0) * k1, y0 + (y1 - y0) * k1))
                s.SetLayer(layer)
                s.SetWidth(MM(w))
                b.Add(s)
            space[layer].texts.append((min(x0, x1) - w, max(x0, x1) + w, min(y0, y1) - w, max(y0, y1) + w, "line"))

    # reference designators: big parts first, each at the first free spot next to its own outline
    hidden, shown = [], []
    order = sorted(fps, key=lambda r: (r[0] not in "JUQDS", r))
    for ref in order:
        f = fps[ref]
        r = f.Reference()
        f.Value().SetVisible(False)
        layer = F if f.GetLayer() == pcbnew.F_Cu else B
        if ref in NO_REF:
            r.SetVisible(False)
            continue
        own = [k for k in space[layer].rects if k[4] == ref]
        if not own:
            r.SetVisible(False)
            hidden.append(ref)
            continue
        x0, x1, y0, y1, _ = own[0]
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        r.SetVisible(True)
        g = 0.2
        cands = [(cx, y0 - g, 0, "s"), (cx, y1 + g, 0, "n"), (x1 + g, cy, 0, "w"), (x0 - g, cy, 0, "e"),
                 (x1 + g, cy, 90, "w"), (x0 - g, cy, 90, "e"),
                 (x0, y0 - g, 0, "sw"), (x1, y0 - g, 0, "se"), (x0, y1 + g, 0, "nw"), (x1, y1 + g, 0, "ne")]
        done = False
        for x, y, ang, anchor in cands:
            style(r, 0.8, layer, ang)
            box = move_to(r, x, y, anchor)
            if not space[layer].hit(box):
                space[layer].texts.append(box + (ref,))
                shown.append(ref)
                done = True
                break
        if not done:
            r.SetVisible(False)
            hidden.append(ref)

    # footprint silk that hangs over the board edge (the bodies of the lying connectors) or runs through a
    # label (the pin-1 frames of those connectors, the rear line of the IMU socket) goes to the fab layer
    for ref, f in fps.items():
        layer = F if f.GetLayer() == pcbnew.F_Cu else B
        for g in list(f.GraphicalItems()):
            if g.GetLayer() != layer or g.GetClass() != "PCB_SHAPE":
                continue
            x0, x1, y0, y1 = box_of(g)
            if g.GetShape() == pcbnew.SHAPE_T_RECT:          # a frame: only its four sides count, not what it encloses
                w = 0.07
                sides = [(x0, x1, y0, y0 + 2 * w), (x0, x1, y1 - 2 * w, y1), (x0, x0 + 2 * w, y0, y1), (x1 - 2 * w, x1, y0, y1)]
            else:
                sides = [(x0, x1, y0, y1)]
            off = not space[layer].edge_ok((x0, x1, y0, y1), 0.15)
            cut = any(s0 < a1 and a0 < s1 and u0 < c1 and c0 < u1 for s0, s1, u0, u1 in sides for a0, a1, c0, c1, _ in space[layer].texts)
            if off or cut:
                to_fab(ref, g)
    json.dump(moved_ids, open(MOVED, "w"))
    print("footprint silk moved to the fab layer (replaced, over the edge or under a label): %s" % " ".join("%s:%d" % k for k in sorted(moved.items())))

    b.SetFileName(bb.DST)
    pcbnew.SaveBoard(bb.DST, b)
    bb.write_project_rules()                   # saving a board that was loaded from another file resets the project rules
    print("outline: %d pieces, corner radii %s" % (len(bb.outline_items()), bb.FILLET))
    print("labels: %d top, %d bottom | reference designators shown %d, hidden %d: %s" % (
        len(TOP), len(BOT), len(shown), len(hidden), " ".join(sorted(hidden))))
    for p in problems:
        print("  !! " + p)
    rep = fin.drc(refill=True)
    kinds = {}
    for v in rep.get("violations", []):
        k = (v.get("severity"), v.get("type"))
        kinds[k] = kinds.get(k, 0) + 1
    print("DRC: %d unconnected, %d schematic parity | %s" % (
        len(rep.get("unconnected_items", [])), len(rep.get("schematic_parity", [])),
        ", ".join("%s %s %d" % (s, t, n) for (s, t), n in sorted(kinds.items()))))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
