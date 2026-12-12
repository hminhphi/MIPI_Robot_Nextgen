"""Schematic part of the v3.2 power change (user's decisions 2026-12-12). Plain python:

    python power_modules_v32_sch.py

  * the loose MP1584EN 5 V buck (U16, L4, D3, D4, C48-C53, R40-R43) and the AMS1117 (U1) go
  * 3V3 now comes from a whole MP1584EN 3.3 V module CN3, fed through two Schottky diodes:
    D5 from VBAT_SW (battery after the switch) and D6 from VBUS (USB only, no battery) -> /3V3_IN
  * there is no +5V rail any more: speaker amp U8, RGB LED D1 and their caps move to +3.3V,
    the USB VBUS pins become the net VBUS (with C2), UART J8 pin 1 is left unconnected (TX, RX, GND only)
  * servo module CN2 becomes the FlyingRC 5A BEC (6.9 V jumper), same pin numbers as the SY8205
  * encoder jacks J2/J3 -> JST GH 1.25 vertical SMD, motor jacks J10/J11 -> 2.54 mm 1x03 headers
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from add_power_2s_sch import placed_symbol, net_label, no_connect, note  # noqa: E402

SCH = os.path.join(HERE, "MIPI_Nextgen_v3.kicad_sch")
DROP = {"U1", "U16", "L4", "D3", "D4", "C48", "C49", "C50", "C51", "C52", "C53", "R40", "R41", "R42", "R43"}
BLOCK = (310.0, 205.0, 480.0, 330.0)          # where add_power_2s_sch.py drew the U16 block
FOOTPRINT = {
    "CN2": "MIPI:Module_FlyingRC_BEC5A_29x18",
    "J2": "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical",
    "J3": "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical",
    "J10": "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
    "J11": "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
}
VALUE = {"CN2": "FlyingRC_BEC5A_6V9"}


def top_items(text):
    """(start, end, kind) of every item one level inside the root (kicad_sch ...)."""
    out, depth, i, start, instr = [], 0, 0, None, False
    while i < len(text):
        c = text[i]
        if instr:
            if c == "\\":
                i += 2
                continue
            if c == '"':
                instr = False
        elif c == '"':
            instr = True
        elif c == "(":
            depth += 1
            if depth == 2:
                start = i
        elif c == ")":
            if depth == 2:
                kind = re.match(r"\(([a-z_]+)", text[start:start + 40]).group(1)
                out.append((start, i + 1, kind))
            depth -= 1
        i += 1
    return out


def at_of(item):
    m = re.search(r"\(at ([-\d.]+) ([-\d.]+)", item)
    return (float(m.group(1)), float(m.group(2))) if m else (None, None)


def ref_of(item):
    m = re.search(r'\(property "Reference" "([^"]*)"', item)
    return m.group(1) if m else None


def main():
    s = open(SCH, encoding="utf-8").read()
    if "FlyingRC_BEC5A" in s:
        print("schematic already has the v3.2 power change")
        return 0
    cut = []            # spans to delete
    edits = []          # (start, end, new_text)
    add = []
    for a, b, kind in top_items(s):
        item = s[a:b]
        x, y = at_of(item)
        if kind == "symbol":
            ref = ref_of(item)
            if ref in DROP:
                cut.append((a, b))
                continue
            val = re.search(r'\(property "Value" "([^"]*)"', item).group(1)
            new = item
            if val == "+5V":
                if ref == "#PWR22" or ref == "#PWR3":          # USB VBUS pins, and C2 + the old AMS1117 input
                    cut.append((a, b))
                    add.append(net_label("/VBUS", x, y, 0))
                    continue
                if ref == "#PWR33":                            # UART J8 pin 1
                    cut.append((a, b))
                    add.append(no_connect(x, y))
                    continue
                new = new.replace('(lib_id "power:+5V")', '(lib_id "power:+3.3V")', 1)
                new = new.replace('(property "Value" "+5V"', '(property "Value" "+3.3V"', 1)
            if ref in FOOTPRINT:
                new = re.sub(r'\(property "Footprint" "[^"]*"', '(property "Footprint" "%s"' % FOOTPRINT[ref], new, 1)
            if ref in VALUE:
                new = re.sub(r'\(property "Value" "[^"]*"', '(property "Value" "%s"' % VALUE[ref], new, 1)
            if new != item:
                edits.append((a, b, new))
        elif kind in ("label", "global_label", "no_connect", "text") and x is not None:
            if BLOCK[0] <= x <= BLOCK[2] and BLOCK[1] <= y <= BLOCK[3]:
                cut.append((a, b))
    # ---- new parts in the freed block area ----
    X0, Y0 = 320.04, 228.6
    add.append(note("3V3 LOGIC: MP1584EN 3.3 V module CN3 (whole module, pads only), fed from VBAT_SW or from USB VBUS through D5 / D6. No 5 V rail.",
                    315.0, 215.0, 2.0))
    cx, cy = X0 + 20.32, Y0 + 12.7
    add.append(placed_symbol("usini_sensors:CN3903", "CN3", "MP1584EN_3V3_MODULE", "MIPI:Module_MP1584_3V3_22x17_SMD",
                             "MP1584EN fixed 3.3 V module 22.5 x 17.2, soldered flat under the board (Kapton between)",
                             cx, cy, ["1", "2", "3", "4"], (cx, cy - 6.0, 0), (cx, cy - 4.2, 0)))
    for num, net, px, py, ang in (("2", "/3V3_IN", -8.89, 2.54, 180), ("1", "GND", -8.89, -1.27, 180),
                                  ("4", "+3.3V", 7.62, 2.54, 0), ("3", "GND", 7.62, -1.27, 0)):
        add.append(net_label(net, cx + px, cy - py, ang))
    for i, (ref, anode) in enumerate((("D5", "/VBAT_SW"), ("D6", "/VBUS"))):
        x, y = X0 + 50.8 + i * 10.16, Y0 + 12.7
        add.append(placed_symbol("MIPI:D", ref, "B5819W", "Diode_SMD:D_SOD-123",
                                 "Schottky 1 A 40 V, OR-ing into the 3V3 module input", x, y, ["1", "2"],
                                 (x + 2.3, y - 1.0, 90), (x + 4.1, y - 1.0, 90)))
        add.append(net_label("/3V3_IN", x, y - 3.81, 90))       # pin 1 = cathode
        add.append(net_label(anode, x, y + 3.81, 270))           # pin 2 = anode
    # ---- apply (back to front) ----
    for a, b, new in sorted(edits, reverse=True):
        s = s[:a] + new + s[b:]
    # recompute cut spans on the edited text by content (edits never touch cut items)
    s_orig = open(SCH, encoding="utf-8").read()
    pieces = [s_orig[a:b] for a, b in cut]
    for p in pieces:
        k = s.find(p)
        assert k >= 0
        j = k
        while j > 0 and s[j - 1] in "\t":
            j -= 1
        if j > 0 and s[j - 1] == "\n":
            j -= 1
        s = s[:j] + s[k + len(p):]
    i = s.rindex("\n\t(sheet_instances") if "\n\t(sheet_instances" in s else s.rindex("\n)")
    s = s[:i] + "".join(add) + s[i:]
    s = s.replace("V(IO3) = V(VBAT_SW)", "V(IO3) = V(VBAT_SW)")
    open(SCH, "w", encoding="utf-8", newline="\n").write(s)
    print("removed %d items, edited %d symbols, added CN3 D5 D6" % (len(cut), len(edits)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
