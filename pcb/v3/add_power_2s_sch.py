"""Schematic part of the 2S power change (parts and nets come from power_2s.py). Plain python, no KiCad needed:

    python add_power_2s_sch.py

What it does to MIPI_Nextgen_v3.kicad_sch:
  * sheet becomes A2; the four new converters are drawn to the right of the old sheet area, every pin
    carries a net label (no wires to draw)
  * the two buck modules CN1 / CN2 are removed
  * Q1's output and the battery divider R24 move from +12V to the new net VBAT_SW (switched battery);
    +12V is now only the boost output for the motor drivers
  * the VBUS pins of the USB-C socket leave +5V and become the net VBUS (charger input)
"""
import os
import re
import sys
import uuid as uuidlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import power_2s as pw

SCH = os.path.join(HERE, "MIPI_Nextgen_v3.kicad_sch")
ROOT_PATH = "/ff3e354e-1086-4269-8dde-b7f7a105b051"
BLOCKS = [("U13", "12 V BOOST for the motor drivers (TPS61088): VBAT_SW 6.0-8.4 V -> +12V", 315.0, 20.0),
          ("U16", "LOGIC BUCK (parts of the MP1584EN module): VBAT_SW -> +5V", 315.0, 215.0)]
BLOCK_OF = {}        # ref -> index in BLOCKS, by order in power_2s.PARTS


def u():
    return str(uuidlib.uuid4())


def r(v):
    return round(v, 4)


FONT = "(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n%s\t\t\t)"


def lib_prop(name, value, x, y, hide):
    return '\t\t\t(property "%s" "%s"\n\t\t\t\t(at %s %s 0)\n\t\t\t\t%s\n\t\t\t)\n' % (
        name, value, x, y, FONT % ("\t\t\t\t(hide yes)\n" if hide else ""))


def lib_pin(num, name, x, y, ang, length=2.54):
    f = "(effects\n\t\t\t\t\t\t\t(font\n\t\t\t\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t\t\t\t)\n\t\t\t\t\t\t)"
    return ('\t\t\t\t(pin passive line\n\t\t\t\t\t(at %s %s %d)\n\t\t\t\t\t(length %s)\n\t\t\t\t\t(name "%s"\n\t\t\t\t\t\t%s\n\t\t\t\t\t)\n'
            '\t\t\t\t\t(number "%s"\n\t\t\t\t\t\t%s\n\t\t\t\t\t)\n\t\t\t\t)\n' % (r(x), r(y), ang, length, name, f, num, f))


def lib_symbol(name, prefix, pins, box, footprint="", show_names=True):
    """pins: [(number, name, x, y, angle)], box: (x0, y0, x1, y1)."""
    s = '\t\t(symbol "MIPI:%s"\n' % name
    if not show_names:
        s += "\t\t\t(pin_numbers\n\t\t\t\t(hide yes)\n\t\t\t)\n"
    s += "\t\t\t(pin_names\n\t\t\t\t(offset %s)\n\t\t\t)\n" % (1.016 if show_names else 0)
    s += "\t\t\t(exclude_from_sim no)\n\t\t\t(in_bom yes)\n\t\t\t(on_board yes)\n"
    s += lib_prop("Reference", prefix, box[0], box[3] + 1.27, False)
    s += lib_prop("Value", name, box[0], box[1] - 1.27, False)
    s += lib_prop("Footprint", footprint, 0, 0, True)
    s += lib_prop("Datasheet", "", 0, 0, True)
    s += lib_prop("Description", name, 0, 0, True)
    s += ('\t\t\t(symbol "%s_0_1"\n\t\t\t\t(rectangle\n\t\t\t\t\t(start %s %s)\n\t\t\t\t\t(end %s %s)\n\t\t\t\t\t(stroke\n'
          '\t\t\t\t\t\t(width 0.254)\n\t\t\t\t\t\t(type default)\n\t\t\t\t\t)\n\t\t\t\t\t(fill\n\t\t\t\t\t\t(type %s)\n\t\t\t\t\t)\n\t\t\t\t)\n\t\t\t)\n'
          % (name, box[0], box[1], box[2], box[3], "background" if show_names else "none"))
    s += '\t\t\t(symbol "%s_1_1"\n' % name
    for num, pname, x, y, ang in pins:
        s += lib_pin(num, pname, x, y, ang, 2.54 if show_names else 1.27)
    s += "\t\t\t)\n\t\t\t(embedded_fonts no)\n\t\t)\n"
    return s


def ic_geometry(kind):
    """[(number, name, x, y, angle)] in symbol coordinates (y up) and the body box."""
    _, left, right = pw.ICS[kind]
    n = max(len(left), len(right))
    top = (n - 1) / 2.0 * 2.54
    pins = [(num, name, -15.24, top - i * 2.54, 0) for i, (num, name) in enumerate(left)]
    pins += [(num, name, 15.24, top - i * 2.54, 180) for i, (num, name) in enumerate(right)]
    return pins, (-12.7, -top - 2.54, 12.7, top + 2.54)


def placed_prop(name, value, x, y, ang, hide):
    return ('\t\t(property "%s" "%s"\n\t\t\t(at %s %s %d)\n%s\t\t\t(show_name no)\n\t\t\t(do_not_autoplace no)\n'
            '\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n'
            % (name, value, r(x), r(y), ang, "\t\t\t(hide yes)\n" if hide else ""))


def placed_symbol(lib_id, ref, value, footprint, desc, x, y, pin_numbers, ref_at, val_at):
    s = ('\n\t(symbol\n\t\t(lib_id "%s")\n\t\t(at %s %s 0)\n\t\t(unit 1)\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n'
         '\t\t(on_board yes)\n\t\t(dnp no)\n\t\t(uuid "%s")\n' % (lib_id, r(x), r(y), u()))
    s += placed_prop("Reference", ref, ref_at[0], ref_at[1], ref_at[2], False)
    s += placed_prop("Value", value, val_at[0], val_at[1], val_at[2], False)
    s += placed_prop("Footprint", footprint, x, y, 0, True)
    s += placed_prop("Datasheet", "", x, y, 0, True)
    s += placed_prop("Description", desc, x, y, 0, True)
    for num in pin_numbers:
        s += '\t\t(pin "%s"\n\t\t\t(uuid "%s")\n\t\t)\n' % (num, u())
    s += ('\t\t(instances\n\t\t\t(project "MIPI_Nextgen_v3"\n\t\t\t\t(path "%s"\n\t\t\t\t\t(reference "%s")\n\t\t\t\t\t(unit 1)\n'
          '\t\t\t\t)\n\t\t\t)\n\t\t)\n\t)' % (ROOT_PATH, ref))
    return s


def net_label(net, x, y, ang):
    """Local label for "/NAME" nets, global label for the power nets."""
    if net.startswith("/"):
        just = "right bottom" if ang in (180, 270) else "left bottom"
        return ('\n\t(label "%s"\n\t\t(at %s %s %d)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n'
                '\t\t\t(justify %s)\n\t\t)\n\t\t(uuid "%s")\n\t)' % (net[1:], r(x), r(y), ang, just, u()))
    just = "right" if ang in (180, 270) else "left"
    return ('\n\t(global_label "%s"\n\t\t(shape passive)\n\t\t(at %s %s %d)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n'
            '\t\t\t)\n\t\t\t(justify %s)\n\t\t)\n\t\t(uuid "%s")\n\t\t(property "Intersheetrefs" "${INTERSHEET_REFS}"\n'
            '\t\t\t(at %s %s 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t\t(hide yes)\n\t\t\t)\n\t\t)\n\t)'
            % (net, r(x), r(y), ang, just, u(), r(x), r(y)))


def no_connect(x, y):
    return '\n\t(no_connect\n\t\t(at %s %s)\n\t\t(uuid "%s")\n\t)' % (r(x), r(y), u())


def note(text, x, y, size=1.27):
    return ('\n\t(text "%s"\n\t\t(exclude_from_sim no)\n\t\t(at %s %s 0)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size %s %s)\n'
            '\t\t\t)\n\t\t\t(justify left bottom)\n\t\t)\n\t\t(uuid "%s")\n\t)' % (text, r(x), r(y), size, size, u()))


def symbol_span(text, ref):
    for m in re.finditer(r'\n\t\(symbol\n\t\t\(lib_id "([^"]+)"\)(.*?)\n\t\)', text, re.S):
        if re.search(r'\(property "Reference" "%s"' % re.escape(ref), m.group(2)):
            return m.start(), m.end(), m.group(0)
    raise KeyError(ref)


def main():
    sch = open(SCH, encoding="utf-8").read()
    if '"MIPI:TPS61088"' in sch:
        print("schematic already has the 2S power section")
        return 0
    add = []
    libs = ""
    # ---- library symbols ----
    for kind, (fp, left, right) in pw.ICS.items():
        pins, box = ic_geometry(kind)
        libs += lib_symbol(kind, "U", pins, box, fp)
    for kind, (prefix, n1, n2) in pw.TWO_PIN.items():
        libs += lib_symbol(kind, prefix, [("1", n1, 0, 3.81, 270), ("2", n2, 0, -3.81, 90)], (-1.524, -2.54, 1.524, 2.54),
                           show_names=False)
    i = sch.index("\n\t(lib_symbols") + len("\n\t(lib_symbols")
    sch = sch[:i] + "\n" + libs.rstrip("\n") + sch[i:]

    # ---- the four blocks ----
    block = -1
    slot = {}
    for ref, (kind, value, fp, pins, bom) in pw.PARTS.items():
        if kind in pw.ICS:
            block += 1
            assert BLOCKS[block][0] == ref
            _, title, X0, Y0 = BLOCKS[block]
            add.append(note(title, X0, Y0, 2.0))
            x, y = X0 + 32.0 * 1.27 / 1.27, Y0 + 45.72
            x, y = round(x / 1.27) * 1.27, round(y / 1.27) * 1.27
            geo, box = ic_geometry(kind)
            add.append(placed_symbol("MIPI:" + kind, ref, value, pw.ICS[kind][0], bom, x, y, [g[0] for g in geo],
                                     (x - 12.7, y - box[3] - 1.9, 0), (x + 2.0, y - box[3] - 1.9, 0)))
            for num, name, px, py, ang in geo:
                sx, sy = x + px, y - py
                if num in pins:
                    add.append(net_label(pins[num], sx, sy, 180 if px < 0 else 0))
                else:
                    assert num in pw.NC.get(ref, []), (ref, num)
                    add.append(no_connect(sx, sy))
            slot[block] = 0
            continue
        _, title, X0, Y0 = BLOCKS[block]
        k = slot[block]
        slot[block] += 1
        x = round((X0 + 67.31 + (k % 7) * 8.89) / 1.27) * 1.27
        y = round((Y0 + 27.94 + (k // 7) * 50.8) / 1.27) * 1.27
        lib_id = {"R": "Device:R", "C": "Device:C"}.get(kind, "MIPI:" + kind)
        desc = {"R": "Resistor", "C": "Unpolarized capacitor", "L": "Inductor", "LED": "LED", "D": "Diode"}[kind]
        add.append(placed_symbol(lib_id, ref, value, fp, bom, x, y, ["1", "2"], (x + 2.3, y - 1.0, 90), (x + 4.1, y - 1.0, 90)))
        add.append(net_label(pins["1"], x, y - 3.81, 90))
        add.append(net_label(pins["2"], x, y + 3.81, 270))
    add.append(note("2S pack (2 x 18650, 6.0-8.4 V, protected, charged outside the robot). VBAT = battery terminal, VBAT_SW = after the switch Q1: boost U13, servo module CN2, logic buck U16.",
                    315.0, 12.0, 2.0))

    # ---- changes to what was there ----
    # the logic buck module CN1 goes (its parts are on the board now)
    for ref in ("CN1", "#PWR48", "#PWR51"):
        a, b, _ = symbol_span(sch, ref)
        sch = sch[:a] + sch[b:]
    # the servo module's input, Q1's output and the battery divider leave +12V for VBAT_SW
    for ref, net in (("#PWR0106", "/VBAT_SW"), ("#PWR0100", "/VBAT_SW"), ("#PWR121", "/VBAT_SW")):
        a, b, blk = symbol_span(sch, ref)
        m = re.search(r'\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\)', blk)
        sch = sch[:a] + sch[b:]
        add.append(net_label(net, float(m.group(1)), float(m.group(2)), 0))
    sch = sch.replace('(paper "A4")', '(paper "A2")', 1)
    sch = sch.replace("Battery sense (after the switch): V(IO3) = V(+12V) x 22/122, 12.6 V -> 2.27 V",
                      "Battery sense (after the switch): V(IO3) = V(VBAT_SW) x 22/122, 8.4 V -> 1.51 V, 6.0 V -> 1.08 V")
    i = sch.rindex("\n\t(sheet_instances") if "\n\t(sheet_instances" in sch else sch.rindex("\n)")
    sch = sch[:i] + "".join(add) + sch[i:]
    open(SCH, "w", encoding="utf-8", newline="\n").write(sch)
    print("schematic: %d parts added (boost, logic buck); CN1 removed; VBAT_SW net made" % len(pw.PARTS))
    return 0


if __name__ == "__main__":
    sys.exit(main())
