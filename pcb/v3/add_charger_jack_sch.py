"""Charger jack J18 (user's request 2026-12-12). Plain python:

    python add_charger_jack_sch.py

A 1x02 2.54 mm header that feeds an external 2S charger board (5 V in, 8.4 V out) sitting under a servo:
  pin 1 = VBUS  (USB-C 5 V, shared with flashing: only VBUS/GND are tapped, D+/D- are untouched)
  pin 2 = GND
The charger's 8.4 V output goes straight to the battery terminal J9 together with the pack leads
(J9 is before the power switch Q1, so the pack charges with the robot off). User's choice 2026-12-12:
a VBAT pin on the jack would need a 43 mm trace across the board.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from add_power_2s_sch import placed_symbol, net_label, note  # noqa: E402

SCH = os.path.join(HERE, "MIPI_Nextgen_v3.kicad_sch")


def main():
    s = open(SCH, encoding="utf-8").read()
    if '(property "Reference" "J18"' in s:
        print("schematic already has J18")
        return 0
    x, y = 355.6, 269.24
    add = [note("CHARGER JACK J18: feeds an external 2S charger board (5 V in -> 8.4 V CC/CV out) under a servo. "
                "1 VBUS, 2 GND. Charger output -> battery terminal J9 with the pack leads. Flash + charge together: use a >= 2 A USB port.",
                315.0, 258.0, 2.0)]
    add.append(placed_symbol("Connector:Conn_01x02_Socket", "J18", "Charger", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
                             "Charger jack: 1 VBUS, 2 GND (charger out -> J9)", x, y, ["1", "2"],
                             (x, y - 5.5, 0), (x, y + 5.5, 0)))
    for pin, net, dy in (("1", "/VBUS", 0.0), ("2", "GND", 2.54)):
        add.append(net_label(net, x - 5.08, y + dy, 180))
    i = s.rindex("\n\t(sheet_instances") if "\n\t(sheet_instances" in s else s.rindex("\n)")
    s = s[:i] + "".join(add) + s[i:]
    open(SCH, "w", encoding="utf-8", newline="\n").write(s)
    print("added J18 charger jack")
    return 0


if __name__ == "__main__":
    sys.exit(main())
