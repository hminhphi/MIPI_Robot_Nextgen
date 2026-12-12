"""Power section for the 2S (2 x 18650, 6.0-8.4 V) battery: parts and nets, shared by the schematic
script (add_power_2s_sch.py) and the board scripts.

    J9 battery --/VBAT--+-- Q1 (switch) --/VBAT_SW--+-- U13 TPS61088 boost --> +12V (two DRV8313)
                        |                           +-- U15 SY8205 buck    --> +6V_SERVO (set 7.4 V)
    J1 USB-C --/VBUS--> U14 IP2326 (2S boost charger, on the battery side of the switch)
                                                    +-- U16 MP1584EN buck  --> +5V
                                                    +-- R24/R25 divider    --> IO3 (battery voltage)

Net names starting with "/" are local labels of the root sheet; the others are global (power) nets.
Sources of the values: TPS61088-Q1 datasheet SLVSE52A, IP2326 datasheet V1.6 / V1.11, Silergy AN_SY8205 Rev 0.4,
MPS MP1584 datasheet. Values marked "calc" were computed from the datasheet equations, not copied from a table.
"""

L0630 = "Inductor_SMD:L_Bourns_SRP7028A_7.3x6.6mm"       # takes the 6-7 mm moulded inductors ("0630")
C1206, C0805, C0603 = "Capacitor_SMD:C_1206_3216Metric", "Capacitor_SMD:C_0805_2012Metric", "Capacitor_SMD:C_0603_1608Metric"
R0603, R0805 = "Resistor_SMD:R_0603_1608Metric", "Resistor_SMD:R_0805_2012Metric"

# IC symbols: name -> (footprint, [(pin number, pin name)] left side, [...] right side)
ICS = {
    "TPS61088": ("Package_DFN_QFN:Texas_VQFN-RHL-20",        # no vias in the pad: top-side parts sit right above it
                 [("9", "VIN"), ("2", "EN"), ("1", "VCC"), ("10", "SS"), ("13", "MODE"), ("19", "ILIM"), ("18", "COMP"),
                  ("17", "FB"), ("20", "AGND"), ("11", "NC"), ("12", "NC")],
                 [("4", "SW"), ("5", "SW"), ("6", "SW"), ("7", "SW"), ("3", "FSW"), ("8", "BOOT"), ("14", "VOUT"),
                  ("15", "VOUT"), ("16", "VOUT"), ("21", "PGND")]),
    "IP2326": ("Package_DFN_QFN:VQFN-24-1EP_4x4mm_P0.5mm_EP2.5x2.5mm_ThermalVias",
               [("13", "VIN"), ("12", "EN"), ("1", "DM"), ("2", "DP"), ("3", "VSET"), ("4", "NTC"), ("5", "BAT_STAT"),
                ("6", "LED"), ("7", "TIME_SET"), ("8", "VIN_UVSET"), ("9", "VIN_OVSET"), ("10", "CON_SEL"), ("11", "ISET")],
               [("14", "BST"), ("15", "LX"), ("16", "LX"), ("17", "LX"), ("19", "VSYS"), ("20", "VSYS"), ("21", "VOUT"),
                ("22", "VOUT"), ("23", "VBATM"), ("24", "VBAT_GND"), ("18", "PGND"), ("25", "EP")]),
    "SY8205FCC": ("Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.514x3.2mm_ThermalVias",
                  [("7", "VIN"), ("8", "VIN"), ("3", "EN"), ("4", "SS"), ("6", "VCC")],
                  [("1", "BS"), ("2", "LX"), ("5", "FB"), ("9", "GND")]),
    "MP1584EN": ("Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.62x3.51mm",
                 [("7", "VIN"), ("2", "EN"), ("6", "FREQ"), ("3", "COMP")],
                 [("8", "BST"), ("1", "SW"), ("4", "FB"), ("5", "GND"), ("9", "EP")]),
}

# two-pin symbols drawn as a small box: kind -> (reference prefix, pin 1 name, pin 2 name)
TWO_PIN = {"L": ("L", "1", "2"), "LED": ("D", "K", "A"), "D": ("D", "K", "A")}

# ref -> (kind, value, footprint, {pin: net}, note for the BOM)
PARTS = {
    # ---------------- 12 V boost for the motor drivers: TPS61088, about 530 kHz, 12.04 V ----------------
    "U13": ("TPS61088", "TPS61088RHLR", None,
            {"9": "/VBAT_SW", "2": "/BST_EN", "1": "/BST_VCC", "10": "/BST_SS", "19": "/BST_ILIM", "18": "/BST_COMP",
             "17": "/BST_FB", "20": "GND", "11": "GND", "12": "GND", "4": "/BST_SW", "5": "/BST_SW", "6": "/BST_SW",
             "7": "/BST_SW", "3": "/BST_FSW", "8": "/BST_BOOT", "14": "+12V", "15": "+12V", "16": "+12V", "21": "GND"},
            "Boost 2S -> 12 V. MODE (13) open = PFM"),
    "L1": ("L", "2.2uH", L0630, {"1": "/VBAT_SW", "2": "/BST_SW"}, "moulded 0630, Isat >= 10 A, DCR <= 15 mOhm"),
    "C21": ("C", "22uF", C1206, {"1": "/VBAT_SW", "2": "GND"}, "25 V X5R/X7R"),
    "C22": ("C", "22uF", C1206, {"1": "/VBAT_SW", "2": "GND"}, "25 V X5R/X7R"),
    "C23": ("C", "100nF", C0603, {"1": "/VBAT_SW", "2": "GND"}, "at VIN pin 9"),
    "C24": ("C", "4.7uF", C0603, {"1": "/BST_VCC", "2": "GND"}, "VCC (datasheet: 3.3 uF or more)"),
    "C25": ("C", "100nF", C0603, {"1": "/BST_BOOT", "2": "/BST_SW"}, "bootstrap"),
    "C26": ("C", "47nF", C0603, {"1": "/BST_SS", "2": "GND"}, "soft start about 11 ms"),
    "C27": ("C", "22uF", C1206, {"1": "+12V", "2": "GND"}, "25 V X7R"),
    "C28": ("C", "22uF", C1206, {"1": "+12V", "2": "GND"}, "25 V X7R"),
    "C29": ("C", "22uF", C1206, {"1": "+12V", "2": "GND"}, "25 V X7R"),
    "C30": ("C", "1uF", C0603, {"1": "+12V", "2": "GND"}, "25 V, at VOUT pins"),
    "R26": ("R", "301K", R0603, {"1": "/BST_FSW", "2": "/BST_SW"}, "1%, about 530 kHz (calc)"),
    "R27": ("R", "68K", R0603, {"1": "/BST_ILIM", "2": "GND"}, "1%, switch limit about 8 A (550000 / R)"),
    "R28": ("R", "180K", R0603, {"1": "+12V", "2": "/BST_FB"}, "1%, 1.204 V x (1 + 180/20) = 12.04 V"),
    "R29": ("R", "20K", R0603, {"1": "/BST_FB", "2": "GND"}, "1%"),
    "R30": ("R", "20K", R0603, {"1": "/BST_COMP", "2": "/BST_CC"}, "compensation (calc, check on the bench)"),
    "C31": ("C", "4.7nF", C0603, {"1": "/BST_CC", "2": "GND"}, "compensation (calc)"),
    "R31": ("R", "100K", R0603, {"1": "/VBAT_SW", "2": "/BST_EN"}, "EN divider: keeps EN under 4 V at 8.4 V"),
    "R32": ("R", "100K", R0603, {"1": "/BST_EN", "2": "GND"}, "EN divider"),
    # ---------------- 2S charger from USB-C 5 V: IP2326, 1 A into the pack ----------------
    "U14": ("IP2326", "IP2326", None,
            {"13": "/CHG_VIN", "4": "/CHG_NTC", "6": "/CHG_LED", "11": "/CHG_ISET", "14": "/CHG_BST", "15": "/CHG_LX",
             "16": "/CHG_LX", "17": "/CHG_LX", "19": "/CHG_VSYS", "20": "/CHG_VSYS", "21": "/VBAT", "22": "/VBAT",
             "18": "GND", "25": "GND"},
            "2S boost charger. CON_SEL open = 2S, VSET open = 8.4 V, DP/DM open = 5 V input only"),
    "L2": ("L", "2.2uH", "Inductor_SMD:L_Changjiang_FNR5030S", {"1": "/VBUS", "2": "/CHG_LX"}, "moulded 5 x 5 mm (0530), Isat > 5 A, DCR < 25 mOhm"),
    "C32": ("C", "10uF", C0805, {"1": "/VBUS", "2": "GND"}, "25 V"),
    "R33": ("R", "0.5R", R0603, {"1": "/VBUS", "2": "/CHG_VIN"}, "0.47-0.5 Ohm, VIN filter"),
    "C33": ("C", "10uF", C0603, {"1": "/CHG_VIN", "2": "GND"}, "25 V, 0603"),
    "C34": ("C", "100nF", C0603, {"1": "/CHG_BST", "2": "/CHG_LX"}, "bootstrap"),
    "C35": ("C", "22uF", C1206, {"1": "/CHG_VSYS", "2": "GND"}, "25 V, close to pins 19/20"),
    "C36": ("C", "22uF", C1206, {"1": "/CHG_VSYS", "2": "GND"}, "25 V"),
    "C37": ("C", "10uF", C0805, {"1": "/VBAT", "2": "GND"}, "25 V"),
    "C38": ("C", "10uF", C0805, {"1": "/VBAT", "2": "GND"}, "25 V"),
    "R34": ("R", "91K", R0603, {"1": "/CHG_ISET", "2": "GND"}, "1%, charge current 90000 / R = 0.99 A"),
    "R35": ("R", "51K", R0603, {"1": "/CHG_NTC", "2": "GND"}, "no NTC fitted"),
    "R36": ("R", "100R", R0603, {"1": "/CHG_LED", "2": "/CHG_LEDA"}, "charge LED"),
    "D2": ("LED", "CHG", "LED_SMD:LED_0603_1608Metric", {"1": "GND", "2": "/CHG_LEDA"}, "on = charging, off = full, blinking = fault"),
    # ---------------- servo rail: SY8205FCC taken from the user's module, 7.4 V ----------------
    "U15": ("SY8205FCC", "SY8205FCC", None,
            {"7": "/VBAT_SW", "8": "/VBAT_SW", "3": "/SRV_EN", "4": "/SRV_SS", "6": "/SRV_VCC", "1": "/SRV_BS",
             "2": "/SRV_LX", "5": "/SRV_FB", "9": "GND"},
            "from the SY8205 module (top mark AHHxxx)"),
    "L3": ("L", "6.8uH", L0630, {"1": "/SRV_LX", "2": "+6V_SERVO"}, "from the SY8205 module (marked 6R8)"),
    "C39": ("C", "22uF", C1206, {"1": "/VBAT_SW", "2": "GND"}, "25 V"),
    "C40": ("C", "22uF", C1206, {"1": "/VBAT_SW", "2": "GND"}, "25 V"),
    "C41": ("C", "100nF", C0603, {"1": "/SRV_BS", "2": "/SRV_LX"}, "bootstrap"),
    "C42": ("C", "22uF", C1206, {"1": "+6V_SERVO", "2": "GND"}, "16 V or more"),
    "C43": ("C", "22uF", C1206, {"1": "+6V_SERVO", "2": "GND"}, "16 V or more"),
    "C44": ("C", "22uF", C1206, {"1": "+6V_SERVO", "2": "GND"}, "16 V or more"),
    "C45": ("C", "1uF", C0603, {"1": "/SRV_VCC", "2": "GND"}, "VCC"),
    "C46": ("C", "100nF", C0603, {"1": "/SRV_SS", "2": "GND"}, "soft start 6 ms"),
    "R37": ("R", "113K", R0603, {"1": "+6V_SERVO", "2": "/SRV_FB"}, "1%, 0.6 V x (1 + 113/10) = 7.38 V"),
    "R38": ("R", "10K", R0603, {"1": "/SRV_FB", "2": "GND"}, "1%"),
    "C47": ("C", "100pF", C0603, {"1": "+6V_SERVO", "2": "/SRV_FB"}, "feed-forward"),
    "R39": ("R", "100K", R0603, {"1": "/VBAT_SW", "2": "/SRV_EN"}, "enable"),
    # ---------------- logic 5 V: MP1584EN taken from the user's module, about 630 kHz ----------------
    "U16": ("MP1584EN", "MP1584EN", None,
            {"7": "/VBAT_SW", "6": "/L5_FREQ", "3": "/L5_COMP", "8": "/L5_BST", "1": "/L5_SW", "4": "/L5_FB",
             "5": "GND", "9": "GND"},
            "from the MP1584EN module. EN (2) open = on (internal pull-up; its limit is 6 V, never tie it to the battery)"),
    "L4": ("L", "4.7uH", "Inductor_SMD:L_Changjiang_FNR5030S", {"1": "/L5_SW", "2": "+5V"}, "from the MP1584EN module (marked 4R7), Isat >= 2.5 A"),
    "D3": ("D", "SS34", "Diode_SMD:D_SMA", {"1": "/L5_SW", "2": "GND"}, "from the MP1584EN module (Schottky 3 A 40 V)"),
    "D4": ("D", "1N4148W", "Diode_SMD:D_SOD-123", {"1": "/L5_BST", "2": "+5V"}, "bootstrap diode: the datasheet asks for it when VIN - VOUT < 3 V"),
    "C48": ("C", "10uF", C0805, {"1": "/VBAT_SW", "2": "GND"}, "25 V"),
    "C49": ("C", "100nF", C0603, {"1": "/VBAT_SW", "2": "GND"}, "at VIN pin 7"),
    "C50": ("C", "100nF", C0603, {"1": "/L5_BST", "2": "/L5_SW"}, "bootstrap"),
    "C51": ("C", "22uF", C0805, {"1": "+5V", "2": "GND"}, "10 V or more"),
    "C52": ("C", "22uF", C0805, {"1": "+5V", "2": "GND"}, "10 V or more"),
    "R40": ("R", "100K", R0603, {"1": "/L5_COMP", "2": "/L5_CC"}, "compensation (datasheet 5 V circuit)"),
    "C53": ("C", "150pF", C0603, {"1": "/L5_CC", "2": "GND"}, "compensation"),
    "R41": ("R", "150K", R0603, {"1": "/L5_FREQ", "2": "GND"}, "about 630 kHz (R = 180000 / f^1.1)"),
    "R42": ("R", "162K", R0603, {"1": "+5V", "2": "/L5_FB"}, "1%, 0.8 V x (1 + 162/30.9) = 4.99 V"),
    "R43": ("R", "30.9K", R0603, {"1": "/L5_FB", "2": "GND"}, "1%"),
}

# pins left open on purpose (no-connect flags in the schematic)
NC = {"U16": ["2"], "U13": ["13"], "U14": ["12", "1", "2", "3", "5", "7", "8", "9", "10", "23", "24"]}


# ---- 2026-12-09, later: what is really on the board. The user asked for modules where a module fits and loose
# parts where it does not: the servo buck stays the SY8205 module (CN2, where it always was - anywhere else its
# pads land on the thermal vias of the ESP32 or of the left driver), the logic buck is built from the parts of the
# MP1584EN module (its board does not fit beside CN2), the boost is the TPS61088 block. The pack is charged outside
# the robot, so the charger block above is not used; it and the SY8205 block are kept as a record of the values.
ALL_PARTS, ALL_ICS = PARTS, ICS
ON_BOARD = (["U13", "L1"] + ["C%d" % i for i in range(21, 32)] + ["R%d" % i for i in range(26, 33)]
            + ["U16", "L4", "D3", "D4"] + ["C%d" % i for i in range(48, 54)] + ["R%d" % i for i in range(40, 44)])
PARTS = {k: ALL_PARTS[k] for k in ON_BOARD}
ICS = {k: ALL_ICS[k] for k in ("TPS61088", "MP1584EN")}
TWO_PIN = {k: TWO_PIN[k] for k in ("L", "D")}
NC = {"U13": ["13"], "U16": ["2"]}
# the module: ref -> (footprint, value, {pad: net})
MODULES = {"CN2": ("MIPI:Module_SY8205_30x20", "SY8205_7V4_SERVO", {"1": "GND", "2": "/VBAT_SW", "3": "GND", "4": "+6V_SERVO"})}
