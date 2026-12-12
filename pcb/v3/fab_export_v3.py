"""Manufacturing outputs of the v3 board, all into pcb/v3/fab/:

    gerbers/                     Gerber X2 of the 9 layers + Excellon drill (PTH and NPTH apart) + drill maps + job file
    MIPI_Nextgen_v3_gerbers.zip  the folder above, flat, ready to upload to the PCB maker
    MIPI_Nextgen_v3_BOM.csv      parts grouped by value + footprint, with mounting type, side and buying notes
    MIPI_Nextgen_v3_CPL.csv      placement file (only needed if the maker also assembles)

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" fab_export_v3.py
"""
import csv
import io
import os
import shutil
import subprocess
import zipfile

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
NAME = "MIPI_Nextgen_v3"
REV = os.environ.get("MIPI_REV", "MIPI_Nextgen_v4")   # name of the fab files (board v4 since 2026-12-12; project files keep the v3 name)
PCB = os.path.join(HERE, NAME + ".kicad_pcb")
SCH = os.path.join(HERE, NAME + ".kicad_sch")
OUT = os.path.join(HERE, "fab")
GERB = os.path.join(OUT, "gerbers")
LAYERS = "F.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"

# values the schematic leaves empty or generic, and what to tell the buyer / assembler
VALUE_FIX = {"CN1": "MP1584EN buck module 5V", "U7": "INMP441 module", "J4": "I2C socket 1x4"}
# where each part comes from (user 2026-12-12: "phan nao thao ra tu cac module thi note vao BOM")
WHOLE_MODULE = ("CN2", "CN3", "U4", "U7")          # bought as a module and soldered on whole
FROM_MODULE = {}                                    # ref -> "module it is taken off", e.g. {"U9": "AS5600 module"}
NOTES = {
    "CN1": "Module MP1584EN (22x17), chinh 5.0V TRUOC khi han; han ap sat mat DUOI qua 8 lo goc; dan Kapton duoi module",
    "CN2": "Module FlyingRC 5A BEC V1 (29x17.8): CHI noi cau han 7.4V (ra 6.9V), KHONG noi 9V; do dau ra truoc khi cam servo; dan phang mat DUOI (Kapton), noi 4 pad bang day dong tran 1mm uon qua mep",
    "CN3": "Module MP1584EN 3.3V co dinh (22.5x17.2); dan phang mat DUOI (Kapton), han qua lo goc xuong pad",
    "D5": "B5819W SOD-123 (Schottky 1A 40V), pin -> module 3V3", "D6": "B5819W SOD-123 (Schottky 1A 40V), USB VBUS -> module 3V3",
    "J2": "JST GH 1.25 4 chan dung SMD BM04B-GHS-TBT (co khoa)", "J3": "JST GH 1.25 4 chan dung SMD BM04B-GHS-TBT (co khoa)",
    "J10": "Header duc 3 chan 2.54 dung (motor)", "J11": "Header duc 3 chan 2.54 dung (motor)",
    "J8": "JST PH 3 chan 2.0 dung (B3B-PH-K): 1 GND, 2 RX, 3 TX",
    "U4": "Module GY-521 (MPU6050); han tay",
    "U7": "Module INMP441 (mic I2S); han tay",
    "U2": "ESP32-S3-WROOM-1 ban R8 (N8R8 hoac N16R8, PSRAM octal: IO35-37 da dung)",
    "J13": "JST SH 1.0 dung 6 chan (BM06B-SRSS-TB): cap toi module MAX98357A roi dan tren loa; 1 LRC, 2 BCLK, 3 DIN, 4 SD (IO18), 5 GND, 6 VIN 3V3",
    "Q1": "P-MOSFET 30V, AO4407A hoac tuong duong",
    "U13": "TPS61088RHLR VQFN-20 (boost 2S -> 12V); han kho, pad bung phai an thiec",
    "L1": "Cuon cam duc 2.2uH 0630 (7x6.6), Isat >= 10A, DCR <= 15 mOhm",
    "U5": "DRV8313PWPR HTSSOP-28 PowerPAD", "U6": "DRV8313PWPR HTSSOP-28 PowerPAD",
    "R24": "100k 1% (do ap pin 2S sau cong tac -> IO3)",
    "R25": "22k 1% (do ap pin, xuong GND)",
    "C9": "Tu hoa SMD 100uF 6.3x7.7, >=25V", "C10": "Tu hoa SMD 100uF 6.3x7.7, >=25V",
    "J18": "Header duc 2 chan 2.54 dung: 5V cho mach sac 2S roi (1 VBUS, 2 GND); dau ra 8.4V cua mach sac noi thang vao day pin; mach sac dat duoi servo",
    "C1": ">=25V (duong 12V)", "C3": ">=25V (duong 12V)",
    "J12": "Header cai 8 chan cho TFT 1.77in (hoac han day)",
    "J6": "Header duc 3 chan nam ngang", "J7": "Header duc 3 chan nam ngang",
    "SW3": "Gat SPDT OS102011MA1Q, co nap chup in 3D",
}


def run(*args):
    r = subprocess.run([CLI, *args], capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stdout + r.stderr)
    return r.stdout


def gerbers():
    shutil.rmtree(GERB, ignore_errors=True)
    os.makedirs(GERB)
    run("pcb", "export", "gerbers", "--layers", LAYERS, "--subtract-soldermask", "--check-zones", "-o", GERB, PCB)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map",
        "--map-format", "gerberx2", "-o", GERB + os.sep, PCB)
    for n in os.listdir(GERB):                         # fab files carry the board revision, not the project name
        src = os.path.join(GERB, n)
        if n.endswith(".gbrjob"):
            s = open(src, encoding="utf-8").read().replace(NAME, REV)
            open(src, "w", encoding="utf-8").write(s)
        if NAME in n:
            os.replace(src, os.path.join(GERB, n.replace(NAME, REV)))
    for old in os.listdir(OUT):                        # drop the outputs of the old name
        if old.startswith(NAME + "_") and old.endswith((".zip", ".csv")):
            os.remove(os.path.join(OUT, old))
    z = os.path.join(OUT, REV + "_gerbers.zip")
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as f:
        for n in sorted(os.listdir(GERB)):
            f.write(os.path.join(GERB, n), n)
    print("%s: %d files, %d KB" % (os.path.basename(z), len(os.listdir(GERB)), os.path.getsize(z) // 1024))


def source(refs):
    if all(x in WHOLE_MODULE for x in refs):
        return "Module nguyen (han ca module)"
    got = sorted(set(FROM_MODULE[x] for x in refs if x in FROM_MODULE))
    if got:
        part = "" if all(x in FROM_MODULE for x in refs) else " (mot phan: %s)" % ",".join(x for x in refs if x in FROM_MODULE)
        return "THAO tu " + " / ".join(got) + part
    return "Mua le"


def bom():
    raw = os.path.join(OUT, "bom_raw.csv")
    run("sch", "export", "bom", "--fields", "Reference,Value,Footprint,${QUANTITY},${DNP}",
        "--labels", "Designator,Value,Footprint,Qty,DNP", "--group-by", "Value,Footprint",
        "--ref-range-delimiter", "", "-o", raw, SCH)
    rows = list(csv.DictReader(io.open(raw, encoding="utf-8")))
    os.remove(raw)
    b = pcbnew.LoadBoard(PCB)
    fp = {f.GetReference(): f for f in b.GetFootprints()}
    out = []
    for r in rows:
        refs = r["Designator"].split(",")
        f = fp.get(refs[0])
        side = "Bottom" if f and f.GetLayer() == pcbnew.B_Cu else "Top"
        if refs[0].startswith(("CN", "U4", "U7")):
            kind = "Module (han tay)"
        elif f and f.GetAttributes() & pcbnew.FP_THROUGH_HOLE:
            kind = "THT"
        else:
            kind = "SMD"
        val = VALUE_FIX.get(refs[0]) or r["Value"]
        note = "; ".join(dict.fromkeys(NOTES[x] for x in refs if x in NOTES))
        out.append([r["Designator"], val, r["Footprint"].split(":")[-1], r["Qty"], kind, side, source(refs), note])
    # parts that exist on the board only (the break-off encoder boards of add_encoders_v3.py)
    extra = {}
    for ref, f in sorted(fp.items()):
        at = f.GetAttributes()
        if at & pcbnew.FP_BOARD_ONLY and not at & pcbnew.FP_EXCLUDE_FROM_BOM:
            extra.setdefault((f.GetValue(), str(f.GetFPID().GetLibItemName())), []).append(ref)
    for (val, name), refs in extra.items():
        out.append([",".join(refs), val, name, str(len(refs)), "SMD", "Top", source(refs), "mach encoder be roi (khong co trong so do nguyen ly)"])
    p = os.path.join(OUT, REV + "_BOM.csv")
    with io.open(p, "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Designator", "Value", "Footprint", "Qty", "Loai", "Mat", "Nguon", "Ghi chu"])
        w.writerows(out)
    print("%s: %d lines, %d parts" % (os.path.basename(p), len(out), sum(int(x[3]) for x in out)))


def cpl():
    p = os.path.join(OUT, REV + "_CPL.csv")
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "--use-drill-file-origin",
        "--exclude-dnp", "-o", p, PCB)
    print("%s written" % os.path.basename(p))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    gerbers()
    bom()
    cpl()
