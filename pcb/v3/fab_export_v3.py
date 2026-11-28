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
PCB = os.path.join(HERE, NAME + ".kicad_pcb")
SCH = os.path.join(HERE, NAME + ".kicad_sch")
OUT = os.path.join(HERE, "fab")
GERB = os.path.join(OUT, "gerbers")
LAYERS = "F.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"

# values the schematic leaves empty or generic, and what to tell the buyer / assembler
VALUE_FIX = {"CN1": "Mini-360 buck 5V", "U7": "INMP441 module", "J4": "I2C socket 1x4"}
NOTES = {
    "CN1": "Module Mini-360, chinh 5.0V TRUOC khi han; han tay",
    "CN2": "Module SY8205 (be con 30.5x20), chinh 6.0V TRUOC khi han; han ap sat mat DUOI qua 4 lo goc; dan Kapton duoi module",
    "U4": "Module GY-521 (MPU6050); han tay",
    "U7": "Module INMP441 (mic I2S); han tay",
    "U2": "ESP32-S3-WROOM-1 ban R8 (N8R8 hoac N16R8, PSRAM octal: IO35-37 da dung)",
    "U8": "MAX98357AETE+ TQFN-16; pad giua co via tan nhiet",
    "Q1": "P-MOSFET 30V, AO4407A hoac tuong duong",
    "U5": "DRV8313PWPR HTSSOP-28 PowerPAD", "U6": "DRV8313PWPR HTSSOP-28 PowerPAD",
    "R23": "634k 1% (SD_MODE -> (L+R)/2)",
    "C9": "Tu hoa SMD 6.3x7.7, >=25V", "C10": "Tu hoa SMD 6.3x7.7, >=25V",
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
    z = os.path.join(OUT, NAME + "_gerbers.zip")
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as f:
        for n in sorted(os.listdir(GERB)):
            f.write(os.path.join(GERB, n), n)
    print("%s: %d files, %d KB" % (os.path.basename(z), len(os.listdir(GERB)), os.path.getsize(z) // 1024))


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
        out.append([r["Designator"], val, r["Footprint"].split(":")[-1], r["Qty"], kind, side, note])
    p = os.path.join(OUT, NAME + "_BOM.csv")
    with io.open(p, "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Designator", "Value", "Footprint", "Qty", "Loai", "Mat", "Ghi chu"])
        w.writerows(out)
    print("%s: %d lines, %d parts" % (os.path.basename(p), len(out), sum(int(x[3]) for x in out)))


def cpl():
    p = os.path.join(OUT, NAME + "_CPL.csv")
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "--use-drill-file-origin",
        "--exclude-dnp", "-o", p, PCB)
    print("%s written" % os.path.basename(p))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    gerbers()
    bom()
    cpl()
