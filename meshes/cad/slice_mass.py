"""Weigh printed parts with Anycubic Slicer Next (OrcaSlicer CLI): Kobra X 0.4, the user's PETG preset,
0.20 mm Standard with 4 walls, 20 % sparse infill, no supports. Presets are flattened (their 'inherits'
chain resolved) into stand-alone JSON files first.

    python slice_mass.py <out.json> <stl> [<stl> ...]
"""
import glob
import json
import os
import re
import subprocess
import sys

APP = r"C:\Program Files\AnycubicSlicerNext\AnycubicSlicerNext.exe"
ROOT = os.path.join(os.environ["APPDATA"], "AnycubicSlicerNext")
HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(HERE, "slice")
os.makedirs(WORK, exist_ok=True)
index = {}
for f in glob.glob(os.path.join(ROOT, "system", "Anycubic", "*", "*.json")) + glob.glob(os.path.join(ROOT, "user", "692333", "*", "*.json")):
    try:
        d = json.load(open(f, encoding="utf-8"))
    except Exception:
        continue
    if isinstance(d, dict) and "name" in d:
        index[d["name"]] = d


def flat(name):
    d = dict(index[name])
    if d.get("inherits"):
        base = flat(d["inherits"])
        base.update({k: v for k, v in d.items() if k != "inherits"})
        d = base
    d.pop("inherits", None)
    return d


machine = flat("Anycubic Kobra X 0.4 nozzle")
process = flat("0.20mm Standard @Anycubic Kobra X 0.4 nozzle")
filament = flat(os.environ.get("SLICE_FILAMENT", "Anycubic PETG @Anycubic Kobra X 0.4 nozzle - Timory"))
process.update({"wall_loops": "4", "sparse_infill_density": "20%", "enable_support": "0"})
for d, typ in ((machine, "machine"), (process, "process"), (filament, "filament")):
    d["from"] = "system"
    d["type"] = typ
paths = {}
for d, typ in ((machine, "machine"), (process, "process"), (filament, "filament")):
    paths[typ] = os.path.join(WORK, typ + ".json")
    json.dump(d, open(paths[typ], "w", encoding="utf-8"), indent=1)
print("presets: infill %s %s, walls %s, layer %s, top/bottom %s/%s, PETG density %s" % (
    process.get("sparse_infill_density"), process.get("sparse_infill_pattern"), process.get("wall_loops"), process.get("layer_height"),
    process.get("top_shell_layers"), process.get("bottom_shell_layers"), filament.get("filament_density")))

out = {}
for stl in sys.argv[2:]:
    name = os.path.splitext(os.path.basename(stl))[0]
    od = os.path.join(WORK, name)
    os.makedirs(od, exist_ok=True)
    for f in glob.glob(os.path.join(od, "*")):
        os.remove(f)
    cmd = [APP, "--slice", "0", "--arrange", "1", "--orient", "1", "--load-settings", paths["machine"] + ";" + paths["process"],
           "--load-filaments", paths["filament"], "--allow-newer-file", "--outputdir", od, stl]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    g = None
    for f in glob.glob(os.path.join(od, "*.gcode")):
        txt = open(f, encoding="utf-8", errors="ignore").read()
        m = re.search(r";\s*(?:total filament weight|filament used) \[g\]\s*=\s*([\d.]+)", txt)
        if m:
            g = float(m.group(1))
    out[name] = g
    print("%-14s %s g%s" % (name, g, "" if g is not None else "   (exit %s) %s" % (r.returncode, (r.stdout + r.stderr)[-400:].replace("\n", " | "))))
old = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
old.update(out)
json.dump(old, open(sys.argv[1], "w"), indent=1)
