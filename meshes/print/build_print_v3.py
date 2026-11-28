"""Print set of the MIPI v3 robot for the Anycubic Kobra X (260 x 260 x 260, ACE multi-colour, 0.4 nozzle).

Every printed part is laid on its best face and written to stl/ (mm, sitting on z = 0), then the parts are put on
plates by colour, so no plate needs a filament change, and Anycubic Slicer Next builds the project
MIPI_v3_print.3mf (its CLI arranges every plate and stores the presets and colours in the 3mf).

Orientation: parts that carry load in one plane lie flat in that plane, so the layers run along the load
(legs, side plates, wheels, rings: the robot's Y axis vertical; lid, deck: Z vertical; visor, inlay: X vertical).
Between the two faces of that axis - and for the free parts between all candidate faces - the one with the least
overhang (faces steeper than 45 deg from vertical, facing down, off the bed) wins, then the larger bed contact,
then the lower height. Support is switched on only for the parts that still overhang.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" meshes/print/build_print_v3.py          (numpy only)
"""
import glob
import json
import os
import re
import subprocess
import zipfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MESHES = os.path.dirname(HERE)
STL = os.path.join(HERE, "stl")
WORK = os.path.join(HERE, "slicer")
PROJECT = os.path.join(HERE, "MIPI_v3_print.3mf")
APP = r"C:\Program Files\AnycubicSlicerNext\AnycubicSlicerNext.exe"
ROOT = os.path.join(os.environ["APPDATA"], "AnycubicSlicerNext")
OVERHANG = np.cos(np.radians(45.0))
SUPPORT_MIN = 20.0             # mm2 of overhang a part may have without support (short bridges, chamfers)

# filament slots: name, colour, preset. The PETG preset is the one the part masses were measured with.
PETG = "Anycubic PETG @Anycubic Kobra X 0.4 nozzle - Timory"
TPU = "Anycubic TPU 95A @Anycubic Kobra X 0.4 nozzle-Tinori"
FILAMENTS = [("PETG white", "#E6E3DB", PETG), ("PETG orange", "#FF5C14", PETG), ("PETG black", "#141417", PETG),
             ("PETG grey", "#4D5259", PETG), ("TPU black", "#101010", TPU)]

# part, source, filament (1-based), plate, axis that must stand vertical (0 X, 1 Y, 2 Z, None free)
B, L, W = "cad/body_v3/", "cad/legs_v3/", "urdf_v3/"
PARTS = [
    ("Shell_Center", B + "Shell_Center.stl", 1, 1, None),
    ("SidePlate_L", B + "SidePlate_L.stl", 1, 1, 1),
    ("SidePlate_R", B + "SidePlate_R.stl", 1, 1, 1),
    ("Thigh_L", L + "Thigh_L.stl", 1, 2, 1),
    ("Thigh_R", L + "Thigh_R.stl", 1, 2, 1),
    ("Shin_L", L + "Shin_L.stl", 1, 2, 1),
    ("Shin_R", L + "Shin_R.stl", 1, 2, 1),
    ("WheelHub_L", W + "WheelHub_L.stl", 1, 2, 1),
    ("WheelHub_R", W + "WheelHub_R.stl", 1, 2, 1),
    ("Lid", B + "Lid.stl", 2, 3, 0),          # top is crowned: stood on its edge, not on the top
    ("HipRing_L", B + "HipRing_L.stl", 2, 3, 1),
    ("HipRing_R", B + "HipRing_R.stl", 2, 3, 1),
    ("Switch_Cap", B + "Switch_Cap.stl", 2, 3, None),
    ("Visor", B + "Visor.stl", 3, 4, 0),
    ("Rear_Inlay", B + "Rear_Inlay.stl", 3, 4, 0),
    ("UpperLink_L", L + "UpperLink_L.stl", 3, 4, 1),
    ("UpperLink_R", L + "UpperLink_R.stl", 3, 4, 1),
    ("Deck", B + "Deck.stl", 4, 5, 2),
    ("WheelTire_L", W + "WheelTire_L.stl", 5, 6, 1),
    ("WheelTire_R", W + "WheelTire_R.stl", 5, 6, 1),
]
PLATES = {1: "1 PETG white - body", 2: "2 PETG white - legs, hubs", 3: "3 PETG orange - lid, rings, cap",
          4: "4 PETG black - visor, inlay, upper links", 5: "5 PETG grey - deck", 6: "6 TPU - tyres"}


# ---------------------------------------------------------------- mesh io
def load(path):
    b = open(path, "rb").read()
    if b[:5] == b"solid" and b"facet" in b[:400]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode().splitlines() if l.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = int(np.frombuffer(b[80:84], "<u4")[0])
    d = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return d["v"].astype(float)


def save(path, tri, name):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(("MIPI v3 print " + name).encode()[:80].ljust(80, b" "))
        f.write(np.uint32(len(tri)).tobytes())
        f.write(rec.tobytes())


# ---------------------------------------------------------------- orientation
def rot_to(u, v):
    """Rotation taking unit vector u onto unit vector v."""
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    c = float(np.dot(u, v))
    if c > 1 - 1e-9:
        return np.eye(3)
    if c < -1 + 1e-9:
        a = np.cross(u, [1, 0, 0])
        if np.linalg.norm(a) < 1e-6:
            a = np.cross(u, [0, 1, 0])
        a /= np.linalg.norm(a)
        return 2 * np.outer(a, a) - np.eye(3)
    k = np.cross(u, v)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def faces(tri):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(n, axis=1)
    return n / np.maximum(a[:, None], 1e-12), a / 2


def score(tri):
    n, a = faces(tri)
    z = tri[:, :, 2]
    z0 = z.min()
    on_bed = z.max(axis=1) < z0 + 0.15
    contact = a[on_bed & (n[:, 2] < -0.99)].sum()
    over = a[(n[:, 2] < -OVERHANG) & ~on_bed].sum()
    return over, contact, z.max() - z0


def candidates(tri, axis):
    n, a = faces(tri)
    if axis is not None:
        e = np.eye(3)[axis]
        return [e, -e]
    groups = {}
    for ni, ai in zip(np.round(n, 2), a):               # planar faces of the part
        k = tuple(ni)
        groups[k] = groups.get(k, 0.0) + ai
    best = sorted(groups.items(), key=lambda kv: -kv[1])[:10]
    out = [np.array(k) for k, _ in best] + list(np.eye(3)) + list(-np.eye(3))
    return [c / np.linalg.norm(c) for c in out]


def hull2d(p):
    p = np.unique(np.round(p, 3), axis=0)
    p = p[np.lexsort((p[:, 1], p[:, 0]))]

    def half(pts):
        h = []
        for q in pts:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (q[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (q[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(q)
        return h
    lo, hi = half(p), half(p[::-1])
    return np.array(lo[:-1] + hi[:-1])


def flat_rotation(tri):
    """Turn about Z so the footprint's minimum-area rectangle is axis aligned, long side along X."""
    h = hull2d(tri.reshape(-1, 3)[:, :2])
    best = None
    for i in range(len(h)):
        d = h[(i + 1) % len(h)] - h[i]
        t = -np.arctan2(d[1], d[0])
        R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        q = h @ R.T
        w, l = q.max(0) - q.min(0)
        if best is None or w * l < best[0]:
            best = (w * l, t, w, l)
    _, t, w, l = best
    if l > w:
        t += np.pi / 2
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def orient(tri, axis):
    rows = []
    for d in candidates(tri, axis):
        R = rot_to(d, np.array([0, 0, -1.0]))          # this face down
        t = tri @ R.T
        over, contact, h = score(t)
        rows.append((round(over, 1), -round(contact, 0), round(h, 2), R, d, over, contact, h))
    rows.sort(key=lambda r: r[:3])
    _, _, _, R, d, over, contact, h = rows[0]
    t = tri @ R.T
    Rz = flat_rotation(t)
    t = t @ Rz.T
    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
    t -= np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    return t, dict(down=[round(float(x), 3) for x in d], overhang_mm2=round(float(over), 1),
                   contact_mm2=round(float(contact), 1), size_mm=[round(float(x), 1) for x in hi - lo])


# ---------------------------------------------------------------- slicer presets
def presets():
    index = {}
    for f in glob.glob(os.path.join(ROOT, "system", "Anycubic", "*", "*.json")) + glob.glob(os.path.join(ROOT, "user", "*", "*", "*.json")):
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
    os.makedirs(WORK, exist_ok=True)
    machine = flat("Anycubic Kobra X 0.4 nozzle")
    process = flat("0.20mm Standard @Anycubic Kobra X 0.4 nozzle")
    process.update({"wall_loops": "4", "sparse_infill_density": "20%", "enable_support": "0",
                    "support_type": "tree(auto)", "support_threshold_angle": "45", "support_on_build_plate_only": "1",
                    "brim_type": "auto_brim"})
    out = {}
    for d, typ in ((machine, "machine"), (process, "process")):
        d["from"], d["type"] = "system", typ
        out[typ] = os.path.join(WORK, typ + ".json")
        json.dump(d, open(out[typ], "w", encoding="utf-8"), indent=1)
    fil = []
    for i, (label, colour, preset) in enumerate(FILAMENTS):
        d = flat(preset)
        d.update({"from": "system", "type": "filament", "filament_colour": [colour],
                  "name": "%s (%s)" % (preset, label), "filament_settings_id": ["%s (%s)" % (preset, label)]})
        p = os.path.join(WORK, "filament_%d.json" % (i + 1))
        json.dump(d, open(p, "w", encoding="utf-8"), indent=1)
        fil.append(p)
    return out, fil


def main():
    os.makedirs(STL, exist_ok=True)
    for f in glob.glob(os.path.join(STL, "*.stl")):
        os.remove(f)
    report = []
    for name, src, fil, plate, axis in PARTS:
        tri, info = orient(load(os.path.join(MESHES, src)), axis)
        info.update(part=name, filament=fil, plate=plate, support=info["overhang_mm2"] > SUPPORT_MIN,
                    file="stl/%d_%s_%s.stl" % (plate, FILAMENTS[fil - 1][0].split()[-1], name), colour=FILAMENTS[fil - 1][1], material=FILAMENTS[fil - 1][0])
        save(os.path.join(HERE, info["file"]), tri, name)
        report.append(info)
        print("P%d %-13s %-11s down %-20s overhang %6.1f mm2  contact %7.1f mm2  %s%s" % (
            plate, name, FILAMENTS[fil - 1][0], info["down"], info["overhang_mm2"], info["contact_mm2"],
            "x".join("%.1f" % v for v in info["size_mm"]), "  SUPPORT" if info["support"] else ""))
    json.dump({"filaments": [dict(slot=i + 1, material=m, colour=c, preset=p) for i, (m, c, p) in enumerate(FILAMENTS)],
               "plates": PLATES, "parts": report}, open(os.path.join(HERE, "parts.json"), "w"), indent=1)

    # The slicer's own --load-assemble-list crashes in this version, so the project is put together in two steps:
    # 1. the slicer loads all parts with their filament slot into one 3mf (meshes, presets, colours);
    # 2. it arranges each plate group alone, and those positions are moved onto plates 1..6 of the first 3mf.
    # The orientation is baked into the STL; --orient stays off so the slicer cannot turn the load-bearing parts.
    settings, fils = presets()
    raw = slicer_3mf(settings, fils, report, "all")
    place = {}
    for k in PLATES:
        for r, (x, y) in pack([r for r in report if r["plate"] == k]):
            place[os.path.basename(r["file"])] = (k, "1 0 0 0 1 0 0 0 1 %.3f %.3f 0" % (x, y))
    build_project(raw, PROJECT, place, {os.path.basename(r["file"]): r for r in report})
    print("3mf:", PROJECT)
    check()


def pack(parts, bed=260.0, margin=8.0, gap=15.0):
    """Rows of parts (footprints from the oriented STL, long side along X), tallest first, the block centred on
    the bed. The slicer's own arrange leaves ~2 mm between parts and 8 mm still let the auto brim of the tall
    shell run into its neighbour."""
    todo = sorted(parts, key=lambda r: (-r["size_mm"][1], -r["size_mm"][0]))
    rows, row, w = [], [], 0.0
    for r in todo:
        sx = r["size_mm"][0]
        if row and w + gap + sx > bed - 2 * margin:
            rows.append(row)
            row, w = [], 0.0
        w += (gap if row else 0.0) + sx
        row.append(r)
    rows.append(row)
    heights = [max(r["size_mm"][1] for r in rw) for rw in rows]
    total = sum(heights) + gap * (len(rows) - 1)
    if total > bed - 2 * margin:
        raise SystemExit("plate %d: parts do not fit (%.0f mm)" % (parts[0]["plate"], total))
    out, y = [], bed / 2 + total / 2
    for rw, h in zip(rows, heights):
        width = sum(r["size_mm"][0] for r in rw) + gap * (len(rw) - 1)
        x = bed / 2 - width / 2
        for r in rw:
            out.append((r, (x + r["size_mm"][0] / 2, y - h / 2)))
            x += r["size_mm"][0] + gap
        y -= h + gap
    return out


def slicer_3mf(settings, fils, parts, tag):
    out = os.path.join(WORK, tag + ".3mf")
    if os.path.exists(out):
        os.remove(out)
    cmd = [APP, "--load-settings", settings["machine"] + ";" + settings["process"], "--load-filaments", ";".join(fils),
           "--load-filament-ids", ",".join(str(r["filament"]) for r in parts), "--allow-newer-file",
           "--arrange", "1", "--orient", "0", "--export-3mf", os.path.basename(out), "--outputdir", WORK]
    cmd += [os.path.join(HERE, r["file"]) for r in parts]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    if not os.path.exists(out):
        raise SystemExit("slicer did not write %s (exit %s)\n%s" % (out, r.returncode, (r.stdout + r.stderr)[-2000:]))
    return out


def read_3mf(path):
    """{object id: (source file name, build transform)}, [[object ids] per plate]"""
    z = zipfile.ZipFile(path)
    cfg = z.read("Metadata/model_settings.config").decode("utf-8")
    model = z.read("3D/3dmodel.model").decode("utf-8")
    names = {oid: os.path.basename(re.search(r'key="name" value="([^"]*)"', body).group(1))
             for oid, body in re.findall(r'<object id="(\d+)">(.*?)</object>', cfg, re.S)}
    tfs = dict(re.findall(r'<item objectid="(\d+)"[^>]*?transform="([^"]*)"', model))
    plates = [re.findall(r'key="object_id" value="(\d+)"', p) for p in re.findall(r"<plate>(.*?)</plate>", cfg, re.S)]
    return {oid: (names[oid], tfs[oid]) for oid in names}, plates


def plate_origin(i, n, size=260.0):
    """Where plate i (0-based) of n sits in the project, as the slicer lays plates out (a grid, gap 1/5 plate)."""
    v = n ** 0.5
    cols = int(round(v)) + (1 if v > round(v) else 0)
    stride = size * 1.2
    return (i % cols) * stride, -(i // cols) * stride


def build_project(src, dst, place, parts):
    zin = zipfile.ZipFile(src)
    objs, _ = read_3mf(src)
    cfg = zin.read("Metadata/model_settings.config").decode("utf-8")
    ident = dict(re.findall(r'key="object_id" value="(\d+)"/>\s*<metadata key="instance_id" value="0"/>\s*'
                            r'<metadata key="identify_id" value="(\d+)"', cfg))
    fmaps = re.search(r'key="filament_maps" value="([^"]*)"', cfg).group(1)
    order = list(PLATES)
    new_tf = {}
    for oid, (name, _) in objs.items():
        k, tf = place[name]
        m = [float(x) for x in tf.split()]
        ox, oy = plate_origin(order.index(k), len(order))
        m[9] += ox
        m[10] += oy
        new_tf[oid] = " ".join("%.6g" % x for x in m)

    def fix_object(mo):
        body = mo.group(2)
        r = parts[os.path.basename(re.search(r'key="name" value="([^"]*)"', body).group(1))]
        body = re.sub(r'(key="name" value=")[^"]*(")', r"\g<1>%s\g<2>" % r["part"], body)
        if r["support"]:
            body = body.replace("<part ", '<metadata key="enable_support" value="1"/>\n    <part ', 1)
        return mo.group(1) + body + "</object>"
    cfg = re.sub(r'(<object id="\d+">)(.*?)</object>', fix_object, cfg, flags=re.S)
    blocks = []
    for i, k in enumerate(order):
        inst = "".join('    <model_instance>\n      <metadata key="object_id" value="%s"/>\n      <metadata key="instance_id" value="0"/>\n'
                       '      <metadata key="identify_id" value="%s"/>\n    </model_instance>\n' % (oid, ident[oid])
                       for oid, (name, _) in objs.items() if place[name][0] == k)
        blocks.append('  <plate>\n    <metadata key="plater_id" value="%d"/>\n    <metadata key="plater_name" value="%s"/>\n'
                      '    <metadata key="locked" value="false"/>\n    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
                      '    <metadata key="filament_maps" value="%s"/>\n    <metadata key="gcode_file" value=""/>\n%s  </plate>\n'
                      % (i + 1, "", fmaps, inst))     # a plate name makes this slicer's CLI crash: names are in README
    cfg = re.sub(r"\s*<plate>.*</plate>\s*", "\n" + "".join(blocks), cfg, flags=re.S)
    model = zin.read("3D/3dmodel.model").decode("utf-8")
    model = re.sub(r'(<item objectid="(\d+)"[^>]*?transform=")[^"]*(")', lambda mo: mo.group(1) + new_tf[mo.group(2)] + mo.group(3), model)
    zout = zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED)
    for item in zin.infolist():
        if item.filename.endswith(".png"):
            continue                                     # thumbnails of the single-plate layout
        data = zin.read(item.filename)
        if item.filename == "Metadata/model_settings.config":
            data = cfg.encode("utf-8")
        elif item.filename == "3D/3dmodel.model":
            data = model.encode("utf-8")
        elif item.filename == "_rels/.rels":
            data = re.sub(rb'\s*<Relationship Target="/Metadata/plate_1[^>]*/>', b"", data)
        zout.writestr(item, data)
    zout.close()


def check():
    """Slice every plate of the project and print filament and time per plate."""
    out = os.path.join(WORK, "check")
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(out, "*.gcode")):
        os.remove(f)
    r = subprocess.run([APP, "--slice", "0", "--allow-newer-file", "--outputdir", out, PROJECT], capture_output=True, text=True, timeout=1800)
    errs = [l for l in (r.stdout + r.stderr).splitlines() if "[error]" in l and "exclude triangles" not in l]
    tot, rows = 0.0, []
    for g in sorted(glob.glob(os.path.join(out, "plate_*.gcode")), key=lambda p: int(re.findall(r"\d+", os.path.basename(p))[0])):
        txt = open(g, encoding="utf-8", errors="ignore").read()
        w = re.search(r"; filament used \[g\] = ([\d., ]+)", txt)         # one value per filament slot
        t = re.search(r"; (?:model printing time|estimated printing time \(normal mode\)) ?[:=] ?([^\n;]+)", txt)
        grams = sum(float(x) for x in w.group(1).split(",")) if w else 0.0
        k = int(re.findall(r"\d+", os.path.basename(g))[0])
        tot += grams
        rows.append(dict(plate=k, title=PLATES[list(PLATES)[k - 1]], grams=round(grams, 1), time=t.group(1).strip() if t else "?"))
        print("  plate %d  %-42s %6.1f g  %s" % (k, rows[-1]["title"], grams, rows[-1]["time"]))
    print("  total %.1f g, slicer exit %s%s" % (tot, r.returncode, "" if not errs else "\n  " + "\n  ".join(e[-200:] for e in errs[:5])))
    d = json.load(open(os.path.join(HERE, "parts.json")))
    d["sliced"] = rows
    json.dump(d, open(os.path.join(HERE, "parts.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
