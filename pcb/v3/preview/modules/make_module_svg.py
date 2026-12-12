"""Back-side (solder side) drawings of the three buck modules, 1:1 in mm, for File > Import > Graphics in KiCad.
Back side = the module turned over: the component-side drawing mirrored left/right.
python make_module_svg.py  ->  <name>_back.svg next to this file."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))

# name, (w, h) original board, cut (w) or None, pads seen from the COMPONENT side:
# (label, x, y, kind, size, hole)  x/y from the board centre, kind rect|circle|castell
MODULES = [
    ("SY8205_servo", "SY8205 (CN2, servo 7.4 V)", (43.5, 20.0), 30.5, [
        ("IN-", -12.7, -7.5, "rect", (3.2, 3.2), 1.2), ("IN+", -12.7, 7.5, "rect", (3.2, 3.2), 1.2),
        ("OUT-", 12.7, -7.5, "rect", (3.2, 3.2), 1.2), ("OUT+", 12.7, 7.5, "rect", (3.2, 3.2), 1.2)]),
    ("MP1584EN_3V3", "MP1584EN 3.3 V (22.5 x 17.2)", (22.5, 17.2), None, [
        (l, sx * 9.271, sy * dy, "circle", (1.8, 1.8), 1.0)
        for sx, side in ((-1, "IN"), (1, "OUT")) for sy, pol in ((-1, "-"), (1, "+")) for dy in (6.604, 4.064)
        for l in [side + pol]]),
    ("CN3903_3V3", "CN3903 3.3 V (17 x 12.2)", (17.0, 12.2), None, [
        ("IN-", -7.5, 4.25, "castell", (2.0, 2.54), 1.0), ("IN+", -7.5, -4.25, "castell", (2.0, 2.54), 1.0),
        ("OUT-", 7.5, 4.25, "castell", (2.0, 2.54), 1.0), ("OUT+", 7.5, -4.25, "castell", (2.0, 2.54), 1.0)]),
]
M = 6.0   # margin for the dimension lines


def svg(name, title, size, cut, pads):
    w0, h = size
    w = cut or w0
    W, H = w0 + 2 * M, h + 2 * M + 6
    ox, oy = M, M + 3          # board top-left
    cx, cy = ox + w0 / 2, oy + h / 2
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%smm" height="%smm" viewBox="0 0 %s %s">' % (W, H, W, H),
         '<g fill="none" stroke="#000" stroke-width="0.1">']
    # outline (mirrored: the kept part of a cut board stays on the IN side, which is now on the right)
    o.append('<rect x="%s" y="%s" width="%s" height="%s" stroke-width="0.15"/>' % (ox, oy, w0, h))
    if cut:
        xk = ox + w0 - w if True else ox
        o.append('<rect x="%s" y="%s" width="%s" height="%s" stroke-dasharray="0.6 0.4"/>' % (ox, oy, w0 - w, h))
    for label, x, y, kind, (pw, ph), hole in pads:
        x = -x                                  # mirror: back side
        if cut:
            x += (w0 - w) / 2                   # pads measured on the kept 30.5 part, shifted to its place
        px, py = cx + x, cy + y
        if kind == "circle":
            o.append('<circle cx="%s" cy="%s" r="%s"/>' % (px, py, pw / 2))
        else:
            o.append('<rect x="%s" y="%s" width="%s" height="%s"/>' % (px - pw / 2, py - ph / 2, pw, ph))
        o.append('<circle cx="%s" cy="%s" r="%s"/>' % (px, py, hole / 2))
    # dimension lines
    o.append('<path d="M%s %s H%s M%s %s v2 M%s %s v2"/>' % (ox, oy + h + 3, ox + w0, ox, oy + h + 2, ox + w0, oy + h + 2))
    o.append('<path d="M%s %s V%s M%s %s h2 M%s %s h2"/>' % (ox + w0 + 3, oy, oy + h, ox + w0 + 2, oy, ox + w0 + 2, oy + h))
    o.append('</g><g font-family="Arial" font-size="1.4" fill="#000">')
    o.append('<text x="%s" y="2">%s - MAT SAU (back side, mirrored)</text>' % (ox, title))
    o.append('<text x="%s" y="%s" text-anchor="middle">%s mm</text>' % (cx, oy + h + 5, w0))
    o.append('<text x="%s" y="%s">%s</text>' % (ox + w0 + 3.5, cy, h))
    if cut:
        o.append('<text x="%s" y="%s" font-size="1">cut off: %s</text>' % (ox + 0.5, oy + 1.5, round(w0 - w, 1)))
    seen = set()
    for label, x, y, kind, (pw, ph), hole in pads:
        x = -x + ((w0 - w) / 2 if cut else 0)
        if label in seen:
            continue
        seen.add(label)
        o.append('<text x="%s" y="%s" text-anchor="middle" font-size="1.1">%s</text>' % (cx + x - (3.2 if x > 0 else -3.2), cy + y + 0.4, label))
    o.append("</g></svg>")
    open(os.path.join(HERE, name + "_back.svg"), "w").write("\n".join(o))


for m in MODULES:
    svg(*m)
    print(m[0], m[2], "cut to %s" % m[3] if m[3] else "")
