"""Replace body_collision.stl (a coarse copy of the shell) by its convex hull: one closed convex mesh,
which is what most simulators turn a collision mesh into anyway.   python meshes/cad/hull_collision.py"""
import os
import struct

import numpy as np
from scipy.spatial import ConvexHull

P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "urdf_v3", "body_collision.stl")
data = open(P, "rb").read()
n = struct.unpack("<I", data[80:84])[0]
tri = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
pts = np.unique(tri["v"].reshape(-1, 3), axis=0)
h = ConvexHull(pts)
c = pts.mean(axis=0)
out = bytearray(b"convex hull of the v3 body".ljust(80, b" ")) + struct.pack("<I", len(h.simplices))
for s in h.simplices:
    a, b, d = pts[s]
    nrm = np.cross(b - a, d - a)
    if np.dot(nrm, a - c) < 0:                 # outward
        b, d = d, b
        nrm = -nrm
    nrm = nrm / (np.linalg.norm(nrm) or 1.0)
    out += struct.pack("<12fH", *nrm, *a, *b, *d, 0)
open(P, "wb").write(out)
print("body_collision.stl: %d triangles -> convex hull of %d triangles, %.0f cm3" % (n, len(h.simplices), h.volume / 1000))
