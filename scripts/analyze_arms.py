"""Stage 1 helper: analyze arm geometry to locate narrowed cross-sections and ball joints near shoulder/elbow/wrist.

Usage:
    blender -b model/initial.blend --python scripts/analyze_arms.py

Read-only; does not save.
"""
import bpy
import numpy as np

obj = [o for o in bpy.data.objects if o.type == 'MESH']
assert len(obj) == 1, "expected exactly one mesh"
ob = obj[0]
me = ob.data
n = len(me.vertices)
co = np.empty(n * 3, dtype=np.float64)
me.vertices.foreach_get("co", co)
co = co.reshape(-1, 3)
M = np.array(ob.matrix_world)
pts = co @ M[:3, :3].T + M[:3, 3]

print("verts", n)
print("bbox x[%.4f,%.4f] y[%.4f,%.4f] z[%.4f,%.4f]" % (
    pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max(),
    pts[:, 2].min(), pts[:, 2].max()))

def outer_cluster(p, side, bin_w=0.02, min_frac=0.08):
    """Return the outermost contiguous X cluster on one side (skip torso). side=+1 right / -1 left."""
    x = p[:, 0] * side
    x = x[x > 0]
    if len(x) < 30:
        return None
    lo, hi = x.min(), x.max()
    nb = max(1, int((hi - lo) / bin_w) + 1)
    hist, edges = np.histogram(x, bins=nb, range=(lo, hi + 1e-9))
    thr = max(3, int(hist.max() * min_frac))
    runs = []
    start = None
    for i, h in enumerate(hist):
        if h > thr and start is None:
            start = i
        elif h <= thr and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(hist) - 1))
    if not runs:
        return None
    a, b = runs[-1]  # Outermost
    return edges[a], edges[b + 1]

print("=== z slices: outermost x-cluster per side ===")
print("%6s | %-42s | %-42s" % ("z", "LEFT (x<0)", "RIGHT (x>0)"))
for z in np.arange(0.30, 4.05, 0.05):
    band = pts[(pts[:, 2] >= z) & (pts[:, 2] < z + 0.05)]
    if len(band) < 50:
        continue
    cells = []
    for side, tag in ((-1, "L"), (1, "R")):
        r = outer_cluster(band, side)
        if r is None:
            cells.append("%s none" % tag)
            continue
        x0, x1 = r[0] * side, r[1] * side
        sel = band[((band[:, 0] * side) >= r[0]) & ((band[:, 0] * side) <= r[1])]
        cen = sel.mean(axis=0)
        cells.append("%s n=%5d x[%6.3f,%6.3f] y[%6.3f,%6.3f] c=(%5.2f,%5.2f,%5.2f)" % (
            tag, len(sel), min(x0, x1), max(x0, x1),
            sel[:, 1].min(), sel[:, 1].max(), cen[0], cen[1], cen[2]))
    print("%6.2f | %s | %s" % (z, cells[0], cells[1]))
