"""Stage 1: refine candidate joint positions (ball-joint centers) using local point-cloud mean shift.

Usage:
    blender -b model/initial.blend --python scripts/refine_joints.py
Read-only; prints candidate convergence and local sphere-fitting results.
"""
import bpy
import numpy as np

ob = [o for o in bpy.data.objects if o.type == 'MESH'][0]
me = ob.data
n = len(me.vertices)
co = np.empty(n * 3, dtype=np.float64)
me.vertices.foreach_get("co", co)
co = co.reshape(-1, 3)
M = np.array(ob.matrix_world)
pts = co @ M[:3, :3].T + M[:3, 3]

CAND = {
    "shoulder_left_pitch":      np.array([-0.455, -0.10, 3.44]),
    "elbow_left_flex":          np.array([-0.500, -0.15, 2.93]),
    "wrist_left":               np.array([-0.600, -0.20, 2.37]),
    "shoulder_right_abduction": np.array([0.420, 0.20, 3.55]),
    "elbow_right_flex":         np.array([0.520, 0.25, 3.00]),
    "wrist_right":              np.array([0.690, 0.30, 2.41]),
    "head_pitch":               np.array([0.0, 0.0, 4.02]),
    "head_yaw":                 np.array([0.0, 0.0, 4.12]),
}

def local_pts(p, r):
    d = np.linalg.norm(pts - p, axis=1)
    return pts[d < r]

for name, p0 in CAND.items():
    p = p0.copy()
    print("=== %s start %s" % (name, np.round(p, 3)))
    for it in range(12):
        q = local_pts(p, 0.12)
        if len(q) < 50:
            print("   iter%02d too few points (%d), stop" % (it, len(q)))
            break
        newp = q.mean(axis=0)
        move = np.linalg.norm(newp - p)
        p = newp
        if it in (0, 3, 7, 11) or move < 1e-4:
            print("   iter%02d n=%6d -> %s  move=%.4f" % (it, len(q), np.round(p, 4), move))
        if move < 1e-4:
            break
    # Scan neighbor radii to assess whether the centroid remains stable
    for r in (0.08, 0.10, 0.12, 0.15, 0.20):
        q = local_pts(p, r)
        if len(q) < 20:
            continue
        c = q.mean(axis=0)
        ev = np.linalg.eigvalsh(np.cov(q.T))
        print("   r=%.2f n=%6d centroid=%s  eig=%s  dist_to_c=%.4f" % (
            r, len(q), np.round(c, 4), np.round(ev, 5), np.linalg.norm(c - p)))
