"""Stage 1: read joint Empties from model/robot_joints.blend and render validation images with grids/red spheres.

Usage:
    blender -b model/robot_joints.blend --python scripts/render_check_joints.py -- out/align
Read-only; does not save.
"""
import bpy
import math
import os
import sys
from mathutils import Vector

argv = sys.argv
outdir = os.path.abspath(argv[argv.index("--") + 1]) if "--" in argv else "out/align"
os.makedirs(outdir, exist_ok=True)

empties = [o for o in bpy.data.objects if o.type == 'EMPTY']
print("EMPTIES:", [(o.name, tuple(round(v, 3) for v in o.location)) for o in empties])

sc = bpy.context.scene

def mat(name, rgba):
    m = bpy.data.materials.new(name)
    m.diffuse_color = rgba
    return m

mat_red = mat("marker_red", (0.95, 0.10, 0.10, 1))
mat_grid = mat("grid", (0.05, 0.05, 0.05, 1))
mat_major = mat("grid_major", (0.90, 0.45, 0.10, 1))
mat_axis = mat("grid_axis", (0.10, 0.85, 0.25, 1))

def add_rod(p1, p2, r, m):
    p1 = Vector(p1); p2 = Vector(p2)
    d = p2 - p1
    bpy.ops.mesh.primitive_cylinder_add(vertices=8, radius=r, depth=d.length, location=(p1 + p2) / 2)
    ob = bpy.context.active_object
    ob.rotation_mode = 'QUATERNION'
    ob.rotation_quaternion = d.to_track_quat('Z', 'Y')
    ob.data.materials.append(m)

def grid_front(y_plane, xr, zr):
    for i in range(int(xr[0] * 10), int(xr[1] * 10) + 1):
        m = mat_axis if i == 0 else (mat_major if i % 5 == 0 else mat_grid)
        add_rod((i / 10, y_plane, zr[0]), (i / 10, y_plane, zr[1]), 0.003 if m is mat_grid else 0.005, m)
    for j in range(int(zr[0] * 10), int(zr[1] * 10) + 1):
        m = mat_axis if j % 10 == 0 else (mat_major if j % 5 == 0 else mat_grid)
        add_rod((xr[0], y_plane, j / 10), (xr[1], y_plane, j / 10), 0.003 if m is mat_grid else 0.005, m)

def grid_side(x_plane, yr, zr):
    for i in range(int(yr[0] * 10), int(yr[1] * 10) + 1):
        m = mat_axis if i == 0 else (mat_major if i % 5 == 0 else mat_grid)
        add_rod((x_plane, i / 10, zr[0]), (x_plane, i / 10, zr[1]), 0.003 if m is mat_grid else 0.005, m)
    for j in range(int(zr[0] * 10), int(zr[1] * 10) + 1):
        m = mat_axis if j % 10 == 0 else (mat_major if j % 5 == 0 else mat_grid)
        add_rod((x_plane, yr[0], j / 10), (x_plane, yr[1], j / 10), 0.003 if m is mat_grid else 0.005, m)

grid_front(-2.0, (-1.2, 1.2), (1.6, 4.6))
grid_side(2.0, (-1.2, 1.2), (1.6, 4.6))

mat_text = mat("label_text", (0.98, 0.85, 0.10, 1))
SHORT = {
    "shoulder_left_pitch": "L shoulder (13)",
    "shoulder_right_abduction": "R shoulder (6)",
    "elbow_left_flex": "L elbow (3)",
    "elbow_right_flex": "R elbow (8)",
    "wrist_left": "L wrist",
    "wrist_right": "R wrist",
    "head_yaw": "head yaw (1)",
    "head_pitch": "head pitch (2)",
}
for o in empties:
    bpy.ops.mesh.primitive_uv_sphere_add(segments=24, ring_count=16, radius=0.04, location=o.location)
    s = bpy.context.active_object
    s.name = "marker_" + o.name
    s.data.materials.append(mat_red)
    cu = bpy.data.curves.new("label_" + o.name, type='FONT')
    cu.body = SHORT.get(o.name, o.name)
    cu.size = 0.055
    cu.align_x = 'CENTER'
    t = bpy.data.objects.new("label_" + o.name, cu)
    t.location = (o.location[0], o.location[1] - 0.08, o.location[2] + 0.085)
    t.rotation_euler = (math.radians(90), 0, 0)   # Face the -Y camera
    cu.materials.append(mat_text)
    sc.collection.objects.link(t)

sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.light = 'STUDIO'
sc.display.shading.color_type = 'MATERIAL'
sc.render.resolution_x = 1000
sc.render.resolution_y = 1000

def render(name, loc, target, ortho_scale, xray=True):
    sc.display.shading.show_xray = xray
    sc.display.shading.xray_alpha = 0.22
    cam_data = bpy.data.cameras.new(name)
    cam = bpy.data.objects.new(name, cam_data)
    sc.collection.objects.link(cam)
    cam.location = Vector(loc)
    cam.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()
    cam_data.type = 'ORTHO'
    cam_data.ortho_scale = ortho_scale
    sc.camera = cam
    sc.render.filepath = os.path.join(outdir, name + ".png")
    bpy.ops.render.render(write_still=True)
    print("rendered", sc.render.filepath)

render("final_front_arms", (0, -6, 2.9), (0, 0, 2.9), 2.6, True)
render("final_side_arms", (6, 0, 2.9), (0, 0, 2.9), 2.6, True)
render("final_front_head", (0, -6, 4.0), (0, 0, 4.0), 1.0, True)
render("final_front_full", (0, -8, 2.35), (0, 0, 2.35), 5.2, False)
print("labels added")
print("NOTE 1000px/ortho；front: 右=+X 上=+Z；side(+X): 右=+Y 上=+Z")
