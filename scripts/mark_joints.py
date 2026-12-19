"""Stage 1: render candidate joint positions as red spheres (X-ray translucent mesh) for visual validation.

Usage:
    blender -b model/initial.blend --python scripts/mark_joints.py -- out/align
Read-only; does not save.
"""
import bpy
import os
import sys
from mathutils import Vector

argv = sys.argv
outdir = os.path.abspath(argv[argv.index("--") + 1]) if "--" in argv else "out/align"
os.makedirs(outdir, exist_ok=True)

JOINTS = {
    "shoulder_left_pitch":      (-0.435, -0.105, 3.458),
    "elbow_left_flex":          (-0.469, -0.156, 3.005),
    "wrist_left":               (-0.590, -0.215, 2.337),
    "shoulder_right_abduction": (0.340, 0.186, 3.625),
    "elbow_right_flex":         (0.530, 0.315, 3.008),
    "wrist_right":              (0.700, 0.281, 2.398),
    "head_pitch":               (-0.018, -0.073, 4.056),
    "head_yaw":                 (-0.007, -0.065, 4.065),
}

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

def add_grid_front(y_plane, xr, zr):
    for i in range(int(xr[0] * 10), int(xr[1] * 10) + 1):
        m = mat_axis if i == 0 else (mat_major if i % 5 == 0 else mat_grid)
        add_rod((i / 10, y_plane, zr[0]), (i / 10, y_plane, zr[1]), 0.003 if m is mat_grid else 0.005, m)
    for j in range(int(zr[0] * 10), int(zr[1] * 10) + 1):
        m = mat_axis if j % 10 == 0 else (mat_major if j % 5 == 0 else mat_grid)
        add_rod((xr[0], y_plane, j / 10), (xr[1], y_plane, j / 10), 0.003 if m is mat_grid else 0.005, m)

def add_grid_side(x_plane, yr, zr):
    for i in range(int(yr[0] * 10), int(yr[1] * 10) + 1):
        m = mat_axis if i == 0 else (mat_major if i % 5 == 0 else mat_grid)
        add_rod((x_plane, i / 10, zr[0]), (x_plane, i / 10, zr[1]), 0.003 if m is mat_grid else 0.005, m)
    for j in range(int(zr[0] * 10), int(zr[1] * 10) + 1):
        m = mat_axis if j % 10 == 0 else (mat_major if j % 5 == 0 else mat_grid)
        add_rod((x_plane, yr[0], j / 10), (x_plane, yr[1], j / 10), 0.003 if m is mat_grid else 0.005, m)

add_grid_front(-2.0, (-1.2, 1.2), (1.6, 4.6))
add_grid_side(2.0, (-1.2, 1.2), (1.6, 4.6))

for name, p in JOINTS.items():
    bpy.ops.mesh.primitive_uv_sphere_add(segments=24, ring_count=16, radius=0.04, location=p)
    ob = bpy.context.active_object
    ob.name = "marker_" + name
    ob.data.materials.append(mat_red)

sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.light = 'STUDIO'
sc.display.shading.color_type = 'MATERIAL'
sc.display.shading.show_xray = True
sc.display.shading.xray_alpha = 0.22
sc.render.resolution_x = 1000
sc.render.resolution_y = 1000

def render(name, loc, target, ortho_scale):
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

render("xray_front_arms", (0, -6, 2.9), (0, 0, 2.9), 2.6)
# Shoulder close-ups (front and both side views)
render("close_ls_front", (-0.45, -6, 3.50), (-0.45, 0, 3.50), 0.9)
render("close_rs_front", (0.45, -6, 3.50), (0.45, 0, 3.50), 0.9)
render("close_ls_side", (-6, -0.10, 3.50), (-0.45, -0.10, 3.50), 0.9)
render("close_rs_side", (6, 0.20, 3.50), (0.45, 0.20, 3.50), 0.9)
render("close_le_front", (-0.47, -6, 3.00), (-0.47, 0, 3.00), 0.7)
render("close_re_front", (0.53, -6, 3.00), (0.53, 0, 3.00), 0.7)
render("close_lw_front", (-0.59, -6, 2.34), (-0.59, 0, 2.34), 0.7)
render("close_rw_front", (0.70, -6, 2.40), (0.70, 0, 2.40), 0.7)
render("close_le_side", (-6, -0.16, 3.00), (-0.47, -0.16, 3.00), 0.7)
render("close_re_side", (6, 0.32, 3.00), (0.53, 0.32, 3.00), 0.7)
render("xray_side_arms", (6, 0, 2.9), (0, 0, 2.9), 2.6)
render("xray_front_head", (0, -6, 4.0), (0, 0, 4.0), 1.0)
render("xray_side_head", (6, 0, 4.0), (0, 0, 4.0), 1.0)
print("NOTE 1000px/ortho；front: 右=+X 上=+Z；side(+X): 右=+Y 上=+Z")
