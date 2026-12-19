"""Stage 1: render arm close-ups with a coordinate grid to read shoulder/elbow/wrist ball center positions.

Usage:
    blender -b model/initial.blend --python scripts/grid_probe.py -- out/align
Read-only; does not save the .blend file.
"""
import bpy
import math
import os
import sys
from mathutils import Vector

argv = sys.argv
outdir = argv[argv.index("--") + 1] if "--" in argv else "out/align"
outdir = os.path.abspath(outdir)
os.makedirs(outdir, exist_ok=True)

sc = bpy.context.scene

def make_mat(name, rgba):
    m = bpy.data.materials.new(name)
    m.diffuse_color = rgba
    return m

MAT_GRID = make_mat("grid", (0.05, 0.05, 0.05, 1))
MAT_MAJOR = make_mat("grid_major", (0.95, 0.25, 0.10, 1))
MAT_AXIS = make_mat("grid_axis", (0.10, 0.85, 0.25, 1))

def add_rod(p1, p2, r, mat):
    p1 = Vector(p1); p2 = Vector(p2)
    d = p2 - p1
    L = d.length
    bpy.ops.mesh.primitive_cylinder_add(vertices=8, radius=r, depth=L, location=(p1 + p2) / 2)
    ob = bpy.context.active_object
    ob.rotation_mode = 'QUATERNION'
    ob.rotation_quaternion = d.to_track_quat('Z', 'Y')
    ob.data.materials.append(mat)
    return ob

# Front-view grid: y = -2.0 plane (model faces -Y; grid is in front)
YF = -2.0
for i in range(-12, 13):           # x = -1.2 .. 1.2 step 0.1
    x = i * 0.1
    mat = MAT_AXIS if i == 0 else (MAT_MAJOR if i % 5 == 0 else MAT_GRID)
    add_rod((x, YF, 1.6), (x, YF, 4.2), 0.004 if mat is MAT_GRID else 0.007, mat)
for j in range(16, 43):            # z = 1.6 .. 4.2 step 0.1
    z = j * 0.1
    mat = MAT_AXIS if j == 30 else (MAT_MAJOR if j % 5 == 0 else MAT_GRID)
    add_rod((-1.2, YF, z), (1.2, YF, z), 0.004 if mat is MAT_GRID else 0.007, mat)

# Side-view grid: x = +2.0 plane (camera is on the +X side)
XS = 2.0
for i in range(-12, 13):           # y = -1.2 .. 1.2
    y = i * 0.1
    mat = MAT_AXIS if i == 0 else (MAT_MAJOR if i % 5 == 0 else MAT_GRID)
    add_rod((XS, y, 1.6), (XS, y, 4.2), 0.004 if mat is MAT_GRID else 0.007, mat)
for j in range(16, 43):
    z = j * 0.1
    mat = MAT_AXIS if j == 30 else (MAT_MAJOR if j % 5 == 0 else MAT_GRID)
    add_rod((XS, -1.2, z), (XS, 1.2, z), 0.004 if mat is MAT_GRID else 0.007, mat)

sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.light = 'STUDIO'
sc.display.shading.color_type = 'MATERIAL'
sc.render.resolution_x = 1000
sc.render.resolution_y = 1000
sc.render.resolution_percentage = 100

target = Vector((0.0, 0.0, 2.9))

def render(name, loc, ortho_scale):
    cam_data = bpy.data.cameras.new(name)
    cam = bpy.data.objects.new(name, cam_data)
    sc.collection.objects.link(cam)
    cam.location = Vector(loc)
    cam.rotation_euler = (target - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()
    cam_data.type = 'ORTHO'
    cam_data.ortho_scale = ortho_scale
    sc.camera = cam
    sc.render.filepath = os.path.join(outdir, name + ".png")
    bpy.ops.render.render(write_still=True)
    print("rendered", sc.render.filepath, "ortho", ortho_scale, "center", tuple(target))

render("grid_front_arms", (0.0, -6.0, 2.9), 2.6)
render("grid_side_arms", (6.0, 0.0, 2.9), 2.6)
render("grid_front_full", (0.0, -6.0, 2.3), 5.0)
print("NOTE: 画面 1000px / ortho_scale 单位；中心为 target；front 相机图像右=+X 上=+Z；side 相机图像右=+Y 上=+Z")
