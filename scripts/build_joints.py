"""Stage 1: place joint Empties in the model according to model/joints_placed.json; save as model/robot_joints.blend.

Usage:
    blender -b model/initial.blend --python scripts/build_joints.py
Does not modify model/initial.blend.
"""
import bpy
import json
import os

HERE = os.path.dirname(os.path.abspath(bpy.data.filepath)) if bpy.data.filepath else os.getcwd()
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = os.path.join(ROOT, "model", "joints_placed.json")
OUT = os.path.join(ROOT, "model", "robot_joints.blend")

with open(SRC, encoding="utf-8") as f:
    data = json.load(f)

# Place joint Empties in a separate collection for easy selection/hiding in Blender
coll = bpy.data.collections.get("JOINTS")
if coll is None:
    coll = bpy.data.collections.new("JOINTS")
    bpy.context.scene.collection.children.link(coll)

# Clear existing Empties of the same names (the script is repeatable)
for j in data["joints"]:
    old = bpy.data.objects.get(j["name"])
    if old is not None:
        bpy.data.objects.remove(old, do_unlink=True)

for j in data["joints"]:
    e = bpy.data.objects.new(j["name"], None)
    e.empty_display_type = 'PLAIN_AXES'
    e.empty_display_size = 0.12
    e.location = j["pos"]
    e["servo_id"] = j["servo_id"] if j["servo_id"] is not None else -1
    coll.objects.link(e)
    print("EMPTY %-24s servo=%-4s pos=%s" % (j["name"], j["servo_id"], j["pos"]))

bpy.context.preferences.filepaths.save_version = 0   # Do not create .blend1 backups
bpy.ops.wm.save_as_mainfile(filepath=OUT)
print("saved:", OUT)
