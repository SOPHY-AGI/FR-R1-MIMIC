# Console 3D Model: Symmetric Standing Pose + 27 Joints

> Historical document: intermediate .blend files referenced here (`model/initial.blend`,
> `model/robot_console_symmetric.blend`, `model/robot_servo_map.blend`) were removed in cleanup;
> the documentation identifies `model/robot_console_rig_live.blend` and `model/*.json` as retained data.
> The opening/rebuild commands below are historical.

Generated: 2026-11-26
Source model: `model/initial.blend` (no base/support rod, 660,069 vertices, total height 4.512).
Console reference: upstream `figurobot-console` repository (commit `bc370e7`)
`figurobot-console.html` → `SERVO_IDS` / `SKELETON`。

## Changes Made

1. **Symmetric standing pose**
   - Body (`z < 3.90`) uses Blender `Symmetrize` from the **+X side (robot's left half)**,
     mirroring both sides into the same stance: both hands at the same depth, both legs at the same depth, feet aligned.
   - The head/face consists of many small independent pieces. Mirroring directly about x=0 would produce two faces;
     instead, smoothly recenter the head as a whole along X (approximately -0.1095), and lower it 0.035 into the collar.
   - Result: symmetric standing pose from front and side; original face shape preserved without a duplicate face.
2. **Joint layout matches the console `SKELETON` exactly**
   - Copy all 27 IDs, names, parent-child relationships and local axes from the console.
   - Head 2, left arm 4, right arm 4, waist 5, left leg 6, right leg 6 = **27**.
   - Place joints at actual symmetric mesh positions (shoulder/elbow/wrist located in stage 1; waist/leg estimated from mesh axes).
3. **Mark joints with Empties and colored spheres**
   - Empty parent-child chain matches console `SKELETON` parent chain.
   - Empty custom properties: `servo_id`, `console_name`, `axis_console`, `group`.
   - Sphere number = servo ID; colors: yellow head, blue left arm, orange right arm, green waist, cyan left leg, purple right leg.

## 27-Joint Table

Coordinates are in model units; Z is up; the robot's own left side is +X.
`axis` is the local rotation axis from console `SKELETON` (console coordinates: x=left/right, y=up/down, z=front/back).

| ID | Joint name (English description and legacy label) | Parent | axis | Position (x, y, z) | Region |
|---|---|---|---|---|---|
| 1 | Head yaw (`头Y`) | 2 | y | 0.000, -0.030, 3.920 | Head |
| 2 | Neck pitch (`颈P`) | 17 | x | 0.000, -0.030, 3.840 | Head |
| 3 | Left shoulder pitch (`左肩P`) | 17 | x | 0.430, 0.160, 3.520 | Left arm |
| 4 | Left shoulder roll (`左肩R`) | 3 | z | 0.510, 0.160, 3.475 | Left arm |
| 6 | Left elbow pitch (`左肘P`) | 4 | x | 0.530, 0.315, 3.000 | Left arm |
| 8 | Left wrist pitch (`左腕P`) | 6 | x | 0.693, 0.281, 2.407 | Left arm |
| 7 | Right shoulder pitch (`右肩P`) | 17 | x | -0.430, 0.160, 3.520 | Right arm |
| 9 | Right shoulder roll (`右肩R`) | 7 | z | -0.510, 0.160, 3.475 | Right arm |
| 11 | Right elbow pitch (`右肘P`) | 9 | x | -0.530, 0.315, 3.000 | Right arm |
| 13 | Right wrist pitch (`右腕P`) | 11 | x | -0.693, 0.281, 2.407 | Right arm |
| 12 | Waist yaw (`腰Y`) | Pelvis | y | 0.000, -0.020, 2.550 | Waist |
| 15 | Waist pitch (`腰P`) | 12 | x | 0.000, -0.020, 2.700 | Waist |
| 14 | Waist roll (`腰R`) | 15 | z | 0.000, -0.020, 2.850 | Waist |
| 16 | Chest pitch (`胸P`) | 14 | x | 0.000, -0.020, 3.020 | Waist |
| 17 | Chest roll (`胸R`) | 16 | z | 0.000, -0.020, 3.180 | Waist |
| 19 | Left hip pitch (`左髋P`) | Pelvis | x | 0.175, -0.010, 2.320 | Left leg |
| 21 | Left hip roll (`左髋R`) | 19 | z | 0.235, -0.010, 2.370 | Left leg |
| 29 | Left hip yaw (`左髋Y`) | 21 | y | 0.175, -0.010, 2.420 | Left leg |
| 23 | Left knee pitch (`左膝P`) | 29 | x | 0.320, 0.000, 1.510 | Left leg |
| 25 | Left ankle pitch (`左踝P`) | 23 | x | 0.355, 0.250, 0.470 | Left leg |
| 27 | Left ankle roll (`左踝R`) | 25 | z | 0.355, 0.250, 0.560 | Left leg |
| 20 | Right hip pitch (`右髋P`) | Pelvis | x | -0.175, -0.010, 2.320 | Right leg |
| 22 | Right hip roll (`右髋R`) | 20 | z | -0.235, -0.010, 2.370 | Right leg |
| 30 | Right hip yaw (`右髋Y`) | 22 | y | -0.175, -0.010, 2.420 | Right leg |
| 24 | Right knee pitch (`右膝P`) | 30 | x | -0.320, 0.000, 1.510 | Right leg |
| 26 | Right ankle pitch (`右踝P`) | 24 | x | -0.355, 0.250, 0.470 | Right leg |
| 28 | Right ankle roll (`右踝R`) | 26 | z | -0.355, 0.250, 0.560 | Right leg |

> The shoulder P/R spheres are almost coincident in the console; to avoid overlap, the table moves the displayed shoulder R position outward/downward
> by about 0.09. Use shoulder P for the actual rotation axis position.

## Important: This Is the Console Mapping, Not Measured Hardware Mapping

- The console treats **11 as right elbow** and the head as 1/2 only; this model follows that: 11 = right elbow pitch.
- Physical measurements on 2026-11-17 found **11 = third head channel**, 4/7 = two left wrist channels, and 9 = right wrist,
  with asymmetric arms (left 4, right 3).
- Therefore:
  - For **visual agreement** with console 3D preview/joint sliders, use this version, `robot_console_symmetric.blend`.
  - For agreement with **actual robot motion**, use the earlier `robot_servo_map.blend` / `servo_joints.json`.
  - Do not mix versions; otherwise sending 11 moves the model's right elbow but the physical robot's head.

## Known Minor Issues

- **Small seam on the left collar:** head/collar are separate pieces that became misaligned after body mirroring and head recentering.
  Does not affect joint layout; a future revision could add a collar fold or retopologize.
- **Not perfectly mirrored:** body mirrored from +X; face preserves original mesh (recentered, not mirrored),
  so facial details may retain very slight left/right differences.
- **No rig/skinning yet in this historical version:** the 27 joints are parented Empties; the mesh does not follow them.
  To control the model through the console, the next steps are:
  1. Generate an Armature from the 27 Empties (parenting/axes already match the console).
  2. Skin the model (or use rigid weights for separate hard parts).
  3. Map console 0–360° angles to bone local rotations (axis already stored in JSON/Empties).

## Files

| File | Description |
|---|---|
| `model/robot_console_symmetric.blend` | **Open this** in the historical workflow: symmetric pose + 27-joint console layout |
| `model/console_joints.json` | 27-joint table (ID/name/parent/axis/coordinates; rerun script after edits) |
| `scripts/build_console_symmetric.py` | Rebuild from `model/initial.blend` (symmetrize + place joints + save) |
| `scripts/render_console_symmetric.py` | Two-pass Workbench rendering + composite validation image |
| `out/console_symmetric/front.png` | Full front view |
| `out/console_symmetric/back.png` | Full back view |
| `out/console_symmetric/left.png`, `right.png` | Left/right side views |
| `out/console_symmetric/head_*.png` | Head/neck close-ups |
| `out/console_symmetric/torso_*.png` | Waist/shoulder close-ups |
| `out/console_symmetric/legs_*.png` | Knee/ankle close-ups |

## Opening and Inspection

1. View `out/console_symmetric/front.png`, `left.png` and `head_front.png` directly.
2. Open in Blender 5.3:
   ```bat
   "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
     "<repo-root>\model\robot_console_symmetric.blend"
   ```
3. Numpad **1** front, **3** side, **Ctrl+1** back; without a numpad press **`~`** to choose a view.
4. Outliner：
   - `CONSOLE_JOINTS`: 27 parented Empties (parent chain = console SKELETON)
   - `CONSOLE_MARKERS`: colored spheres
   - `CONSOLE_LABELS_F` / `CONSOLE_LABELS_B` (back hidden by default)
   - `CONSOLE_CAMERAS`: 11 orthographic cameras
5. Select a sphere or legacy object `C03_左肩P` and inspect **Object Properties > Custom Properties** for
   `servo_id` / `console_name` / `axis_console` / `group`。
6. Select `README_console_model` in the Text Editor for embedded instructions.
7. In the Outliner expand the legacy chain `C12_腰Y → C15_腰P → C14_腰R → C16_胸P → C17_胸R`
   to verify that the parent-child chain matches the console.
