# Figurobot 3D Model Servo Joint Verification

> Historical document: .blend files such as `model/initial.blend` and `model/robot_servo_map.blend`
> were removed; the documentation identifies `model/servo_joints.json` and `model/robot_console_rig_live.blend` as retained.
> The opening/rebuild commands below are historical.

Audit date: 2026-11-26
Subject: `model/initial.blend` (no base/support rod, height 4.512 model units, faces -Y).
Reference: upstream `figurobot-console` repository (`<console-repo-url>`,
local clone `<path-to-console-repo>`, commit `bc370e7`),
`figurobot-console.html` (`SERVO_IDS` line 801; `JOINT_NAMES` line 816;
`SKELETON` line 1969).
Measured mapping sources: `mimic_config.json` + physical robot calibration records from 2026-11-17.

## Conclusions (Read First)

1. **The model itself has no rig:** `model/initial.blend` has only one mesh, `node_0`,
   with 660,069 vertices, no Armature, skin weights or parent-child hierarchy. The joints are currently
   Empty markers, not movable bones.
2. The console lists **27 installed servos** (`1,2,3,4,6,7,8,9,11,12,13,14,15,16,17,19,20,
   21,22,23,24,25,26,27,28,29,30`; missing 5/10/18/31/32), so the model should have **27 joint positions**.
3. Stage 1 placed only **8 Empties**: six with servo IDs (1, 2, 3, 6, 8, 13) and two unnumbered wrist positions.
   **Against the 27 installed servos, original coverage was 6/27 (9/27 counting position markers).**
4. This revision completes **27/27**:
   - **9 solid spheres** = located/measured on hardware (1, 2, 3, 4, 6, 7, 8, 9, 13).
   - **18 hollow wireframe spheres** = estimates based on console topology and mesh sections, **pending verification** (11, 5 waist, 12 legs).
5. The model is **asymmetric**, not mirrored: right leg forward, left leg back; left arm slightly back, right arm slightly forward.
   Joint coordinates follow actual model pose, not a symmetric template.

## Count Verification (Parsing the Console File)

Direct parsing of `figurobot-console.html` gives:

| Item | Count | Description |
|---|---|---|
| `SERVO_IDS` installed IDs | **27** | 1,2,3,4,6,7,8,9,11,12,13,14,15,16,17,19,20,21,22,23,24,25,26,27,28,29,30 |
| Uninstalled IDs | 5 | 5,10,18,31,32 (32 bus ID slots, 27 installed, not 32 joints) |
| `SKELETON` rows | 28 | Includes pelvis root `骨盆` (servoId=null); rows with servo IDs = **27** |
| `SKELETON` servo IDs | **27** | Matches `SERVO_IDS` exactly; no omissions, duplicates or extras |
| `JOINT_NAMES` entries | **27** | Same 27 IDs |
| Model `servo_joints.json` | **27** | Exactly equals `SERVO_IDS` set; `SERVO_JOINTS` has 27 Empties, `SERVO_MARKERS` 27 spheres |

**Total: 27 versus 27, correct count.**

However, the console and this model differ in **regional distribution** (both totals remain 27):

| Region | Console `SKELETON` | This model (measured hardware mapping) |
|---|---|---|
| Head | 2 (1, 2) | **3** (1, 2, 11) |
| Left arm | 4 (3, 4, 6, 8) | 4 (13, 3, 4, 7) |
| Right arm | 4 (7, 9, 11, 13) | **3** (6, 8, 9) |
| Waist | 5 (12, 14, 15, 16, 17) | 5 (same) |
| Left leg | 6 (19, 21, 23, 25, 27, 29) | 6 (same) |
| Right leg | 6 (20, 22, 24, 26, 28, 30) | 6 (same) |
| **Total** | **27** | **27** |

Reason: measurements identify 11 as the third head channel, while the console guessed right elbow. ID 11 therefore moves from right arm to head,
not an omission or duplicate. Roles for 3/6/8/13 also follow measurements; total unchanged.

### Why the Arms Are Asymmetric

Separate two issues:

**1) Servo DOF distribution (hardware vs console inference)**

- 27 installed servos: legs 12 + waist 5 = 17, leaving **10 for the upper body**.
- Console assumes bilateral symmetry: head 2 + left arm 4 + right arm 4 = 10.
- Recorded hardware measurements: head 3 (1, 2, 11) + left arm 4 (13, 3, 4, 7) + right arm 3 (6, 8, 9) = 10.
- The difference is **ID 11**: console guessed right elbow; measurement indicates third head channel. Still 10 upper-body /
  27 whole-body joints; 11 is reassigned from arm to head.
- 4/7 are two left wrist channels, 9 is right wrist, so the left wrist has an extra axis. Left shoulder 13 is forward/back pitch,
  right shoulder 6 is abduction; the two shoulder axes also differ.
- This reflects the recorded robot servo distribution, not misplaced model joints. Console `SKELETON` comments state
  that its mapping was inferred from bilateral symmetry rather than measured hardware.

**2) Model standing pose (mesh itself)**

- Source mesh is not a symmetric T-pose: left shoulder y=+0.160 / right shoulder y=-0.100; left elbow y=+0.315 /
  right elbow y=-0.156; left ankle y=+0.250 / right ankle y=-0.190.
- Thus **left arm and leg are farther back; right arm and leg are farther forward**. Joints follow actual mesh positions,
  without mirroring.
- Symmetric binding requires repositioning the mesh into a symmetric pose (or mirroring one side) first;
  changing only the joint markers is insufficient.

**Strength of Evidence (Important)**

- IDs 3, 6, 8, 13 have individual probe records from 2026-11-17 (top of `calibrate_robot.py`).
- IDs 1, 2, 4, 7, 9, 11 are based on on-site observations + `mimic_config.json`; raw per-joint
  logs are not in the repository. For confirmation, individually enable joints in the console and jog 30–60 ticks
  to observe which arm/hand/head moves. The robot will move; clear the area first.
- Why the manufacturer chose this allocation (head 3 axes, left wrist 2, right wrist 1) cannot be established without an official joint table.
  Only the recorded allocation of the 27-servo budget is known. The additional head/wrist axes
  may support expression/waving, but that is speculation.

## Important: Do Not Rely on the Console HTML Joint Table Alone

Console `JOINT_NAMES` / `SKELETON` comments describe mapping inferred from bilateral symmetry. Recorded measurements
(`mimic_config.json`) differ substantially:

| Servo ID | Console HTML | 2026-11-17 measured hardware |
|---|---|---|
| 3 | Left shoulder A | **Left elbow** |
| 4 | Left shoulder B | **Left wrist A** |
| 6 | Left elbow | **Right shoulder abduction** |
| 7 | Right shoulder A | **Left wrist B** |
| 8 | Left wrist | **Right elbow** |
| 9 | Right shoulder B | **Right wrist** |
| 11 | Right elbow | **Third head channel** |
| 13 | Right wrist | **Left shoulder forward lift (pitch)** |

This table therefore uses **measured mappings for head/arms**. Waist (12/14/15/16/17) and legs (19–30)
retain console topology names because no contradictory measurements were recorded. The arm DOFs are asymmetric:

- Left arm 4: 13 shoulder pitch + 3 elbow + 4/7 two wrist channels.
- Right arm 3: 6 shoulder abduction + 8 elbow + 9 wrist.
- Head 3: 1 head yaw + 2 head pitch + 11 third head channel.
- Waist 5 + left leg 6 + right leg 6.

## 27-Joint Position Table

Legend: ● = solid sphere (located/measured); ○ = hollow wireframe sphere (estimated, pending verification).
Coordinates in model units; Z up; robot's own left side = +X.

| Marker | ID | Name | Position (x, y, z) | Status | Basis/source |
|---|---|---|---|---|---|
| ● | 1 | Head yaw | 0.000, -0.030, 3.940 | Measured; position corrected | Stage 1 head_yaw; measured 1=head yaw; Z corrected from 4.060 to neck |
| ● | 2 | Head pitch | 0.000, -0.030, 3.760 | Measured; position corrected | Stage 1 head_pitch; measured 2=head pitch; Z corrected from 4.100 to neck |
| ● | 3 | Left elbow | 0.530, 0.315, 3.000 | Measured | Stage 1 location + measured 3=left elbow |
| ● | 4 | Left wrist A | 0.693, 0.281, 2.407 | Existing position; new ID assignment | Stage 1 wrist_left; measured 4=one of two left wrist channels |
| ● | 6 | Right shoulder abduction | -0.435, -0.100, 3.470 | Measured | Stage 1 location + measured 6=right shoulder abduction |
| ● | 7 | Left wrist B | 0.669, 0.286, 2.494 | Existing position; new ID assignment | Stage 1 wrist_left shifted 0.09 toward elbow; measured 7=one of two left wrist channels |
| ● | 8 | Right elbow | -0.470, -0.156, 3.003 | Measured | Stage 1 location + measured 8=right elbow |
| ● | 9 | Right wrist | -0.597, -0.215, 2.350 | Existing position; new ID assignment | Stage 1 wrist_right; measured 9=right wrist |
| ○ | 11 | Third head channel | 0.000, -0.030, 3.850 | Estimated; pending verification | Measured 11=third head channel; estimated position from three serial neck axes |
| ○ | 12 | Waist yaw | 0.000, -0.020, 2.550 | Estimated; pending verification | Console topology 12=waist yaw; torso centerline estimate |
| ● | 13 | Left shoulder pitch | 0.430, 0.160, 3.520 | Measured | Stage 1 location + measured 13=left shoulder forward lift |
| ○ | 14 | Waist roll | 0.000, -0.020, 2.700 | Estimated; pending verification | Console topology 14=waist roll; torso centerline estimate |
| ○ | 15 | Waist pitch | 0.000, -0.020, 2.850 | Estimated; pending verification | Console topology 15=waist pitch; torso centerline estimate |
| ○ | 16 | Chest pitch | 0.000, -0.020, 3.020 | Estimated; pending verification | Console topology 16=chest pitch; torso centerline estimate |
| ○ | 17 | Chest roll | 0.000, -0.020, 3.180 | Estimated; pending verification | Console topology 17=chest roll; torso centerline estimate |
| ○ | 19 | Left hip pitch | 0.175, -0.010, 2.320 | Estimated; pending verification | Extrapolated left thigh axis + console 19=left hip pitch |
| ○ | 20 | Right hip pitch | -0.240, -0.095, 2.320 | Estimated; pending verification | Extrapolated right thigh axis + console 20=right hip pitch |
| ○ | 21 | Left hip roll | 0.235, -0.010, 2.370 | Estimated; pending verification | Three serial hip axes, offset 0.06 outward; console 21=left hip roll |
| ○ | 22 | Right hip roll | -0.300, -0.095, 2.370 | Estimated; pending verification | Three serial hip axes, offset 0.06 outward; console 22=right hip roll |
| ○ | 23 | Left knee | 0.320, 0.000, 1.510 | Estimated; pending verification | Mesh knee narrowing/seam z≈1.50; console 23=left knee |
| ○ | 24 | Right knee | -0.265, -0.330, 1.510 | Estimated; pending verification | Mesh knee narrowing/seam z≈1.51; console 24=right knee |
| ○ | 25 | Left ankle pitch | 0.355, 0.250, 0.470 | Estimated; pending verification | Lower end of shin axis z≈0.47; console 25=left ankle pitch |
| ○ | 26 | Right ankle pitch | -0.262, -0.190, 0.470 | Estimated; pending verification | Lower end of shin axis z≈0.47; console 26=right ankle pitch |
| ○ | 27 | Left ankle roll | 0.355, 0.250, 0.560 | Estimated; pending verification | Two serial ankle axes, offset 0.09 upward; console 27=left ankle roll |
| ○ | 28 | Right ankle roll | -0.262, -0.190, 0.560 | Estimated; pending verification | Two serial ankle axes, offset 0.09 upward; console 28=right ankle roll |
| ○ | 29 | Left hip yaw | 0.175, -0.010, 2.420 | Estimated; pending verification | Three serial hip axes, offset 0.10 upward; console 29=left hip yaw |
| ○ | 30 | Right hip yaw | -0.240, -0.095, 2.420 | Estimated; pending verification | Three serial hip axes, offset 0.10 upward; console 30=right hip yaw |

## Corrections in This Revision

- **Lower head joints 1 and 2:** stage 1 used z=4.060 / 4.100, which rendered at cheek/eye level
  (see `out/align/final_front_head.png`), not the rotation axis. They were moved into the neck/collar
  to 3.940 / 3.760, with third channel 11 between them (3.850). Positions still require physical neck verification.
- **Wrist IDs 4, 7, 9:** stage 1 had two unnumbered wrist points; this revision splits them according to measured mapping into left wrist A/B
  (4, 7; separated by 0.09 along forearm) and right wrist 9.
- **18 new estimates for ID 11, waist and legs:** the model is a clothed/shod continuous mesh, with waist and hips obscured by the skirt.
  Positions were estimated from torso centerline, leg axes and knee/ankle narrowing without disassembly; actual servo centers are not guaranteed.
- **All joints other than head/arms retain console topology:** P/R/Y naming for 12/14/15/16/17 and 19–30 comes from
  `SKELETON`. If actual measurements differ, measurements take precedence.

## Files

| File | Description |
|---|---|
| `model/robot_servo_map.blend` | **Open this** in the historical workflow: 27 joint Empties + colored spheres + ID numbers + legend + 11 orthographic cameras |
| `model/servo_joints.json` | Joint table (single source of data for script; edit coordinates and rerun) |
| `scripts/build_servo_map.py` | Generate .blend from JSON (does not modify `initial.blend`) |
| `scripts/render_servo_map.py` | Two-pass Workbench rendering + composite validation image |
| `out/servo_map/front.png` | Full front view with legend and IDs |
| `out/servo_map/back.png` | Full back view with rear numbers/legend |
| `out/servo_map/left.png`, `right.png` | Left/right side views (sphere positions only) |
| `out/servo_map/head_*.png` | Neck close-ups |
| `out/servo_map/torso_*.png` | Waist/hip close-ups |
| `out/servo_map/legs_*.png` | Knee/ankle close-ups |

## Opening and Inspection

### Method A: View the Renders (Fastest)

Open `out/servo_map/front.png`, `back.png`, `torso_front.png` and `legs_front.png`.
Solid spheres = located; hollow wireframe spheres = estimates pending verification; sphere numbers are servo IDs.

### Method B: Open in Blender (Rotate/Select/Edit Coordinates)

1. **Blender 5.3** was installed on the test machine:
   `D:\Program Files\Blender Foundation\Blender 5.3\blender.exe`
   (desktop shortcut "Blender 5.3").
2. Double-click `model/robot_servo_map.blend`. If .blend is not associated with Blender,
   open Blender → **File > Open** → select the file. Alternatively use the command line:
   ```bat
   "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
     "<repo-root>\model\robot_servo_map.blend"
   ```
3. After opening:
   - Numpad **1** = front, **3** = right, **Ctrl+1** = back, **7** = top.
   - Without a numpad, press **`~`** (left of 1) for the view pie menu; select Front / Back / Right.
   - **Numpad 0** = camera view; current scene camera is front `CAM_front`.
   - Drag middle mouse to orbit, scroll to zoom, Shift+middle mouse to pan.
   - **Z** → Solid / Wireframe / X-Ray to change display mode.
   - Colored spheres have **In Front** enabled, so Solid mode shows them through the body (including internal joints).
4. Collections in the upper-right **Outliner**:
   - `SERVO_JOINTS`: 27 joint Empties (actual position source).
   - `SERVO_MARKERS`: colored spheres (solid/hollow).
   - `SERVO_LABELS_F`: front ID numbers.
   - `SERVO_LABELS_B`: rear IDs + rear legend (hidden in viewport by default; enable for back view).
   - `SERVO_LEGEND`: front legend.
   - `SERVO_CAMERAS`: 11 orthographic cameras (front/back/left/right/head/torso/legs).
5. Select a colored sphere (or `J13_shoulder_left_pitch` in Outliner); in
   **Object Properties (orange square tab at lower right) > Custom Properties**, view
   `servo_id`、`role`、`role_zh`、`status`、`origin`。
6. For a text summary, switch any area to **Text Editor**, select `README_servo_map` at top left.
7. Back view: **Ctrl+Numpad 1**, then enable `SERVO_LABELS_B` visibility in Outliner.

### Regeneration

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/initial.blend --python scripts/build_servo_map.py

"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_servo_map.blend --python scripts/render_servo_map.py
```

To change coordinates, edit only `pos` in `model/servo_joints.json`, then rerun the two commands above.

## Recommended Next Steps

1. **Verify the 18 hollow spheres first:** knee/ankle seams are visible on mesh, but waist/hips are hidden by clothing; use hardware disassembly
   or side-view photos to confirm. After confirmation, set `status` to `confirmed` and correct coordinates.
2. **Build a rig next:** these 27 positions are only Empties. Driving the actual model requires Armature +
   skinning weights (or rigid parenting for hard components). That is the next phase, not part of this revision.
3. Respect the measured left/right asymmetry: do not mirror the binding based on `SKELETON`.
