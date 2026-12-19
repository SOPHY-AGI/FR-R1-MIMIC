# Rig/Skinning Audit: Body Regions, Directions and Bilateral Symmetry

> Historical document: the audited `model/robot_console_rig.blend` was removed; the documented retained rig is
> `model/robot_console_rig_live.blend` (same `CONSOLE_RIG` topology, reduced to 10%).

Date: 2026-11-26
Subject: `model/robot_console_rig.blend` (27 console joints + pelvis root).
Configuration: `model/joints_3d.json` (axis + sign).

## 1. Does Each Joint Move the Correct Body Region?

Measure the bounds of the dominant vertex group for each vertex (`scripts/audit_rig_parts.py`):

| Bone | Vertex count | x range | z range | Assessment |
|---|---|---|---|---|
| C04 Left shoulder roll (upper arm) | 20170 | +0.32…+0.62 | +2.97…+3.78 | Upper arm |
| C06 Left elbow pitch (forearm) | 18973 | +0.45…+0.77 | +2.38…+3.02 | Forearm |
| C08 Left wrist pitch (hand) | 22101 | +0.45…+0.81 | +1.96…+2.44 | Hand/wrist |
| C29 Left hip yaw (thigh) | 17325 | +0.04…+0.45 | +1.46…+2.33 | Thigh |
| C23 Left knee pitch (shin) | 37408 | +0.16…+0.47 | +0.32…+1.52 | Shin |
| C25/C27 Left foot | 28251/20684 | +0.19…+0.66 | +0.07…+0.87 | Foot/shoe |
| C01 Head | 71992 | -0.25…+0.25 | +3.87…+4.55 | Head |
| C02 Neck | 18181 | -0.26…+0.26 | +3.70…+3.95 | Collar/neck |

**A real error that was fixed:** some hand/wrist vertices had previously been assigned to thigh groups C29/C30
(C29 x extended to 0.75, z to 2.33), so rotating the hip moved the hand with the leg and rotating the shoulder did not move the hand with the arm.
The hand region is now expanded to `|x|>0.42, 1.85<z<2.60`; the thigh groups return to x≤0.45,
and hand groups C08/C13 have x 0.45…0.81, z 1.96…2.44 without mixing.

Remaining issues are not misassigned regions but the model's own kitbash seams: elbows/knees/wrists/ankles are separate components,
so extreme bends expose existing seams. Skirt/pelvis (P00) remains stationary by design; waist twist produces a bright band where skirt layers overlap.

## 2. Are Directions Consistent (Left/Right Mirror)?

`scripts/audit_joint_directions.py` applies the same console angle +20° to paired left/right joints,
then compares mirrored probe-point errors (0 = exact bilateral symmetry).

| Joint pair | Rest error | Same-sign error (before sign) | Opposite-sign error | Current sign |
|---|---|---|---|---|
| Shoulder pitch 3 / 7 | 0 | 0.0000 | 0.7658 | +1 |
| **Shoulder roll 4 / 9** | 0 | **0.7412** | 0.0000 | **-1** |
| Elbow pitch 6 / 11 | 0 | 0.0000 | 0.4063 | +1 |
| Wrist pitch 8 / 13 | 0 | 0.0000 | 0.1649 | +1 |
| Hip pitch 19 / 20 | 0 | 0.0000 | 1.2170 | +1 |
| **Hip roll 21 / 22** | 0 | **1.2408** | 0.0000 | **-1** |
| **Hip yaw 29 / 30** | 0 | **0.2163** | 0.0000 | **-1** |
| Knee pitch 23 / 24 | 0 | 0.0000 | 0.6720 | +1 |
| Ankle pitch 25 / 26 | 0 | 0.0000 | 0.1818 | +1 |
| **Ankle roll 27 / 28** | 0 | **0.1368** | 0.0000 | **-1** |

Therefore, in `joints_3d.json`:

- 9、22、28、30 → `sign: -1`
- All others → `sign: +1`.
- `axis` retains x/y/z from console `SKELETON`.

After applying sign, the same-sign mirror error for all ten pairs becomes **0.000000**.
Individual joint directions also mirror correctly, for example:

- Shoulder abduction: left +X / right -X (both outward).
- Hip abduction: left +X / right -X.
- Hip yaw: left -X / right +X.
- Ankle roll: left -X / right +X.
- Shoulder/elbow/knee/ankle pitch: identical left/right y/z displacement.

### Midpoint/Neutral Direction Conventions

| Joint | Positive-angle direction |
|---|---|
| 1 Head yaw | Rotate toward robot's left |
| 2 Neck pitch | Lower head/forward |
| 12 Waist yaw | Upper body rotates left |
| 15 Waist pitch / 16 Chest pitch | Bend forward |
| 14 Waist roll / 17 Chest roll | Tilt toward robot's right |
| 3/7 Shoulder pitch | Arm swings backward and upward |
| 6/11 Elbow pitch | Forearm bends backward and upward |
| 8/13 Wrist pitch | Hand bends backward and upward |
| 19/20 Hip pitch | Leg swings backward and upward |
| 23/24 Knee pitch | Shin moves backward (normal knee flexion) |
| 25/26 Ankle pitch | Toes point downward |
| 4/9 Shoulder roll | Abduct outward (after sign correction) |
| 21/22 Hip roll | Abduct outward (after sign correction) |
| 29/30 Hip yaw | Mirrored left/right yaw |
| 27/28 Ankle roll | Mirrored left/right roll |

If a direction appears reversed, change the corresponding joint's `sign` in `joints_3d.json` (+1↔-1).
If the axis is incorrect, change `axis` (x/y/z). Both `scripts/console_pose_math.py` and
`scripts/apply_console_pose.py` read this file.

> Note: the console HTML's built-in 3D preview **does not read** `joints_3d.json`; it still uses the original SKELETON.
> Model motion for 9/22/28/30 is therefore opposite to console 3D preview; this preserves Blender model bilateral symmetry.
> To match console 3D preview exactly, restore these four signs to +1.

## Visual Inspection (All Pairs at +25°)

Renders: `out/rig_audit2/front.png`, `left.png`, `three_quarter.png`.

- Left/right limbs, hands and feet are exact mirrors.
- Still visible:
  - Skirt/pelvis (P00) intentionally does not follow legs; large abduction/backward swing stretches a strip between skirt inner surface and inner thigh.
  - Large shoulder/sleeve abduction exposes thin lining surfaces.
  - Existing model seams at elbows, knees, wrists and ankles.
- These are separations of **kitbash components/clothing shells**, not incorrect left/right or region assignment;
  direction, mirroring and return-to-zero are unaffected. Cleaner results require skirt/sleeve weight painting
  or additional cloth bones.

## 3. Do Left and Right Align at Mid-motion and After Returning to Neutral?

`scripts/audit_mesh_symmetry.py` compares 164,912 mirrored left/right limb vertex pairs.

| Pose | Mean mirror error | Maximum mirror error |
|---|---|---|
| All paired joints +10° (mid-range) | 0.000000 | 0.000000 |
| All paired joints +25° (larger partial range) | 0.000000 | 0.000000 |
| All return to 0° versus rest mesh | — | 0.00000048 |

- Left/right limbs are exact mirrors at both partial ranges.
- Return-to-neutral error is 4.8e-7, floating-point noise; visually an exact return.

## Rerun the Audits

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_rig_parts.py
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_joint_directions.py
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/audit_mesh_symmetry.py
```

## Files Updated in This Revision

- `model/robot_console_rig.blend`: reskinned (hands no longer bound to thighs) + re-embedded `LIVE_CONSOLE`.
- `model/joints_3d.json`: added axis/sign control configuration.
- `scripts/console_pose_math.py`, `scripts/apply_console_pose.py`: read `joints_3d.json` and apply sign.
- `scripts/audit_rig_parts.py`, `scripts/audit_joint_directions.py`, `scripts/audit_mesh_symmetry.py`: three audit scripts.
