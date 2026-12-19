# Console Model Rig and Skinning

> Historical document: `model/robot_console_symmetric.blend` and
> `model/robot_console_rig.blend` were removed during cleanup; the documented retained version uses the same `CONSOLE_RIG`
> with a 10% reduced-polygon runtime model, `model/robot_console_rig_live.blend`.

Date: 2026-11-26
Input model: `model/robot_console_symmetric.blend` (symmetric standing pose + 27 console joints).
Output: `model/robot_console_rig.blend` (28 bones + skinning).
Driver script: `scripts/apply_console_pose.py`.

## Current Contents

In `model/robot_console_rig.blend`:

- Mesh `node_0`: 664,864 vertices, **Armature modifier** added, parent `CONSOLE_RIG`.
- Armature `CONSOLE_RIG`: **28 bones** = pelvis root + 27 servo joints.
- **28 vertex groups**, zero unweighted vertices.
- Bone naming: `C<id>_<name>`, e.g. legacy key `C03_左肩P`, consistent with `console_joints.json` / console.
- Mesh in rest pose exactly matches the symmetric standing model.

## Bone Parent Chain (= Console SKELETON)

```
P00_骨盆
├── C12_腰Y → C15_腰P → C14_腰R → C16_胸P → C17_胸R
│   ├── C02_颈P → C01_头Y
│   ├── C03_左肩P → C04_左肩R → C06_左肘P → C08_左腕P
│   └── C07_右肩P → C09_右肩R → C11_右肘P → C13_右腕P
├── C19_左髋P → C21_左髋R → C29_左髋Y → C23_左膝P → C25_左踝P → C27_左踝R
└── C20_右髋P → C22_右髋R → C30_右髋Y → C24_右膝P → C26_右踝P → C28_右踝R
```

Torso, arms and head are parented to legacy bone `C17_胸R`; legs are parented to the pelvis root, matching
`SKELETON` in `figurobot-console.html`.

## Skinning Method (Why It Looks Slightly Rough)

The model is not a single continuous skin, but **3,572 separate connected components** (clothes, hair, facial features, shoes, etc.).
It therefore uses a hybrid of rigid component weights and smooth torso weights:

| Region | Binding |
|---|---|
| Head/facial features (centroid z>3.92) | `C01_头Y` 100% |
| Neck (3.84<z≤3.92, \|x\|<0.25) | `C02_颈P` 100% |
| Collar/chest (3.6<z≤3.84, \|x\|<0.25) | `C17_胸R` 100% |
| Left/right arm | Nearest bone segment by connected-component centroid: 4/6/8 or 9/11/13, whole component 100% |
| Hand/wrist (\|x\|>0.48, 2.0<z<2.6) | Nearest wrist bone 8/13, 100% |
| Left/right leg | Nearest of 29/23/25/27 or 30/24/26/28, whole component 100% |
| Torso/skirt | Linear smoothing by vertex z across pelvis→12→15→14→16→17 |

- Rigid limb weights are intentional: the model is already componentized, so rigid weighting avoids stretching sleeves/trousers like noodles.
- Tradeoff: extreme elbow/knee/wrist/ankle bends reveal existing model seams (not newly introduced holes).

## Apply Console Poses

### Commands

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend ^
  --python scripts/apply_console_pose.py -- ^
  --pose model/console_pose_demo.json ^
  --render out/console_pose
```

- `--pose <json>`: console joint preset / `/api/pose` readback / flat `{id: angle}` mapping.
- `--demo`: run a built-in demonstration pose without an input file.
- `--render <dir>`: output `front.png`, `left.png`, `three_quarter.png`.
- `--save <path>`: save the posed scene as another .blend file.
- `--relative`: interpret flat `{id: value}` as relative degrees (default absolute angles 0–360).
- `--ortho 6.0`: orthographic rendering camera scale.

Demo renders are in `out/console_pose/front.png`, `left.png`, `three_quarter.png`.

### Supported JSON Formats

**1. Console joint preset (`figurobot-joint-preset-v1`)**

```json
{
  "format": "figurobot-joint-preset-v1",
  "servoIds": [1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30],
  "joints": {
    "1": {"angle": 215, "tick": 2446},
    "3": {"angle": 140, "tick": 1593}
  }
}
```

- Missing IDs are treated as neutral (rel=0).
- If both `angle` and `tick` exist, use `tick`.
- `model/console_pose_demo.json` is a complete example.

**2. `/api/pose` readback**

```json
{"joints": {"3": {"raw": 2500, "angle": 219.8, "online": true}}}
```

If any of `raw` / `tick` / `position` is present, interpret as ticks.

**3. Flat mapping**

```json
{"1": 215, "3": 140, "23": 225}
```

Default values are **absolute angles 0–360**; use `--relative` for relative degrees.

**4. Zero values**

```json
{"zero": 2048, "joints": {...}}
```

Or per joint:

```json
{"zero": {"3": 2100, "8": 2010}, "joints": {...}}
```

Default when unspecified: `2048` (=180°). Zero offsets read from `zero.ini` by the console may be passed directly.

## Angle Conversion (Matches Console 3D Preview)

Logic of console `updatePose3D()`:

```js
relDeg = (raw - zero) * 360 / 4095
group.rotation[axis] = degToRad(relDeg)
```

This script does the same:

```
relDeg_j = (raw_j - zero_j) * 360 / 4095      or   angle_j - zero_j*360/4095
R_j = R_parent * R_axis(relDeg_j)
```

- Console axes are Y-up, facing +Z; mapping to Blender (Z-up, facing -Y):
  - console x → Blender x
  - console y → Blender z
  - console z → Blender -y
- Bone behavior does not depend on its own roll; the script uses
  `matrix_basis = rest^-1 · D_parent^-1 · D_j · rest`
  the local basis of each bone to avoid parent rotation being applied twice to `pose_bone.matrix`.
- 0° = symmetric model standing pose; all `angle=180` / `tick=2048` leaves the model unchanged.

## Known Issues / Limitations

1. **Limbs are rigid components:** large elbow, knee, wrist or ankle bends reveal existing seams/gaps.
   This is a kitbash model structure issue, not missing weights; seamless geometry requires retopology/joint spheres.
2. **Some thin clothing pieces** may lift or appear detached in extreme poses (sleeves, shoulders).
3. **Skirt** has a horizontal bright band when twisting (overlapping layers/z-fighting).
4. **Head/collar** has a small seam (two separate component groups).
5. **Console mapping:** 11 is the right elbow, head only 1/2; physical measurements found 11=third head channel,
   with asymmetric arms. For actual robot motion use `robot_servo_map.blend` / `servo_joints.json`.
6. **No IK/constraints:** direct FK from console angles, without ground contact or penetration prevention.
7. Live linkage was implemented using `scripts/live_console_pose.py` + `patches/console_bridge_targets.patch`;
   see `model/LIVE_CONSOLE.md`.

## Opening and Inspection

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  "<repo-root>\model\robot_console_rig.blend"
```

- Select `CONSOLE_RIG` → **Pose Mode**; rotate any bone and the mesh follows.
- In Outliner, hide `CONSOLE_MARKERS` / `CONSOLE_LABELS_*` / `CONSOLE_LEGEND`
  to view the model alone.
- Bone names include the console servo IDs; compare directly with `console_joints.json`.
- Select `README_console_rig` in Text Editor for embedded instructions.

## Files

| File | Description |
|---|---|
| `model/robot_console_rig.blend` | **Rig + skinning**, used for control in the historical workflow |
| `model/robot_console_symmetric.blend` | Symmetric standing pose + 27 joint markers (no rig) |
| `model/console_joints.json` | 27 joint IDs/parents/axes/coordinates (geometry/rig source) |
| `model/joints_3d.json` | 3D control configuration: axis + sign (9/22/28/30 = -1) |
| `model/RIG_AUDIT.md` | Body region/direction/left-right symmetry audit results |
| `model/console_pose_demo.json` | Demo pose in console preset format |
| `scripts/build_console_rig.py` | Rebuild rig and weights from symmetric model |
| `scripts/apply_console_pose.py` | Apply console pose JSON/preset and render |
| `out/console_pose/*.png` | Demo pose renders |

## Rebuilding

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_symmetric.blend --python scripts/build_console_rig.py
```

Weight classification thresholds are in the `for r in uniq:` branch of `build_console_rig.py`;
alternatively use Blender Weight Paint to adjust a region manually.
