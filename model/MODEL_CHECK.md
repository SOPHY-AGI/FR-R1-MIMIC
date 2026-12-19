# Local 3D Model Joint-by-Joint Verification (Stage 2)

3D-only preview without connecting to the physical robot. Verify the body part,
rotation axis, sign and neutral position for physical servos `3/6/8/13` (head IDs `1/2/11` are read-only inventory).

## Startup

```bash
# Either default Python or the cv2 venv works (this tool uses only the standard library)
python scripts/model_check_server.py --port 8765 --open
# Or open http://127.0.0.1:8765/ manually
```

- The page provides `+100 tick` / `−100 tick` / Return to Neutral controls for `3, 6, 8, 13`,
  displaying delta ticks and model rotation in real time; both increments and decrements are clamped to `[50, 3600]`.
- The default is 3D-only preview; no robot connection is created.

## Files

| File | Description |
|---|---|
| `model_mapping.json` | Editable mapping configuration (bone name, axis, sign, neutral_tick, zero_ini, status) |
| `model/web/robot_check.glb` | Skinned GLB exported from `model/robot_console_rig_live.blend` (original .blend unchanged) |
| `scripts/export_check_model_glb.py` | Blender 5.3 headless export script |
| `tools/model_check/index.html` | Local Three.js preview page (same CDN version as console) |
| `scripts/model_check_server.py` | Static server on 127.0.0.1 + `--check` configuration/bone validation |

Re-export the model:

```bash
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
  -b model/robot_console_rig_live.blend \
  --python scripts/export_check_model_glb.py -- --out model/web/robot_check.glb
```

## Formula and Conventions

```
angle_rad = (tick - neutral_tick) * 360/4095 * sign * PI/180
```

- Model coordinates (glTF): `+X` = robot left, `+Y` = up, `+Z` = forward; angles are right-handed rotations around +X/+Y/+Z.
- Arm `neutral_tick` uses `robot_neutral_tick` from `mimic_config.json`
  (1981 / 2138 / 2133 / 1178), not the console default `2048` or `zero.ini`.
- Bone names `C##_*` use the old console topology numbering, not physical servo IDs; `model_mapping.json` defines the mapping.
- Current stage 2 mappings for `3/6/8/13` are **candidates** (`verified=false`);
  head IDs `1/2` are uncalibrated and read-only; `11` has no corresponding bone (`unmapped`).

## Validation

```bash
python scripts/model_check_server.py --check
```

---

## December 2026 Revision: No Joint Spheres + Smooth Weights (Stage 2 Revision)

> Historical record: intermediate files such as `model/initial.blend` / `model/robot_smooth_rig.blend`
> were removed during release cleanup; the documentation identifies the retained assets as
> `model/robot_console_rig_live.blend` and `model/web/robot_check.glb`.

- New file: `model/robot_smooth_rig.blend` (does not overwrite original .blend); new GLB:
  `model/web/robot_smooth.glb` (`model.glb` in `model_mapping.json` was updated to point to it).
- Generation script (defaults: protect full-resolution head/neck/face, moderately decimate body with `--body-ratio 0.4`, `--shoulder-blend 0.20`):
  ```bash
  "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
    -b model/initial.blend --python scripts/build_smooth_rig.py -- \
    --out model/robot_smooth_rig.blend --body-ratio 0.4 --shoulder-blend 0.20
  "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" \
    -b model/robot_smooth_rig.blend --python scripts/export_check_model_glb.py -- \
    --out model/web/robot_smooth.glb
  ```
- Acceptance checks in 3D-only preview (no physical robot):
  ```bash
  python scripts/model_check_server.py --port 8765 --open
  ```
- Self-check screenshots/data: `out/smooth_check/` (`compare_lighting_before_after.png`,
  `compare_head_0deg_blender_vs_web.png`、`web_pose_sheet.png`、`close_*`、`pose_metrics.json`）。

