# Camera-Based Human Motion → 3D Model

Date: 2026-11-26
Pipeline: `mimic_model_stream.py` (camera + RTMPose + human_adapter) →
`data/model_pose.json` → Blender `LIVE_MIMIC`（file source）→ `robot_console_rig_live.blend`

## Data Flow

```
CameraCapture(frame)
  → pose_estimation.detect_pose  (RTMPose-s, COCO17)
  → pose_schema.human_adapter    (27-DOF schema, heuristic_2d)
  → model_mimic_map.json         (source/sign/scale/limit)
  → data/model_pose.json         (absolute angle = 180 + rel)
  → live_bridge_core SOURCE=file → console_pose_math.parse_pose/apply_pose
  → CONSOLE_RIG (multiply by sign from joints_3d.json again)
```

## Running

### 1. Confirm Camera Index

```bat
cd "<repo-root>"
"<path-to-venv>\Scripts\python.exe" ^
  mimic_model_stream.py --list-cameras
```

On the test machine only **camera 0** opened (built-in/placeholder, 640×480); USB cameras 1/2
were not detected. **Connect the USB camera facing the subject**, run `--list-cameras` again,
and use the index that produces real imagery (previous dual-camera setup used front camera 1 / DSHOW+MJPG).

### 2. Start the Camera Stream

```bat
cd "<repo-root>"
"<path-to-venv>\Scripts\python.exe" ^
  mimic_model_stream.py --camera <camera_index> --out data/model_pose.json --show
```

- `--show` opens the preview window; omit it if not needed.
- `--mirror`: add if left/right are reversed (camera mirrors itself).
- `--duration 10`: run a ten-second test.
- Normal log: `pose=Y fps=... headY=... shL=...`.
- If the subject is lost for more than the `--hold 0.8s` interval, the file contains neutral values and the model returns to neutral.

### 3. Switch Blender to Camera Mode

**For live camera preview, open the reduced-polygon `model/robot_console_rig_live.blend`**, select
**`LIVE_MIMIC`** in Text Editor → Run Script. (Historical high-poly .blend was removed; this reduced version is the standard.)

- Stops any running `LIVE_CONSOLE` (console/HTTP) and switches to file source.
- Status text `LIVE_CONSOLE_STATUS` shows `mode: file` and `joints: 27`.
- Run `LIVE_MIMIC` again to stop; run `LIVE_CONSOLE` to switch back to console mode.

> `robot_console_rig_live.blend` is a saved copy of the 667,000-vertex skinned mesh, reduced
> to 10% before the Armature modifier (112,000 vertices). At 1200×1200 the rendered comparison appeared visually indistinguishable,
> while GUI refresh improved from ~3 Hz to ~12 Hz on the test machine (background window; foreground is faster).
> Historical regeneration instructions (the original high-poly .blend was removed; reference only):
>
> ```bat
> blender -b <history-rig.blend> --python scripts/build_live_preview.py -- ^
>   --ratio 0.1 --out model/robot_console_rig_live.blend --apply
> ```
>
> The documentation identifies `model/robot_console_rig_live.blend` (embedded `LIVE_MIMIC` /
> `LIVE_CONSOLE`) as the retained model; older rig .blend files are no longer supplied.

## Smoothness (2026-11-30)

Measurements on the test machine (i5-10210U / Intel UHD):

| Stage | Measurement | Conclusion |
|---|---|---|
| Camera frame capture | ~10 ms/frame (30 fps) | Not the bottleneck |
| RTMPose-s inference | ~85 ms/frame ≈ 11.7 fps | **Hard ceiling**, pose input ~11 Hz |
| Original 667,000-vertex model | GUI redraw ~3 Hz (background window) | Main source of stutter |
| 10% reduced model | ~12 Hz (background); 0.05 reduction no faster | 10% offers best tradeoff |
| Empty scene timer ceiling | ~19 Hz (background window) | Environment/window throttling; foreground faster |

Corresponding changes:

- `scripts/live_bridge_core.py`: file mode uses **One Euro** continuous interpolation at `FILE_TIMER_HZ=60`
  (suppress jitter at low speeds, respond quickly at high speeds); removes file-mode deadband/thigh freeze.
  On startup, reduces Workbench antialiasing from 8x to FXAA.
- `mimic_model_stream.py`: camera frame reads moved to a background thread; main loop takes only the **latest frame**,
  avoiding DSHOW buffer buildup during 85 ms inference and delays of hundreds of milliseconds.
- Parameters are at the top of the file: `OE_MIN_CUTOFF / OE_BETA / OE_LEG_*`. Reduce `OE_BETA`
  or `OE_MIN_CUTOFF` for less jitter; increase them if responsiveness is too low. Tune `OE_LEG_BETA` separately for leg jitter.

**Remaining limitation:** RTMPose-s on CPU runs at ~11 fps. Interpolation makes 10 Hz steps continuous,
but cannot invent real 30 fps motion detail. Higher speed requires a smaller model, discrete GPU or ONNX quantization.

> Keep the 3D viewport in **Solid** shading. Material Preview / Rendered drops integrated GPU performance
> to single-digit frame rates, negating the optimizations above.

## Test the Pipeline Without a Camera

```bat
python scripts/mock_pose_stream.py --out data/model_pose.json
```

Then run `LIVE_MIMIC` in Blender; the model swings its arms, bends elbows/knees and rotates its waist sinusoidally.
`Ctrl+C` stops the mock, writes neutral values and returns the model to neutral.

## Current Mapping (Single Front Camera)

Configuration: `model/model_mimic_map.json`.

| Model joint | Human source | Description |
|---|---|---|
| 1 Head yaw | head_yaw | Signed nose offset relative to ear midpoint |
| 2 Neck pitch | neck_pitch | Nose-to-neck vector relative to vertical |
| 4/9 Shoulder roll | shoulder_left/right_pitch | Frontal arm angle relative to vertical → abduction |
| 6/11 Elbow pitch | elbow_left/right_pitch | Elbow flexion angle (straight=0) |
| 12 Waist yaw | waist_yaw | Horizontal shoulder midpoint offset relative to hip midpoint |
| 14/17 Waist/chest roll | waist_pitch_signed | Frontal torso tilt, sign from dx |
| 21/22 Hip roll | hip_left/right_pitch | Frontal thigh angle relative to vertical → abduction |
| 23/24 Knee pitch | knee_left/right_pitch | Knee flexion angle (straight=0) |
| 25/26 Ankle pitch | ankle_left/right_pitch | Lower leg relative to vertical (approximate) |

Not currently driven (front 2D cannot distinguish depth/wrist/hip yaw):
3/7 shoulder pitch, 8/13 wrist, 15/16 waist/chest pitch, 19/20 hip pitch, 27/28 ankle roll, 29/30 hip yaw.

**Known limitations:**

- Single front camera reliably captures only **in-image-plane** motion; sagittal-plane movements such as raising an arm forward/backward or bending a knee
  require the side view. Future work can integrate `mimic_side.py` to drive 3/7 shoulder pitch, 19/20 hip pitch, etc.
- Mapping is heuristic; amplitude/direction are not guaranteed anatomically accurate. Tune
  `sign` / `scale` / `min_deg` / `max_deg` in `model_mimic_map.json`; the model's right half also multiplies
  by sign from `joints_3d.json` (9/22/28/30 = -1).
- See `RIG_AUDIT.md` for kitbash seams/skirt issues.

## Verified / Pending Verification

- ✅ `human_adapter → model_mimic_map → pose JSON` synthetic T-pose test:
  `out/camera_synth/front.png` (both arms horizontal, mirrored).
- ✅ `data/model_pose.json → LIVE_MIMIC(file)` file-source test:
  `out/live_file_test/front.png` (27 joints, mode=file, no errors).
- ⏳ Real camera: only camera 0 detected and no human detected within eight seconds (probably a built-in placeholder);
  front USB camera was not connected. Connect it and find the index using `--list-cameras` before running.

## Files

| File | Description |
|---|---|
| `mimic_model_stream.py` | Camera → pose JSON main script (run in venv) |
| `model/model_mimic_map.json` | Human source → model joint sign/scale/limit |
| `model/joints_3d.json` | Model axis/sign |
| `scripts/mock_pose_stream.py` | Camera-free sinusoidal test stream |
| `scripts/live_mimic_pose.py` | Blender file-source launcher |
| `scripts/live_bridge_core.py` | Live core for file/http sources (including One Euro) |
| `scripts/build_live_preview.py` | Generate reduced-polygon live preview .blend |
| `model/robot_console_rig_live.blend` | 10% reduced live preview model |
| `data/model_pose.json` | Camera stream output (gitignored) |
| `out/camera_synth/front.png` | Synthetic T-pose mapping render |
| `out/live_file_test/front.png` | File-source render |
| `out/quality_orig` / `out/quality_live` | Original vs reduced model render comparison |
