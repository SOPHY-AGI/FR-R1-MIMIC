# figurobot-mimic

Repository: https://github.com/lijunrui29/figurobot-mimic  
Author: lijunrui29

Motion imitation demo for the Figurobot desktop humanoid: two cameras (front + side) →
RTMPose keypoints → human joint angles → servo targets → transmission through the HTTP bridge.

> This is an independent repository migrated from the mimic branch of `rtm_action_demo`.
> The action recognition pipeline remains in `rtm_action_demo`; this repository focuses on robot imitation.

## Data Flow

```
cam1 front (DSHOW+MJPG) ─┐
                        ├─→ RTMPose ─→ human_adapter ─→ mapper ─→ safety ─→ bridge ─→ robot
cam2 side (MSMF) ────────┘        (separate side-view process publishes a JSON directory)
```

- **Front camera:** Captures shoulder/arm angles visible from the front (specific joints are selected by `source` in `mimic_config.json`).
- **Side camera:** Captures shoulder/arm angles visible from the side (`upper_arm_flexion_signed`).
- **Side-view process** (`mimic_side.py`) opens camera 2 independently and writes measurements to `data/side_stream/`;
  the main process reads the latest frame. The two cameras must run in **separate processes** (opening both in one process causes contention).
- **Safety layer** (`safety.py`): allowlist, soft limits, speed limits, watchdog and error circuit breaker.
- **Bridge** (`bridge/`): sends ticks to the robot, supporting batch writes and interpolation ramps.

## Servo Mapping

The mapping is defined in `mimic_config.json`: each joint's `servo_id`, `source`, `sign`,
and `robot_neutral_tick`. Recalibrate with `calibrate_robot.py` when changing robots.

The console HTML's `JOINT_NAMES` may differ from measured values.

## 3D Model Joints

The documentation describes one retained Blender model:

- **`model/robot_console_rig_live.blend`**: live preview at 10% polygon count, symmetric standing pose +
  `CONSOLE_RIG` with 28 bones (pelvis root + 27 servo joints), skinning and embedded `LIVE_MIMIC` /
  `LIVE_CONSOLE` text blocks.
  - Web-only 3D preview uses `model/web/robot_check.glb` (exported from this rig; see
    `model/MODEL_CHECK.md`）。
  - Joint mapping and axes: `model_mapping.json`, `model/joints_3d.json`,
    `model/console_joints.json`、`model/servo_joints.json`。
- Other historical `.blend` files (`initial.blend`, `robot_console_rig.blend`,
  `robot_console_symmetric.blend`、`robot_servo_map.blend`、`robot_smooth_rig.blend`
  and other intermediate/older versions) have been removed; `model/*.md` remains as historical design and audit records.

```text
# Live linkage (open model/robot_console_rig_live.blend in Blender GUI,
# Run Script for LIVE_CONSOLE / LIVE_MIMIC; console bridge requires targets patch)
# See model/LIVE_CONSOLE.md and model/CAMERA_MIMIC.md
```

Live linkage: `scripts/live_console_pose.py` (run in Blender GUI) + console bridge
`/api/joint/targets` patch (`patches/console_bridge_targets.patch`).

- Console-version coordinates: `model/console_joints.json`
- Direction/axes: `model/joints_3d.json` (sign/axis); see `model/RIG_AUDIT.md` for audit results.
### Camera Motion → Model

`mimic_model_stream.py` captures 2D human poses with RTMPose, then
maps them to model joint angles via `model/model_mimic_map.json` and writes `data/model_pose.json`.
In Blender, open **`model/robot_console_rig_live.blend`** (live preview at 10% polygon count,
visually indistinguishable) and run **`LIVE_MIMIC`** (file source) to drive the rig.

```bat
"<path-to-venv>\Scripts\python.exe" ^
  mimic_model_stream.py --camera 1 --out data/model_pose.json
```

- RTMPose-s takes approximately **85 ms/frame (≈11 fps)** on the local CPU, limiting the pose input rate.
- Blender uses **One Euro filtering + a 60 Hz timer** for continuous interpolation, producing smooth motion even with 10 Hz input;
  parameters are at the top of `scripts/live_bridge_core.py` (`OE_*`).
- A background camera thread retains only the newest frame to prevent inference-time buffering latency.
- Historical high-poly `.blend` files have been removed; the current standard is `robot_console_rig_live.blend`.

Without a camera, use `python scripts/mock_pose_stream.py` to drive the model with sinusoidal motion.
See the smoothness section of `model/CAMERA_MIMIC.md`.
- Measured joint coordinates: `model/servo_joints.json`

### 3D-only Preview and Dual-camera Fusion

```bash
# Start the local 3D preview service (no physical robot connection)
python scripts/model_check_server.py --port 8765 --open

# 3D-only preview without --live: enable dual-camera 3D arm vector fusion (rejected with --live)
python main_mimic_demo.py --fusion-3d --preview-3d http://127.0.0.1:8765
```

- `fusion_3d.py` combines normalized front `(dx,dy)` and side `(dz,dy)` upper-arm vectors,
  outputs pitch/roll and overrides `#6/#13/#14` targets in the 3D-only preview; uses standing neutral by default,
  `zero=default`. Press `n` during execution to trigger a 1.5 s recalibration manually.
- The preview page also drives the left shoulder abduction virtual bone via legacy key `virtual_joints["C04_左肩R"]`,
  completely isolated from physical servo channels.
- The physical `--live` allowlist remains strictly `{3, 6, 8, 13}`, with limits of 6°/frame and 45°/s.

## Directory

```
main_mimic_demo.py   Main entry point (dry-run by default; --live sends commands)
mimic_side.py        Side-view process (camera 2 → measurements → data/side_stream/)
mimic_overlay.py     Image overlay
mimic_calib.py       Press n to capture the human neutral pose
mimic_config.py      Configuration loading/validation
mimic_config.json    Mapping configuration
mimic_io.py          Video playback / CSV logging
mimic_geometry.py    Geometry gating constants (consistent with action pipeline features.py)
mapper.py            Human measurements → servo ticks
safety.py            Allowlist / limits / rate limiting / watchdog / circuit breaker
robot_link.py        HTTP bridge client (batch writes / ramp / fallback)
calibrate_robot.py   Robot-side calibration (reset / neutral / probe / apply)
one_euro.py          One Euro smoothing
capture.py           Camera input
pose_estimation.py   RTMPose inference
pose_schema.py       COCO17 / robot 27-DOF canonical schema
mimic_output.py      Skeleton drawing (simplified from action pipeline output.py)
bridge/              Figurobot HTTP bridge (patched for batch writes + ramps)
data/                Local output (gitignored; only .gitkeep retained)
```

## Installation

```bash
python -m venv .venv
.venv\Scripts\activate        # Windows
pip install -r requirements.txt
```

Requires Python 3.11 (same as `rtm_action_demo`). The bridge also requires **adb** /
Android platform-tools。

### Model

`models/` is **not included** (approximately 21 MB). The model is an ONNX export of **RTMPose-s** (body7, 256×192)
from the original weights:

```
https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.pth
```

Export with **mmdeploy** as an SDK package (`deploy.json / pipeline.json / end2end.onnx`),
using the corresponding mmpose configuration
`projects/rtmpose/rtmpose/body_2d_keypoint/rtmpose-s_8xb256-420e_coco-256x192.py`。
Extract the entire package anywhere under `models/`; the code uses `rglob('end2end.onnx')`
to locate it automatically.

## Running

```bash
# Terminal 1: bridge
cd bridge
python robot_bridge.py --port 8888

# Terminal 2: side-view process (camera 2)
python mimic_side.py --backend msmf

# Terminal 3: dry-run (no robot motion)
python main_mimic_demo.py --side-view data/side_stream
```

Press **`n`** in the window to capture five seconds of human neutral pose (front and side), then test motion.

Once the directions have been verified, live mode:

```bash
python main_mimic_demo.py --live --side-view data/side_stream \
    --live-hz 8 --ramp-ms 0
```

- The bridge now uses a **persistent device-side serial worker** with approximately **30 ms** per write; `--live-hz` controls submission frequency.
- `--ramp-ms`: optional, spreads one target across a continuous trajectory; 0 = no interpolation. The servos have a 3–4° deadband,
  so steps smaller than the deadband may not move them. The original test recommendation was 8 Hz at about 5.6°/step; try `--ramp-ms 100` for smoother motion.
- `--ramp-steps`: number of interpolation steps; higher values generate more frames.
- **Park on exit:** `--park-on-exit` is enabled by default; pressing `q` or closing the window slowly returns the robot to configured neutral ticks
  (`--park-ramp-ms 4000`, approximately 45°/s); disable with `--no-park-on-exit`.
- If movement is too slow, review `global.max_step_deg` / `max_speed_deg_s` in `mimic_config.json`.

## Cameras

- If camera indices are uncertain, run `python main_mimic_demo.py --list-cameras` first.
- Recommended front camera backend: **DSHOW + MJPG**; side camera: **MSMF**. If the front camera fails when both are open,
  move one camera to another USB controller/port.
- Positioning: the front camera must see the head, both shoulders, elbows and hands; the side camera must see the entire left arm. Backlighting makes keypoints unstable.

## Calibration

```bash
python calibrate_robot.py status
python calibrate_robot.py reset --yes          # Moves the physical robot
python calibrate_robot.py neutral              # Save robot neutral pose snapshot
python calibrate_robot.py probe --joint 3 --delta 60 --yes
python calibrate_robot.py probe --joint 8 --delta 60 --yes
python calibrate_robot.py probe --joint 6 --delta 60 --yes
python calibrate_robot.py probe --joint 13 --delta 60 --yes
python calibrate_robot.py apply --sign 3=+1 --sign 8=-1 --sign 6=+1 --sign 13=-1
```

Human neutral (`human_neutral`) is captured by pressing `n` at runtime, not in the calibration tool.

## Known Limitations

- Single-camera 2D projection is ambiguous: front/back lifts and lateral lifts may be confused at some viewing angles; occlusion also makes readings unreliable.
- Measurements are 2D image-plane proxies, not true 3D angles.
- Bridge writes now use a persistent device-side worker at approximately 30 ms per write; remaining stutter mainly comes from keypoint jitter,
  **loss of wrist keypoints at full flexion** (`no_point`/`out_of_frame`), and the 3–4° servo deadband.
- Elbow angle bounds are `min_deg` / `max_deg` in `mimic_config.json`; currently left 140°, right -180°,
  based on global tick limits. Confirm mechanical limits on site and tighten as needed.
- `models/` and `data/` are not committed. `data/` may contain recorded images and is gitignored by default.

## Official FR-R1 integration reference

See [FR-R1 manufacturer reference](reference/fr-r1/README.md) for the version-pinned 27-joint model specification and separate legacy bus evidence. These are offline reference data only; the existing control paths, calibration and identifiers remain unchanged pending SDK and hardware-revision verification.
