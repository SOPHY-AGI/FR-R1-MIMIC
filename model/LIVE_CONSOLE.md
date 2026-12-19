# Live Linkage: Console ↔ Blender Model

Date: 2026-11-26
Goal: move the model in `model/robot_console_rig.blend` when dragging console joint sliders or loading presets.

## Architecture

```
Console web page
   │  /api/joint/write  (target tick)
   ▼
robot_bridge.py (console repository with targets cache patch)
   │  GET /api/joint/targets  (in-memory cache, pollable at ~20 Hz)
   ▼
Blender: scripts/live_console_pose.py
   │  Background HTTP thread → queue → main-thread bpy timer
   ▼
CONSOLE_RIG pose bone matrix_basis
```

Works without the patch too: the live script automatically falls back to `POST /api/pose {"fast": true}`
(actual robot positions, approximately 1 Hz, with latency).

## 1. Patch the Console Bridge (Once)

The local console repository has already been patched:

`<path-to-console-repo>\robot_bridge.py`

The patch does three things:

1. Adds a `_targets` cache to `Robot`: records the target tick after each successful `/api/joint/write`.
2. Adds `GET /api/joint/targets`: immediately returns `{targets, zero_values, ts}`.
3. Adds a 60-second cache to `read_zero_values()` to avoid adb cat zero.ini on every `/api/pose` request.

Patch file (for other clones):

```
patches/console_bridge_targets.patch
```

Apply:

```bat
cd "<path-to-console-repo>"
git apply "<repo-root>\patches\console_bridge_targets.patch"
```

Roll back:

```bat
git checkout -- robot_bridge.py
```

> Only the `figurobot-console\robot_bridge.py` copy was in use at the time; the old
> `console\figurobot-console` copy was not patched.

**Restart the bridge** after patching:

```bat
cd "<path-to-console-repo>"
python robot_bridge.py --port 8888
```

## 2. Start Live Linkage

1. Open the console page, connect the bridge, open Joint Control and enable Takeover Mode.
2. Open the Blender model:
   ```bat
   "D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
     "<repo-root>\model\robot_console_rig.blend"
   ```
3. In Blender's **Text Editor**, select `LIVE_CONSOLE` (embedded in the .blend file) → **Run Script**.
   Alternatively open `scripts/live_console_pose.py` and Run Script; both are equivalent.
4. Drag a joint slider or load a preset in the console; the model follows.
5. **Run Script again to stop** (or close Blender).

After startup:

- Colored spheres/labels in the 3D view are automatically hidden for easier viewing.
- Expand the `CONSOLE_RIG` bones in the upper-right Outliner.
- The Text Editor creates `LIVE_CONSOLE_STATUS`, showing mode, last update time, joint count and errors.
- The Blender system console prints `[live] bridge=... mode=...`.

## 3. Two Data Modes

At the top of the script:

```python
BRIDGE_URL = "http://127.0.0.1:8888"
FORCE_MODE = "auto"          # auto / targets / actual
TARGETS_HZ = 20.0
```

| Mode | Data | Frequency | Use |
|---|---|---|---|
| `targets` | Last command targets from `/api/joint/targets` | ~20 Hz | Responsive sliders/presets |
| `actual` | Actual positions from `/api/pose {"fast": true}` | ~1 Hz | Motion playback/reset, actual digital twin |
| `auto` (default) | Targets endpoint when available, otherwise actual | — | Recommended |

- **Motion playback does not write to `/api/joint/write`**, so it does not update the targets cache.
  To view a motion, set `FORCE_MODE` to `"actual"` before starting.
- If `targets` mode has no target yet (console just started/no takeover), it temporarily falls back to actual.
- If the bridge is not running at startup, the script starts in actual mode and probes again every 5 s;
  it automatically switches to targets once the bridge starts (with `FORCE_MODE="auto"`).
- Console slider writes occur at about 8 Hz; the model applies the latest target at 20 Hz, appearing as 8 Hz steps.
  First-order interpolation could improve smoothness but is not implemented here.
- **Direction configuration** is in `axis` / `sign` in `model/joints_3d.json`; both live and offline scripts read it.
  IDs 9/22/28/30 (right shoulder roll, right hip roll, right ankle roll, right hip yaw) use `sign:-1` for mirrored poses from same-direction sliders.
  If a direction looks reversed, change that joint's sign. See `model/RIG_AUDIT.md`.

## 4. Zero Values

The console 3D preview uses `relDeg = (raw - zero) * 360 / 4095`; `zero` comes from zero.ini.
`/api/pose` includes `zero_values`; `/api/joint/targets` returns the bridge's cached
`zero_values` (valid for 60 s).

- If `zero_values` in the targets response is empty, the script uses 2048.
- To ensure the correct zero, first select Readback/open the console 3D preview (calls `/api/pose`
  and fills the zero cache), then start live; or first run once with `FORCE_MODE="actual"`.
- If physical zero.ini changes, restart the bridge or wait for the 60-second cache to expire.

## 5. Testing (No Physical Robot)

```bat
python scripts/mock_console_bridge.py 8899
```

In another terminal:

```bat
"D:\Program Files\Blender Foundation\Blender 5.3\blender.exe" ^
  -b model/robot_console_rig.blend --python scripts/test_live_bridge.py
```

The test script points `BRIDGE_URL` at 8899, verifies both targets/actual paths and renders
`out/live_test/`。

## 6. Limitations

- The live script must run in the **Blender GUI** (`bpy.app.timers`); `blender -b` is not suitable for a real-time viewport.
- The model uses console mapping (11=right elbow, head 1/2), not the measured hardware mapping.
- The rig uses kitbash rigid-body weights; large rotations still expose elbow/knee/wrist/ankle seams (see `CONSOLE_RIG.md`).
- No IK, ground contact or penetration prevention; direct FK from console angles.
- The bridge is localhost without authentication; do not expose it to the public Internet.
- The targets cache does not distinguish slider writes from batch preset writes; both update it, whereas Motion/reset do not.

## Files

| File | Description |
|---|---|
| `LIVE_CONSOLE` (.blend Text Block) | Blender one-click start/stop launcher |
| `scripts/live_console_pose.py` | Launcher (finds scripts/ and calls core.start) |
| `scripts/live_bridge_core.py` | HTTP thread + bpy timer + rig driver |
| `scripts/console_pose_math.py` | Pose parsing + bone matrix_basis math |
| `scripts/mock_console_bridge.py` | Local mock bridge for testing |
| `scripts/test_live_bridge.py` | End-to-end live test |
| `patches/console_bridge_targets.patch` | Console bridge patch |
| `model/robot_console_rig.blend` | Driven rig model |
