# bridge/ — Figurobot HTTP Bridge (Mimic Patch)

These files were adapted from
the upstream figurobot-console project (MIT),
adding a **persistent serial worker + batch writes + interpolation ramps** for live imitation:

- `robot_bridge.py`
  - `POST /api/joint/write_batch`: write multiple joints in one request.
  - Start a persistent device-side worker on the first write; subsequent writes go through its stdin pipe,
    measured at approximately **0.03 s** each (rather than ~0.8 s to run adb + python3 each time).
  - Optional `ramp_ms` / `steps`: divide the previous-to-current target transition into intermediate ticks,
    evenly dispatched over the total duration to eliminate once-per-second jumps.
- `serial_worker.py`
  - Persistent device-side serial process: opens the port and stays running, reading JSON requests line by line and writing frames.
  - The write path sets serial read timeout to zero so acknowledgment does not wait an extra 0.1 s.
- `serial_exec.py`
  - One-shot serial execution script for pose readback/single-frame writes.
  - Added `SERIAL_FRAME_DELAY_MS`: device-side delay between frames in milliseconds.

> adb shell allocates a PTY; the bridge starts the worker with `stty -echo` to disable echo,
> otherwise sent JSON is echoed as a line and mistaken for an acknowledgment.

## Running

```bash
# Install adb (Android platform-tools) first, or specify its path with --adb
python robot_bridge.py --port 8888
# Bridge listens on 127.0.0.1:8888 by default; the robot connects via adb
```

`serial_exec.py` / `serial_worker.py` are automatically pushed to device `/tmp/` on the first joint write.

## Main APIs

| Method | Path | Description |
|---|---|---|
| GET | `/api/status` | Connection status |
| POST | `/api/pose` | Read all joint poses (including safety/zero_values) |
| POST | `/api/joint/write` | Write one joint `{"id":3,"position":2000}` |
| POST | `/api/joint/write_batch` | Batch write `{"targets":{"3":2000,"6":2100},"ramp_ms":800,"steps":8}` |
| POST | `/api/joint/read` | Read one joint |
| POST | `/api/joint/enable` | Enable/disable torque |
| POST | `/api/reset` | Motion_Reset (moves the physical robot) |

## Self-test

```bash
python robot_bridge.py --selftest
```

No hardware is accessed; this only verifies batch write/ramp frame counts and intervals.
