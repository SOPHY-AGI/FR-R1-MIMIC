"""Camera/keypoint imitation for the official FR-R1 model; simulation only.

Monocular input constrains projected limb directions, not full 3D orientation.
Optional side observations add depth-plane constraints. Unobservable axial
rotations and head/wrist angles stay at the reference standing values.
"""
from __future__ import annotations

import argparse
import json
import time
import urllib.request
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from fr_r1 import JOINTS, NAMES, link_points, packet, standing, write_pose

# COCO endpoints -> official URDF joint origins. Anatomical approximation.
SEGMENTS = (
    (5, 7, "l_shoulder_roll_link", "l_elbow_pitch_link"),
    (7, 9, "l_elbow_pitch_link", "l_wrist_roll_link"),
    (6, 8, "r_shoulder_roll_link", "r_elbow_pitch_link"),
    (8, 10, "r_elbow_pitch_link", "r_wrist_roll_link"),
    (11, 13, "l_hip_roll_link", "l_knee_pitch_link"),
    (13, 15, "l_knee_pitch_link", "l_ankle_pitch_link"),
    (12, 14, "r_hip_roll_link", "r_knee_pitch_link"),
    (14, 16, "r_knee_pitch_link", "r_ankle_pitch_link"),
)
FRONT = (1, 7, 13, 16, 21)
SIDE = (0, 3, 6, 9, 14, 15, 18, 20, 23)


def unit(v):
    norm = np.linalg.norm(v)
    return v / max(float(norm), 1e-8)


def observations(result, view):
    if result is None:
        return []
    landmarks = result["landmarks"]
    width, height = result["image_size"]
    if len(landmarks) != 17 or width <= 0 or height <= 0:
        raise ValueError("Expected COCO17 normalized landmarks and image size")
    points = np.asarray(landmarks, dtype=float)
    if points.shape != (17, 4):
        raise ValueError("Each landmark must have x, y, z, confidence")
    def xy(i):
        return np.array([points[i, 0]*width, -points[i, 1]*height])
    result = []
    for a, b, start, end in SEGMENTS:
        if not np.isfinite(points[[a, b]]).all():
            continue
        confidence = min(points[a, 3], points[b, 3])
        vector = xy(b)-xy(a)
        if confidence >= 0.5 and np.linalg.norm(vector) >= 8:
            result.append((view, start, end, unit(vector), min(confidence, 1.0)))
    torso_ids = [5, 6, 11, 12]
    if (np.isfinite(points[torso_ids]).all()
            and min(points[i, 3] for i in torso_ids) >= 0.5):
        vector = (xy(5)+xy(6)-xy(11)-xy(12))/2
        if np.linalg.norm(vector) >= 8:
            result.append((view, "base_link", "chest_pitch_link", unit(vector), 0.8))
    return result


def retarget(front, side=None, previous=None):
    """Fit visible limb directions using manufacturer FK and bounded least squares."""
    obs = observations(front, "front") + observations(side, "side")
    neutral = standing()
    if not obs:
        return neutral
    indices = sorted(set((FRONT if front else ()) + (SIDE if side else ())))
    if not indices:
        return neutral
    names = [NAMES[i] for i in indices]
    lower = [JOINTS[i]["position_limits_rad"][0] for i in indices]
    upper = [JOINTS[i]["position_limits_rad"][1] for i in indices]
    rest = np.array([neutral[name] for name in names])
    seed = np.clip([previous.get(name, neutral[name]) if previous else neutral[name]
                    for name in names], lower, upper)

    def positions(values):
        return {**neutral, **{name: float(value) for name, value in zip(names, values)}}

    def residual(values):
        points = link_points(positions(values))
        errors = []
        for view, start, end, target, confidence in obs:
            delta = np.subtract(points[end], points[start])
            projected = delta[[1, 2]] if view == "front" else np.array([-delta[0], delta[2]])
            errors.extend((unit(projected)-target)*confidence)
        errors.extend(0.15*(values-rest))
        errors.extend(0.10*(values-seed))
        return np.asarray(errors)

    fitted = least_squares(residual, seed, bounds=(lower, upper), max_nfev=25)
    return positions(fitted.x)


def publish(args, value):
    write_pose(args.out, value)
    if args.console:
        request = urllib.request.Request(
            f"http://127.0.0.1:{args.console}/api/pose",
            data=json.dumps(value).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(request, timeout=1) as response:
            if response.status != 200:
                raise RuntimeError("Console rejected the pose")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--side-camera", type=int)
    parser.add_argument("--keypoints", type=Path,
                        help="Single JSON object with front and optional side COCO17 results")
    parser.add_argument("--out", type=Path, default=Path("data/fr-r1-pose.json"))
    parser.add_argument("--console", type=int, metavar="PORT",
                        help="Optional local FR-R1 simulation console")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()
    if args.keypoints:
        record = json.loads(args.keypoints.read_text(encoding="utf-8"))
        publish(args, packet(retarget(record.get("front"), record.get("side")), "mimic-keypoints"))
        return

    import cv2
    from pose_estimation import detect_pose
    from capture import CameraCapture

    front = CameraCapture(index=args.camera)
    side = CameraCapture(index=args.side_camera) if args.side_camera is not None else None
    previous = standing()
    try:
        if not front.open() or (side is not None and not side.open()):
            raise RuntimeError("Camera open failed; check indices/backends")
        while True:
            frame = front.read()
            if frame is None:
                break
            primary = detect_pose(frame, cache_key="front")
            secondary = None
            if side is not None:
                image = side.read()
                if image is not None:
                    secondary = detect_pose(image, cache_key="side")
            target = retarget(primary, secondary, previous)
            # Smooth the virtual pose, not a physical velocity guarantee.
            previous = {n: 0.6*previous[n]+0.4*target[n] for n in NAMES}
            publish(args, packet(previous, "mimic-camera"))
            if args.show:
                cv2.imshow("FR-R1 Mimic input", frame)
                if cv2.waitKey(1) & 0xff == ord("q"):
                    break
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        front.release()
        if side is not None:
            side.release()
        if args.show:
            cv2.destroyAllWindows()
        publish(args, packet(standing(), "mimic-stopped"))


if __name__ == "__main__":
    main()
