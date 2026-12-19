# FR-R1-MIMIC

Camera-driven pose imitation for the official FR-R1 reference design. Retains the upstream RTMPose inference and camera acquisition components from [figurobot-mimic](https://github.com/lijunrui29/figurobot-mimic); replaces its prototype servo mapping, pose schema, and preview/control paths. Simulation only.

## Run

```sh
pip install -r requirements.txt
python main_mimic_demo.py --camera 0 --show
```

Place the RTMPose-s ONNX export (body7, 256×192) under models/ with filename end2end.onnx, as required by the existing detector. It is not bundled. Optionally use --side-camera 1 for a left-side camera (camera looks from robot +Y toward -Y; front camera looks from +X toward -X). Input must be unmirrored and approximately aligned. Camera availability and synchronization are host-dependent. Use --keypoints file.json for an offline sample with front and optional side objects containing normalized COCO17 landmarks and image_size, as returned by detect_pose.

The bounded least-squares retargeter fits projected limb directions with official link transforms. Unknown axial angles, head and wrist angles stay at reference defaults. The output data/fr-r1-pose.json can drive the shared MuJoCo viewer or the local CONSOLE with --console 8888. No command is sent to a physical robot. Monocular motion is ambiguous and this initial fitter is not a full-body motion-tracking policy or balance controller. The two-camera path needs empirical calibration and testing.

## Manufacturer model and pose contract

The reference is pinned to [SOPHY-AGI/FR-R1 @ 396383b](https://github.com/SOPHY-AGI/FR-R1/tree/396383ba58f9a6c4532922c023bce26d6a616b64). See [reference/fr-r1](reference/fr-r1/README.md). The active code loads the manufacturer JSON directly. Joint order is left leg (6), right leg (6), torso (3), left arm (5), right arm (5), head (2). Pose packets contain all 27 canonical joint names, in radians, and the exact source revision. No electrical ID or tick assumption is used.

Physical control is intentionally unavailable pending the manufacturer's SDK and verified FR-R1 hardware calibration. The former prototype-oriented implementation is preserved on the [archive/legacy-figurobot](https://github.com/SOPHY-AGI/FR-R1-MIMIC/tree/archive/legacy-figurobot) branch for historical reference, not as a supported target.

## Actual mesh preview (optional)

Install MuJoCo and clone the pinned FR-R1 reference with its mesh assets (Git LFS may be required). Run:

```sh
pip install mujoco
python fr_r1_viewer.py --mjcf ../FR-R1/robots/FR-R1/mjcf/FR-R1.xml --pose data/fr-r1-pose.json
```

The viewer verifies the canonical names, axes, limits and simulation indices before applying poses. It uses forward kinematics, not physical control or dynamic rehearsal.

## Tests

```sh
python -m unittest discover -s tests
```
