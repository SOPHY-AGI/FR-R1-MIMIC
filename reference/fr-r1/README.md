# FR-R1 manufacturer reference — integration preparation

Status: **reference only; not a hardware configuration.** Source of truth: [SOPHY-AGI/FR-R1 @ 396383b](https://github.com/SOPHY-AGI/FR-R1/blob/396383ba58f9a6c4532922c023bce26d6a616b64/robots/FR-R1/README.md), forked from Figurobot/figurobot_description (Apache-2.0). The source describes the backpack variant, 27 DoF, 619.6 mm zero-pose height, 1.361 kg model mass.

## Reference files

- [manufacturer.json](manufacturer.json): all 27 joints in manufacturer control order, parent/child links, origins, axes, limits, default standing angles, torque/no-load velocity, simulation indices and published training dynamics. Head PD gains are unspecified and remain null. Derived numerical reference, not an SDK or a copy of the manufacturer's executable firmware.
- [legacy-bus-evidence.json](legacy-bus-evidence.json): community bus inventory and provisional crosswalk. No entry authorizes live control; all manufacturer bus IDs, zero ticks and signs remain unresolved.
- Original [URDF](https://github.com/SOPHY-AGI/FR-R1/blob/396383ba58f9a6c4532922c023bce26d6a616b64/robots/FR-R1/urdf/FR-R1.urdf), [MJCF](https://github.com/SOPHY-AGI/FR-R1/blob/396383ba58f9a6c4532922c023bce26d6a616b64/robots/FR-R1/mjcf/FR-R1.xml), [mesh directory](https://github.com/SOPHY-AGI/FR-R1/tree/396383ba58f9a6c4532922c023bce26d6a616b64/robots/FR-R1/meshes), [license](https://github.com/SOPHY-AGI/FR-R1/blob/396383ba58f9a6c4532922c023bce26d6a616b64/LICENSE). Use the source repository's original directory structure when loading geometry.

## Canonical topology and control order

| Indices | Region | DoF |
| --- | --- | ---: |
| 0–5 | Left leg | 6 |
| 6–11 | Right leg | 6 |
| 12–14 | Waist yaw, chest roll, chest pitch | 3 |
| 15–19 | Left arm | 5 |
| 20–24 | Right arm | 5 |
| 25–26 | Head yaw, head pitch | 2 |

Each arm includes upper-arm yaw and wrist roll. Each leg has three hip, one knee and two ankle axes. The model uses a floating base: ctrl[index], qpos[7+index], qvel[6+index]. These are **not bus addresses**. Model torque limits and no-load velocity are not certified safe real-robot commands.

## Legacy compatibility

The community bridge code reports 27 populated addresses within slots 1–32 (missing 5, 10, 18, 31, 32), using a Dynamixel 2.0 variant at 1 Mbps. Its reported robot is not independently identified as the exact manufacturer model revision. Legacy labels and candidate maps conflict with older skeleton assumptions. In particular, newer community observations identify 11/12 as head pitch/yaw and 15–17 as torso pitch/yaw/roll. ID 1 is suspected stalled; do not drive it. IDs 3/6/8/13 are community-verified on the legacy unit only; ID 13 has a historical direction inconsistency. No legacy calibration is promoted to manufacturer truth.

Do not rename legacy keys, alter the live allowlist, change control paths, or assume index + 1 equals bus ID. Future adapters must explicitly bind model revision, bus address, canonical joint, zero tick, tick sign, operating limits, and evidence. Preserve legacy behavior until compatibility is reviewed.

## Integration gates

1. Load the pinned manufacturer model offline and validate joint names, transforms, mirrored axes, limits and neutral pose.
2. Validate retargeted motion and playback in simulation before considering physical deployment; keep missing or provisional bus mappings disabled.
3. Await the SDK or manufacturer address table and per-revision factory calibration. A full RK3568 flash image is not present in the inspected forks; it is not necessary for offline work and may not be required for SDK-based integration.
4. Confirm actual hardware revision, firmware/API compatibility, factory zeros, signs and joint ranges. Do not infer a 30-DoF or larger variant from the legacy bridge. Human review and hardware-specific safety validation precede enabling new control.

Source cross-check: all 27 README rows match URDF/MJCF joint order, names, axes, position bounds and torque limits; README and URDF velocity agree. No hardware tests performed.
