# FR-R1 reference

This repository supports the **official FR-R1 27-DoF model only**. Manufacturer source: [SOPHY-AGI/FR-R1 at 396383b](https://github.com/SOPHY-AGI/FR-R1/tree/396383ba58f9a6c4532922c023bce26d6a616b64), upstream Figurobot/figurobot_description (Apache-2.0).

- [manufacturer.json](manufacturer.json) is the active specification: exact names, joint ordering, axes, origins, limits, and training parameters.
- [legacy-bus-evidence.json](legacy-bus-evidence.json) is historical research only. It is not loaded by the active code and is not a mapping for FR-R1.

The active pose contract uses 27 named angles in radians, model and pinned revision, and simulation-only mode. No servo tick conversions, guessed IDs, or legacy skeleton names are accepted. The manufacturer bus address table and SDK remain unavailable in the pinned source. Physical control is not implemented.

Official meshes remain in the FR-R1 source repository; retain their directory layout. The preview is kinematic; balance, collisions, torque and rhythm validation require a separate dynamics/rehearsal layer.
