"""FR-R1-only pose contract and URDF forward kinematics. No hardware I/O."""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REFERENCE = ROOT / "reference" / "fr-r1" / "manufacturer.json"
COMMIT = "396383ba58f9a6c4532922c023bce26d6a616b64"
SCHEMA = "fr-r1.pose.v1"
SPEC = json.loads(REFERENCE.read_text(encoding="utf-8"))
JOINTS = SPEC["joints"]
NAMES = tuple(j["name"] for j in JOINTS)
if (SPEC["model"] != "FR-R1" or SPEC["source"]["commit"] != COMMIT
        or len(JOINTS) != 27 or len(set(NAMES)) != 27
        or [j["index"] for j in JOINTS] != list(range(27))):
    raise RuntimeError("Unexpected FR-R1 reference revision or joint order")


def standing():
    """Manufacturer's recommended training initialization, not a balance guarantee."""
    return {j["name"]: j["default_standing_rad"] for j in JOINTS}


def zero():
    return {name: 0.0 for name in NAMES}


def validate_positions(positions):
    if not isinstance(positions, dict) or set(positions) != set(NAMES):
        raise ValueError("Expected exactly the 27 canonical FR-R1 joint names")
    result = {}
    for joint in JOINTS:
        name = joint["name"]
        value = positions[name]
        lo, hi = joint["position_limits_rad"]
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not lo <= value <= hi):
            raise ValueError(f"Invalid angle for {name}: expected [{lo}, {hi}] rad")
        result[name] = float(value)
    return result


def packet(positions, source="manual"):
    if not isinstance(source, str) or len(source) > 120:
        raise ValueError("Invalid pose source")
    return {"schema": SCHEMA, "model": "FR-R1", "reference_commit": COMMIT,
            "mode": "simulation_only", "units": "rad", "source": source,
            "positions_rad": validate_positions(positions)}


def validate_packet(value):
    if not isinstance(value, dict):
        raise ValueError("Expected a pose object")
    expected = {"schema": SCHEMA, "model": "FR-R1", "reference_commit": COMMIT,
                "mode": "simulation_only", "units": "rad"}
    if any(value.get(k) != v for k, v in expected.items()):
        raise ValueError("Wrong model, pose schema, revision, mode or units")
    return packet(value.get("positions_rad"), value.get("source", "import"))


def write_pose(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(validate_packet(value), indent=2) + "\n",
                         encoding="utf-8")
    temporary.replace(path)


def mm(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def mv(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    d = 1 - c
    return ((c+x*x*d, x*y*d-z*s, x*z*d+y*s),
            (y*x*d+z*s, c+y*y*d, y*z*d-x*s),
            (z*x*d-y*s, z*y*d+x*s, c+z*z*d))


def rpy(angles):
    r, p, y = angles
    return mm(mm(rotation((0, 0, 1), y), rotation((0, 1, 0), p)),
              rotation((1, 0, 0), r))


def forward_kinematics(positions):
    """World link origins/rotations; base fixed at the published initial position."""
    positions = validate_positions(positions)
    transforms = {"base_link": (tuple(SPEC["default_root_position_m"]),
                                rpy((0, 0, 0)))}
    for joint in JOINTS:
        origin, orientation = transforms[joint["parent_link"]]
        point = add(origin, mv(orientation, joint["origin_xyz_m"]))
        joint_frame = mm(orientation, rpy(joint["origin_rpy_rad"]))
        child_frame = mm(joint_frame,
                         rotation(joint["axis_xyz"], positions[joint["name"]]))
        transforms[joint["child_link"]] = (point, child_frame)
    return transforms


def link_points(positions):
    return {name: point for name, (point, _) in
            forward_kinematics(positions).items()}
