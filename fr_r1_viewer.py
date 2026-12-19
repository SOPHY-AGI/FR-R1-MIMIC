"""View the actual manufacturer mesh in MuJoCo (kinematic preview only)."""
import argparse
import json
import time
from pathlib import Path

from fr_r1 import JOINTS, NAMES, SPEC, packet, standing, validate_packet


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mjcf", required=True, type=Path,
                        help="Pinned FR-R1.xml from the FR-R1 repository")
    parser.add_argument("--pose", type=Path, help="Optional continuously updated pose JSON")
    args = parser.parse_args()
    import mujoco
    import mujoco.viewer
    model = mujoco.MjModel.from_xml_path(str(args.mjcf.resolve()))
    if (model.nq, model.nv, model.nu) != (34, 33, 27):
        raise ValueError("Not the expected floating-base FR-R1 model")
    for j in JOINTS:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j["name"])
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, j["name"])
        if (jid < 0 or aid != j["index"]
                or int(model.jnt_qposadr[jid]) != j["mujoco"]["qpos_index"]
                or int(model.jnt_dofadr[jid]) != j["mujoco"]["qvel_index"]
                or any(abs(a-b) > 1e-6 for a, b in
                       zip(model.jnt_range[jid], j["position_limits_rad"]))
                or any(abs(a-b) > 1e-6 for a, b in
                       zip(model.jnt_axis[jid], j["axis_xyz"]))):
            raise ValueError(f"Model does not match reference: {j['name']}")
    data = mujoco.MjData(model)
    current = packet(standing())
    last_mtime = None
    with mujoco.viewer.launch_passive(model, data) as view:
        while view.is_running():
            if args.pose and args.pose.exists():
                mtime = args.pose.stat().st_mtime_ns
                if mtime != last_mtime:
                    try:
                        current = validate_packet(json.loads(args.pose.read_text(encoding="utf-8")))
                    except (ValueError, OSError) as error:
                        print(f"Pose ignored: {error}")
                    last_mtime = mtime
            with view.lock():
                data.qpos[:3] = SPEC["default_root_position_m"]
                data.qpos[3:7] = [1, 0, 0, 0]
                data.qpos[7:] = [current["positions_rad"][name] for name in NAMES]
                data.qvel[:] = 0
                mujoco.mj_forward(model, data)
            view.sync()
            time.sleep(1/60)


if __name__ == "__main__":
    main()
