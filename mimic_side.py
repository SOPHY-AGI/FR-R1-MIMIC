"""侧视辅助进程：一台摄像头 → RTMPose → 上臂前/后抬测量 → JSON 发布。

为什么单独一个进程：这台机器上两路 USB 摄像头**不能在同一个进程里**
同时开（MSMF 会抢源，第二路抓不到帧）。正面主入口用 DSHOW+MJPG 开 1 号，
本进程用默认 MSMF 开 2 号，两个进程各自持有一台摄像头。

本进程只做**测量**，不碰机器人、不做映射：
    相机 → pose_estimation.detect_pose → pose_schema.human_adapter
         → mapper.HumanMeasurement → data/side_stream/side_*.json（每帧唯一文件）

JSON 格式（主入口按 `ts` 判断是否过期）：
    {"ts": <monotonic>, "online": bool, "reason": str|null,
     "frame_size": [w, h],
     "arms": {"L": {...}, "R": {...}}}
    L/R 含 abduction_signed / flexion_signed / elbow_flex / valid_* / reason_* /
    conf_arm / conf_elbow（2026-12 新增后两者与 flexion_signed，向后兼容）。
    另有供 fusion_3d.py 使用的归一化上臂向量字段：
        dz_s = (elbow_x - shoulder_x) / L_s
        dy_s = -(elbow_y - shoulder_y) / L_s   （图像 y 向下，取负后向上为正）
        vec_valid = 肩/肘置信度 >= 0.3 且 L_s 有效
    其中 L_s = 0.58 * torso_px，torso_px 为当前帧肩中点到髋中点的像素距离；
    半身/髋点不可见时，退化使用当帧该侧上臂像素长（>=10px）作为 L_s，
    绝不使用任何历史长度。

侧视里 `abduction_signed`（肩→肘 相对向下轴的有符号角）看到的是**前/后抬**，
主入口把它当作 `upper_arm_flexion_signed` 使用。符号由现场标定决定。

用法：
    python mimic_side.py                       # 2 号摄像头，写 data/side_stream/
    python mimic_side.py --camera 2 --out data/side_stream
    python mimic_side.py --display             # 同时开预览窗口（调试用）
    python mimic_side.py --selftest            # 合成数据自测，不碰摄像头/模型
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Optional

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from mapper import HumanMeasurement                       # noqa: E402
from mimic_config import MimicConfigError, load_config    # noqa: E402
from pose_schema import human_adapter                     # noqa: E402

DEFAULT_OUT = SCRIPT_DIR / "data" / "side_stream"
DEFAULT_CAMERA = 2
VEC_CONF_MIN = 0.3
UPPER_ARM_TORSO_RATIO = 0.58
FALLBACK_ARM_MIN_PX = 10.0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="侧视辅助进程（测量上臂前/后抬，发布 JSON）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--camera", type=int, default=DEFAULT_CAMERA,
                   help="侧视摄像头编号")
    p.add_argument("--backend", choices=("msmf", "dshow", "auto"),
                   default="msmf",
                   help="摄像头后端；本机的侧视 2 号是 MSMF-only，默认 msmf")
    p.add_argument("--out", default=str(DEFAULT_OUT),
                   help="发布目录（每帧写一个唯一 JSON；主入口读最新一个）")
    p.add_argument("--config", default=str(SCRIPT_DIR / "mimic_config.json"),
                   help="映射配置（只取门控参数）")
    p.add_argument("--width", type=int, default=None,
                   help="期望宽度（默认不设置；MSMF 设分辨率可能卡几十秒）")
    p.add_argument("--height", type=int, default=None,
                   help="期望高度（默认不设置）")
    p.add_argument("--log-interval", type=float, default=1.0,
                   help="控制台读数间隔（秒；0 = 关闭）")
    p.add_argument("--display", action="store_true",
                   help="开预览窗口（调试；默认无窗口）")
    p.add_argument("--skip", type=int, default=2,
                   help="每 N 帧做一次姿态推理（默认 2 ≈15Hz；预览仍保持最近一次骨架）")
    p.add_argument("--selftest", action="store_true",
                   help="合成数据自测（不碰摄像头/模型）")
    return p


def _torso_pixel_length(schema: Optional[dict], frame_size) -> Optional[float]:
    """当前帧肩中点(neck)到髋中点(pelvis)的像素距离；无效返回 None。

    schema.derived_points 的 neck/pelvis 只在其两端关键点置信度 >= 0.3
    （human_adapter 门控）时存在；这里只使用当前帧，绝不缓存历史最大长度。
    """
    if not isinstance(schema, dict) or not frame_size:
        return None
    try:
        w, h = float(frame_size[0]), float(frame_size[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not (math.isfinite(w) and math.isfinite(h)) or w <= 0 or h <= 0:
        return None
    dp = schema.get("derived_points") or {}
    neck = dp.get("neck")
    pelvis = dp.get("pelvis")
    if not isinstance(neck, dict) or not isinstance(pelvis, dict):
        return None
    try:
        nx = float(neck["x"]) * w
        ny = float(neck["y"]) * h
        px = float(pelvis["x"]) * w
        py = float(pelvis["y"]) * h
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (nx, ny, px, py)):
        return None
    dist = math.hypot(px - nx, py - ny)
    return dist if dist > 1e-6 else None


def _arm_vector_fields(measures: dict, schema: Optional[dict],
                       frame_size) -> dict:
    """计算 arms.L/R 的 fusion_3d 归一化上臂向量字段（逐帧，无历史状态）。"""
    torso_px = _torso_pixel_length(schema, frame_size)
    base_L_s = (UPPER_ARM_TORSO_RATIO * torso_px) if torso_px is not None \
        else None
    out = {}
    for side in ("L", "R"):
        arm = (measures.get("arms") or {}).get(side) or {}
        conf_arm = arm.get("conf_arm")
        conf_ok = (conf_arm is not None
                   and math.isfinite(float(conf_arm))
                   and float(conf_arm) >= VEC_CONF_MIN)
        sh = arm.get("shoulder_px")
        el = arm.get("elbow_px")
        pts_ok = (isinstance(sh, (tuple, list)) and len(sh) >= 2
                  and isinstance(el, (tuple, list)) and len(el) >= 2)
        arm_len_px = None
        if pts_ok:
            try:
                arm_len_px = math.hypot(float(el[0]) - float(sh[0]),
                                        float(el[1]) - float(sh[1]))
                if not math.isfinite(arm_len_px):
                    arm_len_px = None
            except (TypeError, ValueError):
                arm_len_px = None
        if base_L_s is not None and base_L_s > 1e-6:
            L_side = base_L_s
        elif arm_len_px is not None and arm_len_px >= FALLBACK_ARM_MIN_PX:
            # 半身入镜、髋点不可见：退化用当帧该侧上臂像素长
            L_side = arm_len_px
        else:
            L_side = None
        valid = bool(conf_ok and L_side is not None and L_side > 1e-6
                     and arm.get("valid_arm") and pts_ok)
        if valid:
            dz_s = (float(el[0]) - float(sh[0])) / L_side
            dy_s = -(float(el[1]) - float(sh[1])) / L_side
        else:
            dz_s = None
            dy_s = None
        out[side] = {
            "dz_s": dz_s,
            "dy_s": dy_s,
            "vec_valid": valid,
        }
    return out


def _trim_arms(measures: dict, schema: Optional[dict] = None,
               frame_size=None) -> dict:
    """只保留主入口需要的字段，避免 JSON 里塞像素坐标。

    conf_arm / conf_elbow 为肩-肘 / 肩-肘-腕最小置信度（向后兼容，
    旧读取方忽略即可；3D 预览的 #14 等侧视映射直接使用 abduction_signed）。
    新增 dz_s / dy_s / vec_valid（供 fusion_3d.py，旧字段全部保留）。
    """
    vec = _arm_vector_fields(measures, schema, frame_size)
    out = {}
    for side in ("L", "R"):
        arm = measures["arms"][side]
        out[side] = {
            "abduction_signed": arm.get("abduction_signed"),
            "elbow_flex": arm.get("elbow_flex"),
            "valid_arm": bool(arm.get("valid_arm")),
            "valid_elbow": bool(arm.get("valid_elbow")),
            "reason_arm": arm.get("reason_arm"),
            "reason_elbow": arm.get("reason_elbow"),
            "conf_arm": arm.get("conf_arm"),
            "conf_elbow": arm.get("conf_elbow"),
            "dz_s": vec[side]["dz_s"],
            "dy_s": vec[side]["dy_s"],
            "vec_valid": vec[side]["vec_valid"],
        }
    return out


def _write_frame(out_dir: Path, payload: dict, seq: int,
                 frame_no: int) -> None:
    """每帧写一个唯一文件（纳秒时间戳命名），主入口读最新一个。

    单文件 `os.replace` 在 Windows 上会被读者短暂锁住并抛
    `PermissionError`；唯一文件名不覆盖任何现有文件，因此没有竞争。
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    name = out_dir / f"side_{seq:020d}.json"
    tmp = out_dir / f".tmp_{seq:020d}"
    tmp.write_text(json.dumps(payload, ensure_ascii=False) + "\n",
                   encoding="utf-8")
    os.replace(tmp, name)
    # 保留最近 60 个，避免目录无限膨胀
    if frame_no % 50 == 0:
        files = sorted(out_dir.glob("side_*.json"))
        for old in files[:-60]:
            try:
                old.unlink()
            except OSError:
                pass


def _fmt(value) -> str:
    return "--" if value is None else f"{float(value):+6.1f}"


def run(args: argparse.Namespace) -> None:
    # 重依赖按需加载，保证 --selftest 可在没有 cv2/camera 的环境运行
    import cv2
    from capture import CameraCapture
    from pose_estimation import detect_pose, get_detector
    cfg = load_config(args.config)
    g = cfg["global"]
    meas = HumanMeasurement(visibility_min=g["visibility_min"],
                            edge_margin=g["edge_margin"],
                            min_segment_ratio=g["min_segment_ratio"])
    backend = {"msmf": cv2.CAP_MSMF, "dshow": cv2.CAP_DSHOW,
               "auto": None}[args.backend]
    # 先加载 ONNX，再开摄像头；否则首帧推理的几秒会把 DSHOW 缓冲拖死
    print("[side] loading pose model ...", flush=True)
    get_detector()
    cap = CameraCapture(index=args.camera, width=args.width,
                        height=args.height, backend=backend)
    if not cap.open():
        print(f"[side] 打不开摄像头 #{args.camera}；先跑 "
              f"`python main_mimic_demo.py --list-cameras` 看编号")
        sys.exit(2)

    out_path = Path(args.out)
    print(f"[side] 侧视进程：cam#{args.camera} → {out_path}/side_*.json")
    print("[side] 只测量、不控制机器人；主入口用 --side-view 读取")

    window = "mimic side view"
    renderer = None
    if args.display:
        from mimic_output import FrameRenderer
        renderer = FrameRenderer(draw_skeleton=True)
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 640, 480)
        cv2.moveWindow(window, 720, 80)
    last_log = -1e9
    frame_no = 0
    none_streak = 0
    try:
        with cap:
            while True:
                frame = cap.read()
                if frame is None:
                    none_streak += 1
                    if none_streak >= 200:
                        break
                    time.sleep(0.05)
                    continue
                none_streak = 0
                frame_no += 1
                if args.skip > 1 and (frame_no % args.skip) != 0:
                    if args.display:
                        # 跳过推理的帧不用无骨架画面覆盖窗口：保持显示最近一次
                        # 推理标注好的骨架帧，仅处理窗口按键/事件。
                        if (cv2.waitKey(1) & 0xFF) in (27, ord("q")):
                            break
                    continue
                pose = detect_pose(frame, cache_key="mimic-side")
                schema = human_adapter(pose)
                size = (frame.shape[1], frame.shape[0])
                measures = meas.update(schema, size)
                now = time.monotonic()
                _write_frame(out_path, {
                    "ts": now,
                    "online": bool(measures["online"]),
                    "reason": measures["reason"],
                    "frame_size": list(measures["frame_size"] or size),
                    "arms": _trim_arms(
                        measures, schema, measures["frame_size"] or size),
                }, time.time_ns(), frame_no)
                if args.log_interval > 0 and now - last_log >= args.log_interval:
                    last_log = now
                    print(f"[side] t={now:8.1f}s online={measures['online']} "
                          f"L={_fmt(measures['arms']['L']['abduction_signed'])}"
                          f"({measures['arms']['L']['reason_arm'] or 'ok'}) "
                          f"R={_fmt(measures['arms']['R']['abduction_signed'])}"
                          f"({measures['arms']['R']['reason_arm'] or 'ok'})",
                          flush=True)
                if args.display and renderer is not None:
                    renderer.draw_skeleton_frame(frame, pose)
                    cv2.putText(frame, "SIDE VIEW (flexion source)",
                                (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (0, 255, 255), 1, cv2.LINE_AA)
                    cv2.imshow(window, frame)
                    if (cv2.waitKey(1) & 0xFF) in (27, ord("q")):
                        break
    finally:
        if args.display:
            cv2.destroyAllWindows()


def _synthetic_schema(px: dict, size=(640, 480)) -> dict:
    w, h = size
    landmarks = [(0.5, 0.5, 0.0, 0.0) for _ in range(17)]
    for pid, (x, y) in px.items():
        landmarks[pid] = (x / w, y / h, 0.0, 1.0)
    return human_adapter({"landmarks": landmarks, "image_size": size})


def selftest() -> None:
    """合成侧视姿态：前抬 45°、右臂字段、归一化上臂向量、JSON 与默认 --skip。"""
    # 侧视：肩 5 在 (200,100)，肘 7 向前抬到 45°（图像左 = 前方）
    length = 120
    el = (200 - length * math.sin(math.radians(45)),
          100 + length * math.cos(math.radians(45)))
    px = {5: (200, 100), 7: (int(el[0]), int(el[1])),
          9: (int(el[0]), int(el[1]) + 120),
          6: (220, 100), 8: (220, 220), 10: (220, 340),
          11: (200, 300), 12: (220, 300)}
    schema = _synthetic_schema(px)
    meas = HumanMeasurement()
    out = meas.update(schema, (640, 480))
    assert out["online"], out
    l = out["arms"]["L"]
    assert l["valid_arm"], l
    assert abs(l["abduction_signed"] + 45.0) < 1.0, l["abduction_signed"]
    r = out["arms"]["R"]
    assert r["valid_arm"], r
    assert abs(r["abduction_signed"]) < 1.0, r["abduction_signed"]
    trimmed = _trim_arms(out, schema, (640, 480))
    assert "conf_arm" in trimmed["L"] and "conf_elbow" in trimmed["L"], trimmed
    assert trimmed["L"]["conf_arm"] == 1.0, trimmed["L"]
    assert trimmed["L"]["abduction_signed"] is not None, trimmed["L"]
    assert trimmed["R"]["abduction_signed"] is not None, trimmed["R"]
    # 躯干像素长 = 肩中点 (210,100) 到髋中点 (210,300) ≈ 200px；L_s = 0.58*torso
    torso_px = _torso_pixel_length(schema, (640, 480))
    assert torso_px is not None and abs(torso_px - 200.0) < 0.5, torso_px
    L_s = UPPER_ARM_TORSO_RATIO * torso_px
    for side in ("L", "R"):
        t = trimmed[side]
        assert t["vec_valid"] is True, t
        sh = out["arms"][side]["shoulder_px"]
        elb = out["arms"][side]["elbow_px"]
        exp_dz = (elb[0] - sh[0]) / L_s
        exp_dy = -(elb[1] - sh[1]) / L_s
        assert abs(t["dz_s"] - exp_dz) < 1e-9, (t["dz_s"], exp_dz)
        assert abs(t["dy_s"] - exp_dy) < 1e-9, (t["dy_s"], exp_dy)
    assert trimmed["L"]["dz_s"] < 0.0, trimmed["L"]     # 图像左 = 前方
    assert trimmed["R"]["dz_s"] < 0.2 and trimmed["R"]["dy_s"] < -0.9, trimmed["R"]
    # 髋点不可见（半身入镜）：退化用当帧该侧上臂像素长，仍能产出有效向量
    px_no_hip = {k: v for k, v in px.items() if k not in (11, 12)}
    schema_nh = _synthetic_schema(px_no_hip)
    assert _torso_pixel_length(schema_nh, (640, 480)) is None, schema_nh
    out_nh = meas.update(schema_nh, (640, 480))
    trimmed_nh = _trim_arms(out_nh, schema_nh, (640, 480))
    for side in ("L", "R"):
        t = trimmed_nh[side]
        assert t["vec_valid"] is True, t
        sh = out_nh["arms"][side]["shoulder_px"]
        elb = out_nh["arms"][side]["elbow_px"]
        arm_len = math.hypot(elb[0] - sh[0], elb[1] - sh[1])
        assert arm_len >= 10.0, arm_len
        exp_dz = (elb[0] - sh[0]) / arm_len
        exp_dy = -(elb[1] - sh[1]) / arm_len
        assert abs(t["dz_s"] - exp_dz) < 1e-9, (t["dz_s"], exp_dz)
        assert abs(t["dy_s"] - exp_dy) < 1e-9, (t["dy_s"], exp_dy)
        assert abs(math.hypot(t["dz_s"], t["dy_s"]) - 1.0) < 1e-9, t
    # 无髋且上臂像素长 <10px：仍标记 vec_valid=false
    px_short_arm = dict(px_no_hip)
    px_short_arm[7] = (200, 109)      # 肩5(200,100) → 肘7 距离 9px < 10
    px_short_arm[8] = (220, 109)      # 肩6(220,100) → 肘8 距离 9px < 10
    px_short_arm[9] = (200, 200)
    px_short_arm[10] = (220, 200)
    schema_sa = _synthetic_schema(px_short_arm)
    out_sa = meas.update(schema_sa, (640, 480))
    trimmed_sa = _trim_arms(out_sa, schema_sa, (640, 480))
    for side in ("L", "R"):
        assert trimmed_sa[side]["vec_valid"] is False, trimmed_sa[side]
        assert trimmed_sa[side]["dz_s"] is None, trimmed_sa[side]
    # 当前帧躯干变短一帧：尺度跟随当前帧变化，不沿用上一帧长度
    px_short = dict(px)
    px_short[11] = (200, 200)
    px_short[12] = (220, 200)
    schema_short = _synthetic_schema(px_short)
    out_short = meas.update(schema_short, (640, 480))
    trimmed_short = _trim_arms(out_short, schema_short, (640, 480))
    assert abs(trimmed_short["R"]["dy_s"]) > abs(trimmed["R"]["dy_s"]) * 1.8, \
        (trimmed_short["R"]["dy_s"], trimmed["R"]["dy_s"])
    json.dumps({"ts": 0.0, "online": True, "arms": trimmed})
    assert build_parser().parse_args([]).skip == 2, "default --skip should be 2"
    print("  selftest_mimic_side: OK")


def main() -> None:
    args = build_parser().parse_args()
    if args.selftest:
        selftest()
        print("mimic_side selftest: ALL PASSED")
        return
    try:
        run(args)
    except (MimicConfigError, KeyboardInterrupt) as exc:
        if isinstance(exc, MimicConfigError):
            print(f"[side] 配置错误：{exc}")
            sys.exit(2)


if __name__ == "__main__":
    main()
