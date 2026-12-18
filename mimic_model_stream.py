"""摄像头人体动作 → 控制台 3D 模型姿态 JSON。

流程：
    CameraCapture → pose_estimation.detect_pose → pose_schema.human_adapter
    → model_mimic_map.json → data/model_pose.json

Blender 端用 LIVE_MIMIC（file source）读这个 JSON 驱动骨架。

运行（用带 cv2/onnxruntime 的 venv）：
    "<path-to-venv>\\Scripts\\python.exe" ^
      mimic_model_stream.py --camera 0 --out data/model_pose.json

常用参数：
    --list-cameras          枚举 0..N-1
    --show                  打开 OpenCV 预览窗（可选）
    --mirror                水平翻转画面（摄像头本身镜像时用）
    --duration 10           跑 10 秒后退出（测试）
    --hold 0.8              丢失人体超过 0.8s 后回中立
"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys
import threading
import time
from pathlib import Path
from typing import Dict, Optional

import cv2

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from capture import CameraCapture, probe_cameras  # noqa: E402
from pose_estimation import detect_pose, get_detector  # noqa: E402
from mimic_output import FrameRenderer                  # noqa: E402
from pose_schema import human_adapter              # noqa: E402

SERVO_IDS = [1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17,
             19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30]
LEG_IDS = {21, 22, 23, 24, 25, 26}

# 关键点/角度门控：至少达到 “ok” 级才用来驱动模型。
# 0.3 只适合“有没有点”，0.5 才能保证位置可信；画面边缘的腿点通常 0.05~0.2。
CONF_MIN = 0.5         # 腿/腰：位置必须很可信才算
CONF_MIN_ARM = 0.30    # 手臂/头：保持响应，2D 手点本来就容易掉
KP_VIS_MIN = 0.3       # 低于此值的点不参与平滑（保留上次位置只用于显示）
KP_TAU_S = 0.09        # 关键点级一阶低通，压掉 1~3px 抖动

# 正面 2D 区分“向前抬”和“向侧抬”：
#   侧抬：上臂在画面内旋转，投影长度不变（≈ 0.75×肩宽）
#   前抬：上臂指向镜头，投影长度变短 → 用 acos(投影长/静止长) 估计前抬角
REST_UPPER_ARM_RATIO = 0.75
ARM_FORESIGHT_RATIO = 0.55   # 投影短于此值 = 手臂朝镜头，不再当侧抬

# 腿静止门控：关键点整体速度（归一化图像/秒）低于 OFF 冻结、高于 ON 才跟随。
LEG_KP = (11, 12, 13, 14, 15, 16)
LEG_MOVE_ON = 0.095
LEG_MOVE_OFF = 0.045


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


class LatestFrame:
    """摄像头读帧放到后台线程：主循环永远取“最新一帧”，不排进旧帧队列。

    推理一帧约 85ms，而摄像头 30fps；同步 read→infer 会让 DSHOW 缓冲越积越多，
    模型看到的画面比真人晚 100~300ms。后台线程持续读、旧帧直接丢，推理开始时
    拿到的帧最多滞后一个摄像头周期（~33ms）。
    """

    def __init__(self, cap: CameraCapture) -> None:
        self.cap = cap
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="camera-latest",
                                        daemon=True)

    def _run(self) -> None:
        while not self._stop.is_set():
            frame = self.cap.read()
            if frame is None:
                time.sleep(0.005)
                continue
            with self._lock:
                self._frame = frame
                self._seq += 1

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)

    def latest(self, last_seq: int, timeout: float = 0.25):
        """等一帧比 last_seq 新的画面；超时返回 (None, last_seq)。"""
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                if self._seq != last_seq and self._frame is not None:
                    return self._frame, self._seq
            if time.monotonic() >= deadline:
                return None, last_seq
            time.sleep(0.001)


class LandmarkSmoother:
    """对 17 个 COCO 关键点做一阶低通；显示和角度推导都用平滑后的点。

    RTMPose 单帧关键点有 1~3px 抖动，直接算角度会让站着不动的人看起来在动
    （腿尤其明显）。这里只平滑位置，不改原始 visibility。
    """

    def __init__(self, tau: float = KP_TAU_S) -> None:
        self.tau = tau
        self.prev = None
        self.t = None

    def reset(self) -> None:
        self.prev = None
        self.t = None

    def update(self, pose: Optional[dict], now: float) -> Optional[dict]:
        if pose is None or not pose.get("landmarks"):
            self.reset()
            return pose
        lms = pose["landmarks"]
        if self.prev is None:
            self.prev = [list(lm) for lm in lms]
            self.t = now
            return pose
        dt = max(1e-3, now - self.t)
        self.t = now
        a = 1.0 - math.exp(-dt / self.tau)
        out = []
        for i, lm in enumerate(lms):
            x, y, z, v = lm
            px, py, pz, pv = self.prev[i]
            if float(v) >= KP_VIS_MIN:
                nx = px + a * (x - px)
                ny = py + a * (y - py)
                self.prev[i] = [nx, ny, z, v]
                out.append([nx, ny, z, v])
            else:
                # 看不见的点保持上次位置（连接线/角度层还会按 visibility 门控）
                out.append([px, py, pz, v])
        return {"landmarks": [tuple(p) for p in out],
                "image_size": pose.get("image_size")}


def front_arm_metrics(pose: Optional[dict]) -> Dict[str, dict]:
    """正面 2D 上臂投影：ratio=上臂长/肩宽，forward=估计的前抬角。"""
    out: Dict[str, dict] = {"L": {"ratio": None, "forward": None},
                            "R": {"ratio": None, "forward": None}}
    if not pose or not pose.get("landmarks") or not pose.get("image_size"):
        return out
    lms = pose["landmarks"]
    w, h = pose["image_size"]

    def px(i):
        x, y, _, v = lms[i]
        return (x * w, y * h, float(v))

    s5, s6 = px(5), px(6)
    width = (math.hypot(s6[0] - s5[0], s6[1] - s5[1])
             if s5[2] >= KP_VIS_MIN and s6[2] >= KP_VIS_MIN else None)
    for key, sh_i, el_i in (("L", 5, 7), ("R", 6, 8)):
        a, b = px(sh_i), px(el_i)
        if a[2] < KP_VIS_MIN or b[2] < KP_VIS_MIN or not width or width < 1e-3:
            continue
        ratio = math.hypot(b[0] - a[0], b[1] - a[1]) / width
        out[key] = {
            "ratio": ratio,
            "forward": math.degrees(math.acos(clamp(ratio / REST_UPPER_ARM_RATIO, 0.0, 1.0))),
        }
    return out


def leg_keypoint_speed(prev: Optional[list], lms: list, dt: float) -> float:
    """髋/膝/踝 6 个点的平均移动速度（归一化图像单位/秒）。"""
    if not prev or dt <= 0:
        return 0.0
    ds = []
    for pid in LEG_KP:
        p0 = prev[pid]
        p1 = lms[pid]
        if p0[3] < KP_VIS_MIN or p1[3] < KP_VIS_MIN:
            continue
        ds.append(math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    return (sum(ds) / len(ds)) / dt if ds else 0.0


def load_map(path: Path) -> Dict[int, dict]:
    d = json.loads(path.read_text(encoding="utf-8"))
    out = {}
    for j in d.get("joints", []):
        out[int(j["servo_id"])] = j
    return out


def signed_torso_angle(schema: dict) -> Optional[float]:
    j = schema.get("joints", {}).get("waist_pitch") or {}
    ang = j.get("angle_deg")
    if ang is None:
        return None
    dp = schema.get("derived_points") or {}
    tv = dp.get("torso_vector") or {}
    dx = tv.get("dx")
    if dx is None:
        return float(ang)
    return float(ang) if float(dx) >= 0 else -float(ang)


def read_side_view(directory: str, timeout: float) -> Optional[dict]:
    try:
        files = sorted(Path(directory).glob("side_*.json"))
        if not files:
            return None
        f = files[-1]
        if time.time() - f.stat().st_mtime > timeout:
            return None
        return json.loads(f.read_text(encoding="utf-8"))
    except Exception:
        return None


def source_angle(schema: dict, source: Optional[str],
                 side_state: Optional[dict] = None) -> Optional[float]:
    if not source:
        return None
    front_arm = (schema.get("derived_points") or {}).get("front_arm") or {}
    if source in ("side_left_flexion", "side_right_flexion"):
        key = "L" if source == "side_left_flexion" else "R"
        arm = ((side_state or {}).get("arms") or {}).get(key) or {}
        if arm.get("valid_arm") and arm.get("abduction_signed") is not None:
            return float(arm["abduction_signed"])
        # 侧视看不到人时，用正面 2D 上臂投影长度估前抬：
        # 侧抬投影长度不变 → 0；前抬投影变短 → 正角。避免“前抬被当成侧抬”。
        return (front_arm.get(key) or {}).get("forward")

    # 正面 2D 看不出肘部朝镜头方向的屈伸；侧视进程有 valid_elbow 时优先用它。
    if side_state and source.startswith("elbow_"):
        key = "L" if "left" in source else "R"
        arm = (side_state.get("arms") or {}).get(key) or {}
        if arm.get("valid_elbow") and arm.get("elbow_flex") is not None:
            return float(arm["elbow_flex"])

    # 上臂投影明显变短 = 手臂朝镜头，这时正面 2D 角不是“侧抬”，
    # 交给前抬量（side_*_flexion）驱动，肩膀不会再往侧面甩。
    if source in ("shoulder_left_pitch", "shoulder_right_pitch"):
        key = "L" if "left" in source else "R"
        ratio = (front_arm.get(key) or {}).get("ratio")
        if ratio is not None and float(ratio) < ARM_FORESIGHT_RATIO:
            return 0.0

    if source == "waist_pitch_signed":
        entry = (schema.get("joints") or {}).get("waist_pitch") or {}
        ang = entry.get("angle_deg")
        conf = entry.get("confidence")
        if ang is None:
            return None
        if conf is not None and float(conf) < CONF_MIN:
            return None
        return signed_torso_angle(schema)
    entry = (schema.get("joints") or {}).get(source) or {}
    ang = entry.get("angle_deg")
    conf = entry.get("confidence")
    if ang is None:
        return None
    is_arm_head = (source.startswith(("shoulder_", "elbow_", "wrist_"))
                   or source in ("head_yaw", "neck_pitch"))
    conf_min = CONF_MIN_ARM if is_arm_head else CONF_MIN
    if conf is not None and float(conf) < conf_min:
        return None
    return float(ang)


def neutral() -> dict:
    return {"joints": {str(sid): {"angle": 180.0, "rel": 0.0} for sid in SERVO_IDS}}


def write_atomic(path: Path, obj: dict) -> bool:
    """Windows 上 Blender 端可能正在读同一个文件；os.replace 会偶发 PermissionError，
    这里重试几次，再退回直接写。读端有 last-good 缓存，能容忍半截 JSON。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    txt = json.dumps(obj, ensure_ascii=False)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(txt, encoding="utf-8")
    for _ in range(20):
        try:
            os.replace(tmp, path)
            return True
        except PermissionError:
            time.sleep(0.01)
        except OSError:
            time.sleep(0.01)
    try:
        path.write_text(txt, encoding="utf-8")
        return True
    except Exception as e:  # noqa: BLE001
        print("[model-mimic] write failed: %s" % e, file=sys.stderr)
        return False


def build_pose(schema: Optional[dict], mapping: Dict[int, dict],
               last_rel: Dict[int, float], side_state: Optional[dict] = None) -> dict:
    joints = {}
    for sid in SERVO_IDS:
        cfg = mapping.get(sid)
        if not cfg or not cfg.get("enabled"):
            joints[str(sid)] = {"angle": 180.0, "rel": 0.0, "source": None}
            continue
        ang = source_angle(schema, cfg.get("source"), side_state) if schema else None
        if ang is None:
            rel = last_rel.get(sid, 0.0)
        else:
            rel = float(cfg.get("sign", 1)) * float(cfg.get("scale", 1.0)) * ang
            rel += float(cfg.get("offset", 0.0))
            rel = clamp(rel, float(cfg.get("min_deg", -180)), float(cfg.get("max_deg", 180)))
            last_rel[sid] = rel
        joints[str(sid)] = {
            "angle": round(180.0 + rel, 2),
            "rel": round(rel, 2),
            "source": cfg.get("source"),
        }
    return {"timestamp": round(time.time(), 3), "source": "camera", "joints": joints}


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--backend", choices=("auto", "dshow", "msmf"), default="auto")
    ap.add_argument("--fourcc", default=None)
    ap.add_argument("--out", default="data/model_pose.json")
    ap.add_argument("--map", default="model/model_mimic_map.json")
    ap.add_argument("--side-view", default=None,
                    help="侧视进程输出目录（mimic_side.py --out）")
    ap.add_argument("--side-timeout", type=float, default=0.6)
    ap.add_argument("--hold", type=float, default=0.8)
    ap.add_argument("--neutral-seconds", type=float, default=1.5,
                    help="开头站静止 1.5s，自动把腿的站立角置零（0=关闭）")
    ap.add_argument("--duration", type=float, default=0)
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--mirror", action="store_true")
    ap.add_argument("--list-cameras", action="store_true")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    if args.list_cameras:
        print(json.dumps(probe_cameras(6), ensure_ascii=False, indent=1))
        return 0

    out = (ROOT / args.out).resolve() if not os.path.isabs(args.out) else Path(args.out)
    map_path = (ROOT / args.map).resolve() if not os.path.isabs(args.map) else Path(args.map)
    mapping = load_map(map_path)
    backend = {"auto": None, "dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF}[args.backend]
    fourcc = args.fourcc

    # 先把 ONNX 模型加载好，再开摄像头；否则第一次推理的几秒里 DSHOW 缓冲会砸掉后续读帧
    print("[model-mimic] loading pose model ...", flush=True)
    get_detector()
    cap = CameraCapture(index=args.camera, width=args.width, height=args.height,
                        backend=backend, fourcc=fourcc)
    last_rel: Dict[int, float] = {}
    last_pose_ts = 0.0
    last_write_ts = 0.0
    frames = 0
    none_streak = 0
    smoother = LandmarkSmoother()
    leg_samples = {sid: [] for sid in LEG_IDS}
    leg_neutral = None
    neutral_start = None
    last_leg_rel = {sid: 0.0 for sid in LEG_IDS}
    leg_active = False
    leg_speed = 0.0
    prev_lms = None
    prev_lms_t = None
    disp_lms = None          # 预览里冻结腿关键点时用的上一帧
    side_state = None
    last_side_read = -1e9
    t0 = time.monotonic()
    last_log = t0

    def leg_ready(schema: dict, sid: int) -> bool:
        src = (mapping.get(sid) or {}).get("source")
        return bool(src) and source_angle(schema, src, side_state) is not None

    print("[model-mimic] camera=%d out=%s map=%s" % (args.camera, out, map_path))
    win = "model mimic"
    renderer = FrameRenderer(draw_skeleton=True) if args.show else None
    if args.show:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 640, 480)
        cv2.moveWindow(win, 40, 80)
    if not cap.open():
        print("[model-mimic] 摄像头打开失败；先跑 --list-cameras", file=sys.stderr)
        return 2
    reader = LatestFrame(cap)
    reader.start()
    last_seq = 0
    try:
        while True:
            frame, seq = reader.latest(last_seq)
            if frame is None:
                # 摄像头偶尔抽一帧/初始化慢；不要立刻退出
                none_streak += 1
                if none_streak >= 20:
                    break
                continue
            last_seq = seq
            none_streak = 0
            if args.mirror:
                frame = cv2.flip(frame, 1)
            now = time.monotonic()
            if args.duration and now - t0 >= args.duration:
                break

            pose = detect_pose(frame, cache_key="model_mimic")
            sp_pose = smoother.update(pose, now)
            if args.side_view and now - last_side_read >= 0.1:
                side_state = read_side_view(args.side_view, args.side_timeout)
                last_side_read = now
            if pose is not None and sp_pose is not None:
                last_pose_ts = now
                # 腿静止门控：用平滑后的髋/膝/踝点速度判断人是否真的在动
                if prev_lms is not None and prev_lms_t is not None:
                    leg_speed = leg_keypoint_speed(prev_lms, sp_pose["landmarks"],
                                                   max(1e-3, now - prev_lms_t))
                    if leg_active and leg_speed < LEG_MOVE_OFF:
                        leg_active = False
                    elif not leg_active and leg_speed > LEG_MOVE_ON:
                        leg_active = True
                prev_lms = sp_pose["landmarks"]
                prev_lms_t = now

                schema = human_adapter(sp_pose)
                schema.setdefault("derived_points", {})["front_arm"] = \
                    front_arm_metrics(sp_pose)
                obj = build_pose(schema, mapping, last_rel, side_state)

                # 腿：开头站静止时用可信的腿角自动对零；不可信就继续等，
                # 最多等 10s，避免摄像头一直看不到腿时永远不结束。
                if args.neutral_seconds > 0 and leg_neutral is None:
                    if neutral_start is None:
                        neutral_start = now
                    wait = now - neutral_start < args.neutral_seconds
                    ready = all(leg_ready(schema, sid) for sid in LEG_IDS)
                    if wait or (not ready and now - neutral_start < 10.0):
                        for sid in LEG_IDS:
                            if leg_ready(schema, sid):
                                leg_samples[sid].append(float(obj["joints"][str(sid)]["rel"]))
                            obj["joints"][str(sid)] = {
                                "angle": 180.0, "rel": 0.0,
                                "source": mapping.get(sid, {}).get("source")}
                        if now - neutral_start >= 10.0 and not ready:
                            print("[model-mimic] leg neutral skipped (leg keypoints not visible)",
                                  flush=True)
                            leg_neutral = {sid: 0.0 for sid in LEG_IDS}
                    else:
                        leg_neutral = {
                            sid: (statistics.median(v) if len(v) >= 3 else 0.0)
                            for sid, v in leg_samples.items()
                        }
                        print("[model-mimic] leg neutral:",
                              {k: round(v, 1) for k, v in leg_neutral.items()},
                              "samples", {k: len(v) for k, v in leg_samples.items()},
                              flush=True)

                if leg_neutral is not None:
                    for sid in LEG_IDS:
                        raw = float(obj["joints"][str(sid)]["rel"])
                        rel = clamp(raw - float(leg_neutral.get(sid, 0.0)), -35.0, 60.0)
                        obj["joints"][str(sid)] = {"angle": round(180.0 + rel, 2),
                                                   "rel": round(rel, 2),
                                                   "source": mapping.get(sid, {}).get("source")}
                    if not leg_active:
                        # 冻结：腿实际没动，保持上一次的值，不让关键点抖动带着走
                        for sid in LEG_IDS:
                            rel = last_leg_rel[sid]
                            obj["joints"][str(sid)] = {
                                "angle": round(180.0 + rel, 2), "rel": round(rel, 2),
                                "source": mapping.get(sid, {}).get("source")}
                            last_rel[sid] = rel
                    else:
                        last_leg_rel = {sid: float(obj["joints"][str(sid)]["rel"])
                                        for sid in LEG_IDS}
                else:
                    last_leg_rel = {sid: 0.0 for sid in LEG_IDS}
            else:
                smoother.reset()
                prev_lms = None
                prev_lms_t = None
                disp_lms = None
                leg_speed = 0.0
                if now - last_pose_ts <= args.hold:
                    obj = build_pose(None, mapping, last_rel, side_state)
                else:
                    last_rel.clear()
                    obj = neutral()
            obj["fps"] = round(frames / max(1e-3, now - t0), 1)
            # 限到 30Hz 写盘，避免无意义地刷文件
            if now - last_write_ts >= 1.0 / 30.0:
                write_atomic(out, obj)
                last_write_ts = now
            frames += 1

            if now - last_log >= 1.0:
                j = obj["joints"]
                print("[model-mimic] pose=%s fps=%.1f leg=%s speed=%.3f  headY=%s shL=%s "
                      "elbL=%s elbR=%s hipL=%s kneeL=%s waistY=%s waistP=%s" % (
                          "Y" if pose is not None else "N", obj["fps"],
                          "MOVE" if leg_active else "HOLD", leg_speed,
                          j["1"]["rel"], j["4"]["rel"], j["6"]["rel"], j["11"]["rel"],
                          j["21"]["rel"], j["23"]["rel"], j["12"]["rel"], j["14"]["rel"]))
                last_log = now

            if args.show:
                if renderer is not None and sp_pose is not None:
                    draw_pose = sp_pose
                    # 腿门控为 HOLD 时，预览里的腿关键点也一起冻结：
                    # 人没动，画面上的腿骨架就不该抖。
                    if not leg_active and disp_lms is not None:
                        lms = [list(p) for p in sp_pose["landmarks"]]
                        for pid in LEG_KP:
                            lms[pid] = list(disp_lms[pid])
                        draw_pose = {"landmarks": [tuple(p) for p in lms],
                                     "image_size": sp_pose.get("image_size")}
                    disp_lms = draw_pose["landmarks"]
                    renderer.draw_skeleton_frame(frame, draw_pose)
                cv2.putText(frame, "pose=%s fps=%.1f legs=%s" % (
                    "Y" if pose is not None else "N", obj["fps"],
                    "MOVE" if leg_active else "HOLD"), (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.imshow(win, frame)
                key = cv2.waitKey(1) & 0xFF
                if key == 27:
                    break
                if key == ord("n"):
                    leg_neutral = None
                    neutral_start = None
                    leg_samples = {sid: [] for sid in LEG_IDS}
                    last_leg_rel = {sid: 0.0 for sid in LEG_IDS}
                    leg_active = False
                    leg_speed = 0.0
                    print("[model-mimic] re-zero legs: stand still for %.1fs" % args.neutral_seconds,
                          flush=True)
    finally:
        try:
            reader.stop()
        except Exception:
            pass
        try:
            cap.release()
        except Exception:
            pass
        if args.show:
            cv2.destroyAllWindows()
        try:
            write_atomic(out, neutral())
            print("[model-mimic] stopped; neutral written to %s" % out)
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
