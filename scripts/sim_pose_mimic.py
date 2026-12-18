#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无摄像头模拟骨架 → 机器人模仿全链路（默认 dry-run，`--live` 才下真机）。

链路（与真实摄像头流程同一套代码）：
    合成 COCO17 关键点（正面 + 侧面）
      → pose_schema.human_adapter → mapper.MimicMapper
      → safety.SafetyGovernor（强制 6°/帧、45°/s、白名单 {3,6,8,13}）
      → bridge.stream_client.StreamLink（--live：直连控制盒 IP，TCP 控制 + UDP 25Hz 推流）
        或 DryRunTransport（默认，不建连接）
      → 控制盒本地 50Hz 临界阻尼平滑插值循环 → 真机舵机

模拟动作（共 22s @ 25Hz，只做手臂，不碰头部；节奏柔和，速度均低于 45°/s）：
    0–10s   左臂缓慢前抬再放下（13 左肩前抬 36.5° + 3 左肘 80°）
    10–20s  右臂外展并放下（6 右肩外展 36.5° + 8 右肘 80°）
    20–22s  双臂轻摆（3/8 肘 15° + 6 轻微外展 8°）

安全：
  * 默认 dry-run：不创建任何网络连接、不发真机；
  * `--live` 前置：服务 connected、4 路白名单舵机全部可读、位置在 [50,3600]；
  * `--live` 使能走服务端「READ→goal=当前位置→torque_enable=1」，任一 READ 失败整单中止；
  * 退出：经 TCP park 由控制盒本地按限速平滑回到测试起始位并保持（不自动失能），
    再关闭服务端串口 fd；不依赖 UDP/ACK。

用法：
    python scripts/sim_pose_mimic.py                         # dry-run（含插值器离线仿真）
    python scripts/sim_pose_mimic.py --live --host 192.168.137.200  # 真机直连
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
for _p in (str(ROOT), str(ROOT / "bridge")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from mimic_config import load_config                     # noqa: E402
from mapper import HumanMeasurement, MimicMapper         # noqa: E402
from pose_schema import human_adapter                    # noqa: E402
from safety import (ALLOWED_SERVO_IDS, DEG_PER_TICK,     # noqa: E402
                    TICKS_PER_DEG, SafetyGovernor)
from stream_client import StreamLink, StreamLinkError    # noqa: E402
from smoother import SmoothedChannel                     # noqa: E402

FRAME_SIZE = (640, 480)
HARD_MAX_STEP_DEG = 6.0
HARD_MAX_SPEED_DEG_S = 45.0

# 动作分段时长（秒）：总时长控制在 20–22s，保证放大后的幅度下角速度仍 < 45°/s
T1 = 10.0    # 左臂前抬（36.5°）+左肘弯曲（80°）再放下
T2 = 10.0    # 右臂外展（36.5°）+右肘弯曲（80°）再放下
T3 = 2.0     # 双臂轻摆（肘 15°，右肩轻微外展 8°）
TOTAL_S = T1 + T2 + T3

# 新增动作示范预设（不改变 default 22s 动作）
PRESET_DURATIONS = {
    "default": TOTAL_S,       # 22s 原动作
    "wave": 12.0,             # 右臂外展抬起 + 右肘挥手开合 + 放下
    "salute": 12.0,           # 左臂前抬 + 左肘节奏屈伸 + 放下
    "alternating": 16.0,      # 左臂 / 右臂交替起伏（2 轮）
    "both": 14.0,             # 双臂同步缓慢抬起 → 停 1.5s → 放下
    "showcase": 35.0,         # wave → salute → alternating → both 串烧
}
PRESETS = tuple(PRESET_DURATIONS.keys())

# 动作幅度（度）——都留在 mimic_config 角度限位内（肩 40°、左肘 140°、右肘 180°）
_PRESET_SHOULDER_DEG = 35.0
_PRESET_ELBOW_DEG = 80.0


# ---------------------------------------------------------------------------
# 模拟骨架几何
# ---------------------------------------------------------------------------

def _env(v: float) -> float:
    """0→1→0 的平滑包络（升余弦），v∈[0,1]。"""
    v = max(0.0, min(1.0, float(v)))
    return 0.5 * (1.0 - math.cos(2.0 * math.pi * v))


def _wave2(v: float) -> float:
    """0→1→0→1→0 的双波包（两周期升余弦），v∈[0,1]，起止为 0。"""
    v = max(0.0, min(1.0, float(v)))
    return 0.5 * (1.0 - math.cos(4.0 * math.pi * v))


def _rot(vx: float, vy: float, deg: float):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return vx * c - vy * s, vx * s + vy * c


def _arm_points(shoulder, l1: float, l2: float,
                abduction_deg: float, flex_deg: float):
    """按上臂外展角(有符号，相对向下竖直轴)与肘弯曲量生成肘、腕像素坐标。"""
    a = math.radians(abduction_deg)
    d0 = (math.sin(a), math.cos(a))
    elbow = (shoulder[0] + l1 * d0[0], shoulder[1] + l1 * d0[1])
    d1 = _rot(d0[0], d0[1], flex_deg)
    wrist = (elbow[0] + l2 * d1[0], elbow[1] + l2 * d1[1])
    return elbow, wrist


def sim_angles(t: float) -> Dict[str, float]:
    """t 时刻各人体角度（度）。幅度受 mimic_config 标定范围约束，边界留 ≥30–50 tick。"""
    a = {"flexion_L": 0.0, "abduction_R": 0.0, "elbow_L": 0.0, "elbow_R": 0.0}
    t = max(0.0, min(TOTAL_S, float(t)))
    if t < T1:
        e = _env(t / T1)
        a["flexion_L"] = -36.5 * e     # 侧视左肩前抬（负角 × sign=-1 → 13 号 +tick 向前；边界余量 ~40 tick）
        a["elbow_L"] = 80.0 * e        # 正面左肘弯曲 80°（tick 1981→2891）
    elif t < T1 + T2:
        v = (t - T1) / T2
        e = _env(v)
        a["abduction_R"] = -36.5 * e   # 右肩上臂外展（负值向外抬；边界余量 ~40 tick）
        a["elbow_R"] = 80.0 * e        # 正面右肘弯曲 80°（tick 2133→1223）
    else:
        w = (t - T1 - T2) / T3
        e = _env(w)
        a["elbow_L"] = 15.0 * e
        a["elbow_R"] = 15.0 * e
        a["abduction_R"] = -8.0 * e
    return a


# ---------------------------------------------------------------------------
# 动作示范预设（wave / salute / alternating / both / showcase）
# ---------------------------------------------------------------------------

def _zero_angles() -> Dict[str, float]:
    return {"flexion_L": 0.0, "abduction_R": 0.0, "elbow_L": 0.0, "elbow_R": 0.0}


def _smooth_ramp(u: float) -> float:
    """0→1 平滑阶跃（升余弦半波），u∈[0,1]，两端导数为 0。"""
    u = max(0.0, min(1.0, float(u)))
    return 0.5 * (1.0 - math.cos(math.pi * u))


def _shoulder_envelope(t: float, duration: float, ramp: float) -> float:
    """抬起到保持再到放下的包络：ramp 秒平滑升、保持、ramp 秒平滑降。"""
    t = max(0.0, min(float(duration), float(t)))
    if t <= 0.0 or t >= duration:
        return 0.0
    if t < ramp:
        return _smooth_ramp(t / ramp)
    if t < duration - ramp:
        return 1.0
    return _smooth_ramp((duration - t) / ramp)


def _shoulder_elbow_pattern(t: float, duration: float, ramp: float,
                            elbow_base: float, elbow_amp: float,
                            cycles: float):
    """肩部 0→1→0 包络 + 肘部（升起至 base → 保持期波浪 → 放下）。

    肘部在保持期按 cycles 个完整升余弦周期在 base↔base+2*amp 间摆动，
    边界导数均为 0，衔接平滑。
    """
    t = max(0.0, min(float(duration), float(t)))
    env = _shoulder_envelope(t, duration, ramp)
    hold = max(1e-9, duration - 2.0 * ramp)
    if t <= 0.0 or t >= duration:
        elbow = 0.0
    elif t < ramp:
        elbow = elbow_base * _smooth_ramp(t / ramp)
    elif t < duration - ramp:
        u = (t - ramp) / hold
        elbow = elbow_base + elbow_amp * (
            1.0 - math.cos(2.0 * math.pi * float(cycles) * u))
    else:
        elbow = elbow_base * _smooth_ramp((duration - t) / ramp)
    return env, elbow


def _angles_wave(t: float) -> Dict[str, float]:
    """12s：右臂外展抬起（6）+ 右肘挥手开合 2 个周期（8）+ 放下。"""
    a = _zero_angles()
    T = PRESET_DURATIONS["wave"]
    env, elbow = _shoulder_elbow_pattern(
        t, T, ramp=2.5, elbow_base=35.0, elbow_amp=20.0, cycles=2)
    a["abduction_R"] = -_PRESET_SHOULDER_DEG * env
    a["elbow_R"] = elbow
    return a


def _angles_salute(t: float) -> Dict[str, float]:
    """12s：左臂向前抬起（13）+ 左肘节奏屈伸 2 个周期（3）+ 放下。"""
    a = _zero_angles()
    T = PRESET_DURATIONS["salute"]
    env, elbow = _shoulder_elbow_pattern(
        t, T, ramp=2.5, elbow_base=40.0, elbow_amp=20.0, cycles=2)
    a["flexion_L"] = -_PRESET_SHOULDER_DEG * env
    a["elbow_L"] = elbow
    return a


def _angles_alternating(t: float) -> Dict[str, float]:
    """16s：2 轮，每轮 8s；前半左臂（前抬+屈肘），后半右臂（外展+屈肘）。"""
    a = _zero_angles()
    T = PRESET_DURATIONS["alternating"]
    t = max(0.0, min(float(T), float(t)))
    if t <= 0.0 or t >= T:
        return a
    cycle = 8.0
    phase = (t % cycle) / cycle          # 0..1
    if phase < 0.5:
        e_l = _env(phase / 0.5)
        e_r = 0.0
    else:
        e_l = 0.0
        e_r = _env((phase - 0.5) / 0.5)
    if e_l > 0.0:
        a["flexion_L"] = -32.0 * e_l
        a["elbow_L"] = 42.0 * e_l
    if e_r > 0.0:
        a["abduction_R"] = -32.0 * e_r
        a["elbow_R"] = 42.0 * e_r
    return a


def _angles_both(t: float) -> Dict[str, float]:
    """14s：双臂同步缓慢抬起 → 保持 1.5s → 缓慢放下。"""
    a = _zero_angles()
    T = PRESET_DURATIONS["both"]
    hold = 1.5
    ramp = (T - hold) / 2.0              # 6.25s
    t = max(0.0, min(float(T), float(t)))
    if t <= 0.0 or t >= T:
        return a
    if t < ramp:
        e = _smooth_ramp(t / ramp)
    elif t < ramp + hold:
        e = 1.0
    else:
        e = _smooth_ramp((T - t) / ramp)
    a["flexion_L"] = -_PRESET_SHOULDER_DEG * e
    a["elbow_L"] = _PRESET_ELBOW_DEG * e
    a["abduction_R"] = -_PRESET_SHOULDER_DEG * e
    a["elbow_R"] = _PRESET_ELBOW_DEG * e
    return a


def _showcase_wave(t: float) -> Dict[str, float]:
    """showcase 第 1 段（8.5s）：wave 压缩版。"""
    a = _zero_angles()
    T = 8.5
    env, elbow = _shoulder_elbow_pattern(
        t, T, ramp=2.0, elbow_base=35.0, elbow_amp=10.0, cycles=2)
    a["abduction_R"] = -_PRESET_SHOULDER_DEG * env
    a["elbow_R"] = elbow
    return a


def _showcase_salute(t: float) -> Dict[str, float]:
    """showcase 第 2 段（8.5s）：salute 压缩版。"""
    a = _zero_angles()
    T = 8.5
    env, elbow = _shoulder_elbow_pattern(
        t, T, ramp=2.0, elbow_base=35.0, elbow_amp=10.0, cycles=2)
    a["flexion_L"] = -_PRESET_SHOULDER_DEG * env
    a["elbow_L"] = elbow
    return a


def _showcase_alternating(t: float) -> Dict[str, float]:
    """showcase 第 3 段（10s）：左臂 5s 起伏后右臂 5s 起伏。"""
    a = _zero_angles()
    T = 10.0
    t = max(0.0, min(T, float(t)))
    if t <= 0.0 or t >= T:
        return a
    if t < 5.0:
        e = _env(t / 5.0)
        a["flexion_L"] = -33.0 * e
        a["elbow_L"] = 50.0 * e
    else:
        e = _env((t - 5.0) / 5.0)
        a["abduction_R"] = -33.0 * e
        a["elbow_R"] = 50.0 * e
    return a


def _showcase_both(t: float) -> Dict[str, float]:
    """showcase 第 4 段（8s）：双臂抬起 → 停 1.5s → 放下。"""
    a = _zero_angles()
    T = 8.0
    hold = 1.5
    ramp = (T - hold) / 2.0              # 3.25s
    t = max(0.0, min(T, float(t)))
    if t <= 0.0 or t >= T:
        return a
    if t < ramp:
        e = _smooth_ramp(t / ramp)
    elif t < ramp + hold:
        e = 1.0
    else:
        e = _smooth_ramp((T - t) / ramp)
    a["flexion_L"] = -33.0 * e
    a["elbow_L"] = 60.0 * e
    a["abduction_R"] = -33.0 * e
    a["elbow_R"] = 60.0 * e
    return a


def _angles_showcase(t: float) -> Dict[str, float]:
    """35s：wave(8.5s) → salute(8.5s) → alternating(10s) → both(8s) 平滑串烧。"""
    T = PRESET_DURATIONS["showcase"]
    t = max(0.0, min(float(T), float(t)))
    if t <= 0.0 or t >= T:
        return _zero_angles()
    if t < 8.5:
        return _showcase_wave(t)
    if t < 17.0:
        return _showcase_salute(t - 8.5)
    if t < 27.0:
        return _showcase_alternating(t - 17.0)
    return _showcase_both(t - 27.0)


_PRESET_FUNCS = {
    "default": sim_angles,
    "wave": _angles_wave,
    "salute": _angles_salute,
    "alternating": _angles_alternating,
    "both": _angles_both,
    "showcase": _angles_showcase,
}


def preset_duration(preset: str = "default") -> float:
    return float(PRESET_DURATIONS.get(preset, TOTAL_S))


def preset_angles(t: float, preset: str = "default") -> Dict[str, float]:
    """按预设名取 t 时刻人体角度（default 即原 22s sim_angles）。"""
    fn = _PRESET_FUNCS.get(preset)
    if fn is None:
        raise ValueError("unknown sim preset: {!r}".format(preset))
    return fn(t)


def _landmarks_to_pose_result(pts_px: Dict[int, tuple], w: int, h: int) -> dict:
    marks = []
    for i in range(17):
        x, y = pts_px.get(i, (w * 0.5, h * 0.5))
        marks.append((x / float(w), y / float(h), 0.0, 1.0))
    return {"landmarks": marks, "image_size": (w, h)}


def front_pose_result(angles: Dict[str, float]) -> dict:
    w, h = FRAME_SIZE
    pts = {
        0: (320, 64), 1: (306, 56), 2: (334, 56), 3: (290, 62), 4: (350, 62),
        5: (360, 140), 6: (280, 140),
        11: (352, 270), 12: (288, 270),
        13: (352, 360), 14: (288, 360),
        15: (352, 440), 16: (288, 440),
    }
    # 左臂（COCO 5/7/9）
    el_l, wr_l = _arm_points((360, 140), 70.0, 65.0, 0.0, angles["elbow_L"])
    pts[7], pts[9] = el_l, wr_l
    # 右臂（COCO 6/8/10）
    el_r, wr_r = _arm_points((280, 140), 70.0, 65.0,
                             angles["abduction_R"], angles["elbow_R"])
    pts[8], pts[10] = el_r, wr_r
    return _landmarks_to_pose_result(pts, w, h)


def side_pose_result(angles: Dict[str, float]) -> dict:
    """侧视合成骨架：只关心左臂（COCO 5/7/9）的上臂前/后抬角。"""
    w, h = FRAME_SIZE
    pts = {
        0: (380, 64), 1: (372, 56), 2: (388, 56), 3: (366, 62), 4: (394, 62),
        5: (320, 150), 6: (340, 150),
        11: (320, 270), 12: (340, 270),
        13: (320, 360), 14: (340, 360),
        15: (320, 440), 16: (340, 440),
    }
    el_l, wr_l = _arm_points((320, 150), 60.0, 60.0, angles["flexion_L"], 0.0)
    pts[7], pts[9] = el_l, wr_l
    el_r, wr_r = _arm_points((340, 150), 60.0, 60.0, 0.0, 0.0)
    pts[8], pts[10] = el_r, wr_r
    return _landmarks_to_pose_result(pts, w, h)


def _trim_side_measures(measures: dict, size, ts: float) -> dict:
    arms = {}
    for side in ("L", "R"):
        arm = measures["arms"][side]
        arms[side] = {
            "abduction_signed": arm.get("abduction_signed"),
            "elbow_flex": arm.get("elbow_flex"),
            "valid_arm": bool(arm.get("valid_arm")),
            "valid_elbow": bool(arm.get("valid_elbow")),
            "reason_arm": arm.get("reason_arm"),
            "reason_elbow": arm.get("reason_elbow"),
        }
    return {
        "ts": ts,
        "online": bool(measures["online"]),
        "reason": measures["reason"],
        "frame_size": list(measures["frame_size"] or size),
        "arms": arms,
    }


# ---------------------------------------------------------------------------
# 严格安全层（配置 ∩ 硬规则 6°/45°）
# ---------------------------------------------------------------------------

def build_strict_safety(cfg: dict) -> SafetyGovernor:
    g = cfg["global"]
    gov = SafetyGovernor(
        whitelist=g["whitelist"],
        min_tick=g["tick_min"],
        max_tick=g["tick_max"],
        default_max_step_deg=min(float(g["max_step_deg"]), HARD_MAX_STEP_DEG),
        default_max_speed_deg_s=min(float(g["max_speed_deg_s"]), HARD_MAX_SPEED_DEG_S),
        watchdog_s=float(g["watchdog_s"]),
        max_consecutive_errors=int(g["max_consecutive_errors"]),
    )
    for joint in cfg["joints"]:
        step = joint.get("max_step_deg")
        speed = joint.get("max_speed_deg_s")
        step = float(g["max_step_deg"]) if step is None else float(step)
        speed = float(g["max_speed_deg_s"]) if speed is None else float(speed)
        gov.configure_joint(int(joint["servo_id"]),
                            min(step, HARD_MAX_STEP_DEG),
                            min(speed, HARD_MAX_SPEED_DEG_S))
    return gov


def enabled_servo_ids(cfg: dict) -> List[int]:
    return sorted(int(j["servo_id"]) for j in cfg["joints"] if j["enabled"])


# ---------------------------------------------------------------------------
# 传输层：dry-run 不碰网络；live 用 StreamLink
# ---------------------------------------------------------------------------

class DryRunResult:
    def __init__(self, sent: Dict[int, int], elapsed_s: float):
        self.ok = True
        self.sent = dict(sent)
        self.failed = {}
        self.error = None
        self.elapsed_s = elapsed_s


class DryRunTransport:
    """只做与 StreamLink 相同的 JSON 序列化/请求构造，不发任何字节。"""

    def __init__(self) -> None:
        self.sent_frames = 0

    def send_targets(self, targets: Dict[int, int]):
        t0 = time.perf_counter()
        payload = {"id": 0, "cmd": "write",
                   "targets": {str(int(k)): int(v) for k, v in targets.items()}}
        _ = json.dumps(payload, ensure_ascii=False)
        elapsed = time.perf_counter() - t0
        self.sent_frames += 1
        return DryRunResult(targets, elapsed)


def live_preflight_and_enable(args, cfg, safety: SafetyGovernor):
    ids = enabled_servo_ids(cfg)
    non_wl = [i for i in ids if i not in ALLOWED_SERVO_IDS]
    if non_wl:
        raise RuntimeError("配置启用关节不在硬编码白名单：{}".format(non_wl))
    link = StreamLink(args.host, args.port, args.timeout,
                      udp_port=getattr(args, "udp_port", 19101))
    st = link.status()
    if not st.get("connected"):
        raise RuntimeError("流式服务串口未连接：{}".format(st))
    srv_wl = set(int(x) for x in st.get("whitelist") or [])
    if not set(ids).issubset(srv_wl):
        raise RuntimeError("服务端白名单 {} 未覆盖启用关节 {}".format(sorted(srv_wl), ids))
    rp = link.read_positions(ids)
    if not rp.get("ok"):
        raise RuntimeError("启动回读失败：{}".format(rp.get("errors")))
    positions = {}
    for sid in ids:
        if sid not in rp["positions"]:
            raise RuntimeError("启动回读缺 #{}".format(sid))
        tick = int(rp["positions"][sid])
        if not (50 <= tick <= 3600):
            raise RuntimeError("#{} 当前位置 {} 超出软限位 [50,3600]".format(sid, tick))
        positions[sid] = tick
    safety.seed_current(positions, now=time.perf_counter())
    en = link.enable(ids, True)
    if not en.get("ok"):
        raise RuntimeError("使能失败（服务端已中止，无默认写入）：{}".format(en))
    return link, positions


def park_to_start(link, safety: SafetyGovernor,
                  start_positions: Dict[int, int],
                  hz: float = 25.0, timeout_s: float = 20.0) -> dict:
    """退出前按安全层限速平滑回到起始位并保持（不自动失能）。"""
    targets = {int(k): int(v) for k, v in start_positions.items()}
    period = 1.0 / max(1.0, float(hz))
    t0 = time.perf_counter()
    deadline = t0 + float(timeout_s)
    sent_frames = 0
    ok = True
    reached = False
    last_err = None
    while time.perf_counter() < deadline:
        now = time.perf_counter()
        sres = safety.update(targets, now, data_valid=True)
        if sres.tripped:
            ok = False
            last_err = "safety_tripped"
            break
        if sres.targets:
            res = link.send_targets(sres.targets)
            safety.notify_result(res.ok)
            sent_frames += 1
            if not res.ok:
                ok = False
                last_err = res.error or "park_send_failed"
                break
            if all(abs(int(sres.targets.get(sid, -10**9)) - tick) <= 1
                   for sid, tick in targets.items()):
                reached = True
                break
        dt = time.perf_counter() - now
        if dt < period:
            time.sleep(period - dt)
    return {
        "ok": bool(ok and reached),
        "reached": bool(reached),
        "frames": sent_frames,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "error": last_err,
    }


# ---------------------------------------------------------------------------
# 统计工具
# ---------------------------------------------------------------------------

def _pct(sorted_vals: List[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    idx = max(0, min(len(sorted_vals) - 1,
                     int(round(p * (len(sorted_vals) - 1)))))
    return sorted_vals[idx]


def _stats_ms(values_s: List[float]) -> dict:
    if not values_s:
        return {"min_ms": None, "avg_ms": None, "p95_ms": None, "max_ms": None}
    ms = sorted(v * 1000.0 for v in values_s)
    return {
        "min_ms": round(ms[0], 3),
        "avg_ms": round(sum(ms) / len(ms), 3),
        "p95_ms": round(_pct(ms, 0.95), 3),
        "max_ms": round(ms[-1], 3),
    }


def _range_dict(ranges: Dict[int, List[int]]) -> dict:
    out = {}
    for sid, (lo, hi) in sorted(ranges.items()):
        out[str(sid)] = {"min": int(lo), "max": int(hi), "span": int(hi - lo)}
    return out


def simulate_local_interpolation(history, ids, loop_hz: float = 50.0,
                                 smooth_ms: float = 70.0,
                                 duration_s: Optional[float] = None) -> Optional[dict]:
    """离线仿真控制盒本地平滑循环：输入 PC 25Hz 目标序列，输出 50Hz 插值统计。

    history: [(t_s, {sid: tick})]，按实际发送时间戳（sim 时间）记录。
    返回最大步进/角速度、是否超限、本地限幅命中次数、相对 25Hz 目标线性轨迹
    的最佳对齐滞后时间（ms）与跟踪误差。
    """
    if not history:
        return None
    hist = sorted((float(t), {int(k): float(v) for k, v in tg.items()})
                  for t, tg in history)
    first = {sid: hist[0][1][sid] for sid in ids if sid in hist[0][1]}
    if not first:
        return None
    ch = SmoothedChannel(settle_ms=smooth_ms,
                         max_step_deg=HARD_MAX_STEP_DEG,
                         max_speed_deg_s=HARD_MAX_SPEED_DEG_S)
    ch.reset(first)
    dt = 1.0 / max(1.0, float(loop_hz))
    dur = TOTAL_S if duration_s is None else float(duration_s)
    n_out = int(round(dur * loop_hz)) + 1
    out_times: List[float] = []
    out_vals: Dict[int, List[int]] = {sid: [] for sid in ch.y}
    prev: Dict[int, int] = {}
    max_step = {sid: 0 for sid in ch.y}
    max_speed = {sid: 0.0 for sid in ch.y}
    limit_hits = {sid: 0 for sid in ch.y}
    max_zoh_err = {sid: 0.0 for sid in ch.y}
    out_ranges: Dict[int, List[int]] = {}
    clamp_hits = 0
    last_target = {sid: first[sid] for sid in ch.y}
    idx = 0
    for k in range(n_out):
        t = k * dt
        while idx + 1 < len(hist) and hist[idx + 1][0] <= t + 1e-9:
            idx += 1
        tgt = {sid: hist[idx][1].get(sid, last_target[sid]) for sid in ch.y}
        last_target.update(tgt)
        out, info = ch.step(tgt, dt)
        out_times.append(t)
        for sid in ch.y:
            val = int(out[sid])
            out_vals[sid].append(val)
            r = out_ranges.setdefault(sid, [val, val])
            r[0] = min(r[0], val)
            r[1] = max(r[1], val)
            if sid in prev:
                step = abs(val - prev[sid])
                max_step[sid] = max(max_step[sid], step)
                max_speed[sid] = max(max_speed[sid],
                                     step * DEG_PER_TICK / dt)
            prev[sid] = val
            max_zoh_err[sid] = max(
                max_zoh_err[sid], abs(val - tgt[sid]) * DEG_PER_TICK)
        for sid, lim in info["rate_limited"].items():
            if lim:
                limit_hits[sid] += 1
        clamp_hits += sum(1 for v in info["clamped"].values() if v)

    # 与 25Hz 目标线性插值轨迹做最佳时间对齐，估计平滑带来的滞后
    in_times = [h[0] for h in hist]
    in_vals = {sid: [h[1].get(sid, first.get(sid, 0.0)) for h in hist]
               for sid in ch.y}

    def _interp(sid, t):
        arr = in_vals[sid]
        if t <= in_times[0]:
            return arr[0]
        if t >= in_times[-1]:
            return arr[-1]
        j = bisect.bisect_right(in_times, t) - 1
        if j >= len(in_times) - 1:
            return arr[-1]
        t0, t1 = in_times[j], in_times[j + 1]
        if t1 <= t0:
            return arr[j]
        a = (t - t0) / (t1 - t0)
        return arr[j] + (arr[j + 1] - arr[j]) * a

    best_shift = 0.0
    best_rmse = None
    for m in range(0, 101):
        shift = m * 0.002   # 0..200ms
        se = 0.0
        cnt = 0
        for ti, t in enumerate(out_times):
            t_ref = t - shift
            if t_ref < 0:
                continue
            for sid in ch.y:
                diff = (out_vals[sid][ti] - _interp(sid, t_ref)) * DEG_PER_TICK
                se += diff * diff
                cnt += 1
        if cnt == 0:
            continue
        rmse = math.sqrt(se / cnt)
        if best_rmse is None or rmse < best_rmse:
            best_rmse = rmse
            best_shift = shift

    max_step_out = {str(k): int(v) for k, v in sorted(max_step.items())}
    max_speed_out = {str(k): round(v, 2) for k, v in sorted(max_speed.items())}
    return {
        "loop_hz": float(loop_hz),
        "smooth_settle_ms": float(smooth_ms),
        "samples": len(out_times),
        "out_range": _range_dict({k: [v[0], v[1]] for k, v in out_ranges.items()}),
        "max_step_tick": max_step_out,
        "max_step_deg": {str(k): round(v * DEG_PER_TICK, 2)
                         for k, v in sorted(max_step.items())},
        "max_speed_deg_s": max_speed_out,
        "limit_hits": {str(k): int(v) for k, v in sorted(limit_hits.items())},
        "clamp_hits": int(clamp_hits),
        "step_within_limit": all(
            v * DEG_PER_TICK <= HARD_MAX_STEP_DEG + 1e-9 for v in max_step.values()),
        "speed_within_limit": all(
            v <= HARD_MAX_SPEED_DEG_S + 1e-9 for v in max_speed.values()),
        "max_tracking_error_deg_zoh": {
            str(k): round(v, 2) for k, v in sorted(max_zoh_err.items())},
        "lag_ms": round(best_shift * 1000.0, 1),
        "lag_rmse_deg": (None if best_rmse is None else round(best_rmse, 3)),
    }


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def run(args) -> int:
    cfg_path = Path(args.config)
    if not cfg_path.is_absolute():
        cfg_path = ROOT / cfg_path
    cfg = load_config(str(cfg_path))
    cfg = json.loads(json.dumps(cfg))   # 深拷贝，避免改到缓存
    # 不修改配置文件；运行时只强制更紧的限速（由 build_strict_safety 实现）
    mapper = MimicMapper(cfg)
    safety = build_strict_safety(cfg)
    g = cfg["global"]
    side_measurement = HumanMeasurement(
        visibility_min=g["visibility_min"],
        edge_margin=g["edge_margin"],
        min_segment_ratio=g["min_segment_ratio"],
    )
    ids = enabled_servo_ids(cfg)
    preset = str(getattr(args, "sim_preset", "default") or "default")
    if preset not in PRESET_DURATIONS:
        raise ValueError("unknown sim preset: {!r}".format(preset))
    sim_total = preset_duration(preset)

    hz = max(1.0, float(args.hz))
    period = 1.0 / hz
    n_frames = int(round(sim_total * hz)) + 1

    live = bool(args.live)
    transport = None
    link = None
    start_positions: Dict[int, int] = {}
    enable_done = False
    live_error = None

    if live:
        if os.environ.get("SIM_MIMIC_ALLOW_LIVE") == "0":
            print("SIM_MIMIC_ALLOW_LIVE=0，拒绝 --live")
            return 2
        link = StreamLink(args.host, args.port, args.timeout)
        try:
            link, start_positions = live_preflight_and_enable(args, cfg, safety)
            enable_done = True
        except Exception as exc:
            print("[sim] LIVE 前置失败，未下发：{}".format(exc), file=sys.stderr)
            try:
                link.close()
            except Exception:
                pass
            return 1
        transport = link
        print("[sim] LIVE 直连 {}:{} (UDP {}) 已使能 {}；起始位置={}".format(
            args.host, args.port, getattr(args, "udp_port", 19101), ids,
            {str(k): v for k, v in sorted(start_positions.items())}))
    else:
        transport = DryRunTransport()
        print("[sim] DRY-RUN（不发真机、不建连接）；preset={} {} 帧 @ {:g}Hz，共 {:.1f}s".format(
            preset, n_frames, hz, sim_total))

    # 统计容器
    stage = {"gen": [], "adapter": [], "mapper": [], "safety": [],
             "stream": [], "frame_total": []}
    mapper_ranges: Dict[int, List[int]] = {}
    sent_ranges: Dict[int, List[int]] = {}
    last_sent_tick: Dict[int, int] = {}
    last_sent_ts: Dict[int, float] = {}
    last_desired_tick: Dict[int, int] = {}
    last_desired_ts: Dict[int, float] = {}
    max_step_tick = {sid: 0 for sid in ids}
    max_speed_deg_s = {sid: 0.0 for sid in ids}
    max_desired_step_tick = {sid: 0 for sid in ids}
    max_desired_speed_deg_s = {sid: 0.0 for sid in ids}
    rate_limited_counts = {sid: 0 for sid in ids}
    clamped_counts = {sid: 0 for sid in ids}
    invalid_reasons: Dict[str, int] = {}
    filtered_servos = set()
    send_frames = 0
    send_failures = 0
    sent_history = []   # [(sim_t, {sid: tick})] 供控制盒插值器离线仿真
    first_send_ts = None
    last_send_ts = None
    interrupted = False
    aborted_live = False
    loop_t0 = time.perf_counter()
    log_every = max(1, int(round(hz * max(0.0, float(args.log_interval)))))

    last_sres = None
    try:
        for i in range(n_frames):
            sim_t = i * period
            target_wall = loop_t0 + sim_t
            # 按固定节奏对齐（等待到本帧时刻）：长等待用 sleep，最后 1ms 忙等，
            # 避免 Windows 定时器抖动放大 One Euro/限速的瞬时步进统计。
            if sim_t > 0:
                wait = target_wall - time.perf_counter()
                if wait > 0.002:
                    time.sleep(wait - 0.001)
                while time.perf_counter() < target_wall:
                    pass
            frame_clock = time.perf_counter()
            frame_t0 = frame_clock

            # 1) 合成骨架
            t_start = time.perf_counter()
            angles = preset_angles(sim_t, preset)
            front_pose = front_pose_result(angles)
            side_pose = side_pose_result(angles)
            stage["gen"].append(time.perf_counter() - t_start)

            # 2) human_adapter + 侧视测量
            t_start = time.perf_counter()
            human_schema = human_adapter(front_pose)
            side_schema = human_adapter(side_pose)
            now_m = frame_clock
            side_measures = side_measurement.update(side_schema, FRAME_SIZE)
            side_payload = _trim_side_measures(side_measures, FRAME_SIZE, now_m)
            stage["adapter"].append(time.perf_counter() - t_start)

            # 3) mapper
            now = frame_clock
            t_start = time.perf_counter()
            mapping = mapper.update(human_schema, FRAME_SIZE, now=now,
                                    side_measures=side_payload)
            stage["mapper"].append(time.perf_counter() - t_start)

            # 记录 mapper 期望值范围/步进/速度 + 无效原因
            for sid in ids:
                detail = mapping["details"][sid]
                reason = detail.get("reason")
                if reason:
                    invalid_reasons[reason] = invalid_reasons.get(reason, 0) + 1
                    continue
                tick = int(detail["tick"])
                r = mapper_ranges.setdefault(sid, [tick, tick])
                r[0] = min(r[0], tick)
                r[1] = max(r[1], tick)
                prev = last_desired_tick.get(sid)
                prev_ts = last_desired_ts.get(sid)
                if prev is not None and prev_ts is not None:
                    dt_d = max(1e-6, now - prev_ts)
                    step_d = abs(tick - prev)
                    max_desired_step_tick[sid] = max(max_desired_step_tick[sid], step_d)
                    max_desired_speed_deg_s[sid] = max(
                        max_desired_speed_deg_s[sid], step_d * DEG_PER_TICK / dt_d)
                last_desired_tick[sid] = tick
                last_desired_ts[sid] = now

            # 4) safety
            t_start = time.perf_counter()
            sres = safety.update(mapping["targets"], now, data_valid=True)
            stage["safety"].append(time.perf_counter() - t_start)
            last_sres = sres
            for sid, val in sres.targets.items():
                r = sent_ranges.setdefault(int(sid), [int(val), int(val)])
                r[0] = min(r[0], int(val))
                r[1] = max(r[1], int(val))
                if sres.rate_limited.get(int(sid)):
                    rate_limited_counts[int(sid)] = rate_limited_counts.get(int(sid), 0) + 1
                if sres.clamped.get(int(sid)):
                    clamped_counts[int(sid)] = clamped_counts.get(int(sid), 0) + 1
            for sid in sres.filtered:
                filtered_servos.add(int(sid))

            # 5) 流式下发
            send_elapsed = 0.0
            if not sres.tripped and not sres.holding and sres.targets:
                t_send0 = time.perf_counter()
                res = transport.send_targets(dict(sres.targets))
                safety.notify_result(bool(res.ok))
                send_elapsed = time.perf_counter() - t_send0
                if res.ok:
                    send_frames += 1
                    sent_history.append(
                        (sim_t, {int(k): int(v) for k, v in res.sent.items()}))
                    if first_send_ts is None:
                        first_send_ts = t_send0
                    last_send_ts = t_send0
                    for sid, tick in res.sent.items():
                        sid = int(sid)
                        tick = int(tick)
                        prev = last_sent_tick.get(sid)
                        prev_ts = last_sent_ts.get(sid)
                        if prev is not None and prev_ts is not None:
                            dt = max(1e-6, t_send0 - prev_ts)
                            step = abs(tick - prev)
                            max_step_tick[sid] = max(max_step_tick[sid], step)
                            max_speed_deg_s[sid] = max(
                                max_speed_deg_s[sid], step * DEG_PER_TICK / dt)
                        last_sent_tick[sid] = tick
                        last_sent_ts[sid] = t_send0
                else:
                    send_failures += 1
                    if live:
                        aborted_live = True
            stage["stream"].append(send_elapsed)
            stage["frame_total"].append(time.perf_counter() - frame_t0)

            if i % log_every == 0 or i == n_frames - 1:
                tick_show = {str(sid): sres.targets.get(sid) for sid in ids}
                print("[sim] t={:5.2f}s ang={} mapper={} sent={} rate_lim={} send={:.2f}ms".format(
                    sim_t,
                    {k: round(v, 1) for k, v in angles.items()},
                    {str(sid): mapping["targets"].get(sid) for sid in ids},
                    tick_show,
                    {str(s): sres.rate_limited.get(s) for s in ids},
                    send_elapsed * 1000.0), flush=True)

            if sres.tripped:
                print("[sim] safety TRIPPED: {}".format(safety.trip_reason),
                      file=sys.stderr)
                break
            if aborted_live:
                print("[sim] LIVE 下发失败，停止序列：{}".format(
                    getattr(res, "error", "send_failed")), file=sys.stderr)
                break
    except KeyboardInterrupt:
        interrupted = True
        print("\n[sim] 收到 Ctrl-C，准备退出", file=sys.stderr)

    total_elapsed = time.perf_counter() - loop_t0
    park_result = None
    shutdown_result = None

    # ---- LIVE 退出：TCP park 由控制盒本地按限速平滑回起始位保持（不失能）----
    server_status = None
    udp_client_stats = None
    if live and link is not None:
        can_park = enable_done and not safety.tripped and not aborted_live
        if can_park and start_positions:
            print("[sim] TCP park 回起始位（控制盒本地限速 6°/帧、45°/s；不失能）...",
                  flush=True)
            try:
                park_result = link.park(start_positions, timeout_s=30.0)
            except Exception as exc:
                park_result = {"ok": False, "error": str(exc)}
            print("[sim] 回位结果：{}".format(json.dumps(park_result, ensure_ascii=False)),
                  flush=True)
        try:
            server_status = link.status()
        except Exception as exc:
            server_status = {"ok": False, "error": str(exc)}
        udp_client_stats = {
            "sent": int(getattr(link, "udp_sent", 0)),
            "bytes": int(getattr(link, "udp_bytes", 0)),
            "errors": int(getattr(link, "udp_errors", 0)),
            "last_error": getattr(link, "last_udp_error", None),
        }
        try:
            shutdown_result = link.shutdown_server()
        except Exception as exc:
            shutdown_result = {"ok": False, "error": str(exc)}
        try:
            link.close()
        except Exception:
            pass

    # ---- 汇总 ----
    active_elapsed = (last_send_ts - first_send_ts) if (first_send_ts and last_send_ts) else 0.0
    interp_sim = simulate_local_interpolation(
        sent_history, ids, loop_hz=getattr(args, "loop_hz", 50.0),
        smooth_ms=getattr(args, "smooth_ms", 70.0), duration_s=sim_total)
    summary = {
        "mode": "live" if live else "dry-run",
        "sim_preset": preset,
        "preset_duration_s": sim_total,
        "network": {"host": getattr(args, "host", "127.0.0.1"),
                    "tcp_port": getattr(args, "port", 19100),
                    "udp_port": getattr(args, "udp_port", 19101)},
        "local_interpolation_sim": interp_sim,
        "udp_client_stats": udp_client_stats,
        "server_status": server_status,
        "interrupted": interrupted,
        "config": str(cfg_path),
        "servo_ids": ids,
        "whitelist": sorted(ALLOWED_SERVO_IDS),
        "hz_target": hz,
        "frames_planned": n_frames,
        "frames_run": len(stage["gen"]),
        "send_frames": send_frames,
        "send_failures": send_failures,
        "elapsed_s": round(total_elapsed, 3),
        "output_hz_active": round(send_frames / active_elapsed, 2) if active_elapsed > 0 else 0.0,
        "loop_hz_avg": round(len(stage["gen"]) / total_elapsed, 2) if total_elapsed > 0 else 0.0,
        "stage_ms": {k: _stats_ms(v) for k, v in stage.items()},
        "mapper_target_range": _range_dict(mapper_ranges),
        "sent_target_range": _range_dict(sent_ranges),
        "max_step_tick": {str(k): v for k, v in sorted(max_step_tick.items())},
        "max_step_deg": {str(k): round(v * DEG_PER_TICK, 2)
                         for k, v in sorted(max_step_tick.items())},
        "max_speed_deg_s": {str(k): round(v, 2)
                            for k, v in sorted(max_speed_deg_s.items())},
        "max_desired_step_deg": {str(k): round(v * DEG_PER_TICK, 2)
                                 for k, v in sorted(max_desired_step_tick.items())},
        "max_desired_speed_deg_s": {str(k): round(v, 2)
                                    for k, v in sorted(max_desired_speed_deg_s.items())},
        "rate_limited_counts": {str(k): v for k, v in sorted(rate_limited_counts.items())},
        "clamped_counts": {str(k): v for k, v in sorted(clamped_counts.items())},
        "filtered_servos": sorted(filtered_servos),
        "invalid_reasons": invalid_reasons,
        "safety_tripped": bool(safety.tripped),
        "safety_trip_reason": safety.trip_reason,
        "safety_consecutive_errors": safety.consecutive_errors,
        "live_enabled": bool(enable_done),
        "start_positions": {str(k): v for k, v in sorted(start_positions.items())},
        "park_result": park_result,
        "shutdown_result": shutdown_result,
        "limits": {"max_step_deg": HARD_MAX_STEP_DEG,
                   "max_speed_deg_s": HARD_MAX_SPEED_DEG_S,
                   "tick_min": int(g["tick_min"]), "tick_max": int(g["tick_max"])},
    }
    print("===== SUMMARY =====")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if args.json_out:
        Path(args.json_out).write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0 if (not safety.tripped and send_failures == 0) else 1


def selftest() -> int:
    """快速离线自检：几何/映射/范围（不等待 15s、不碰网络），覆盖全部预设。"""
    cfg = load_config(str(ROOT / "mimic_config.json"))
    cfg = json.loads(json.dumps(cfg))
    safety = build_strict_safety(cfg)
    g = cfg["global"]
    side_meas = HumanMeasurement(
        visibility_min=g["visibility_min"], edge_margin=g["edge_margin"],
        min_segment_ratio=g["min_segment_ratio"])
    ids = enabled_servo_ids(cfg)
    all_worst = {}
    for preset in PRESETS:
        # 起止必须回到全 0（直立/肘伸直）
        for t_end in (0.0, preset_duration(preset)):
            assert all(abs(v) < 1e-9 for v in preset_angles(t_end, preset).values()), \
                (preset, t_end, preset_angles(t_end, preset))
        mapper = MimicMapper(cfg)
        dur = preset_duration(preset)
        worst = {}
        for k in range(0, 401):
            t = dur * k / 400.0
            angles = preset_angles(t, preset)
            front = front_pose_result(angles)
            side = side_pose_result(angles)
            # 所有点必须在画面内
            for pose in (front, side):
                for x, y, _z, v in pose["landmarks"]:
                    assert 0.02 < x < 0.98 and 0.02 < y < 0.98, (preset, t, x, y)
                    assert v >= 0.3
            hs = human_adapter(front)
            ss = human_adapter(side)
            now = 1000.0 + t
            sm = _trim_side_measures(side_meas.update(ss, FRAME_SIZE),
                                     FRAME_SIZE, now)
            m = mapper.update(hs, FRAME_SIZE, now=now, side_measures=sm)
            for sid in ids:
                d = m["details"][sid]
                assert d["reason"] is None, (preset, t, sid, d["reason"])
                tick = int(d["tick"])
                assert int(g["tick_min"]) <= tick <= int(g["tick_max"]), \
                    (preset, t, sid, tick)
                lo, hi = worst.get(sid, (tick, tick))
                worst[sid] = (min(lo, tick), max(hi, tick))
        all_worst[preset] = {str(k): list(v) for k, v in sorted(worst.items())}
    print("sim_pose_mimic selftest OK; mapper tick ranges: {}".format(all_worst))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true",
                    help="真正下发到机器人（默认 dry-run，不建连接、不下发）")
    ap.add_argument("--host", default="127.0.0.1",
                    help="控制盒局域网 IP（纯无线直连）")
    ap.add_argument("--port", type=int, default=19100, help="TCP 控制端口")
    ap.add_argument("--udp-port", type=int, default=19101,
                    help="UDP 目标推流端口")
    ap.add_argument("--loop-hz", type=float, default=50.0,
                    help="离线仿真的控制盒本地循环频率（需与服务端一致）")
    ap.add_argument("--smooth-ms", type=float, default=70.0,
                    help="控制盒临界阻尼平滑 95%% 阶跃响应时间（ms，需与服务端一致）；"
                         "0 = 关闭本地插值直接透传（仍保留本地限幅）")
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--config", default="mimic_config.json")
    ap.add_argument("--sim-preset", choices=PRESETS, default="default",
                    help="动作示范预设：default(22s 原动作)/wave/salute/"
                         "alternating/both/showcase")
    ap.add_argument("--hz", type=float, default=25.0)
    ap.add_argument("--log-interval", type=float, default=1.0,
                    help="控制台打印间隔（秒）；0=每帧")
    ap.add_argument("--json-out", default=None)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
