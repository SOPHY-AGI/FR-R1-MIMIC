#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""本地 3D 模型逐关节核对服务（阶段 2 纯预览 / 阶段 3 --live 真机同步点动）。

默认（不加 --live）：纯 3D 预览，不连接/不触碰真机；/api/preview 放行
已测上身 10 个舵机 {3,6,8,11,12,13,14,15,16,17}（严禁 #1 与下肢 #19-30）。
加 --live --host <机器人IP> 后，页面出现「真机联动」区；只有你在页面里
显式点「准备真机」才会连接直连服务并使能白名单 {3,6,8,13}；每次 ±tick
都要浏览器弹窗确认；服务端默认只听 127.0.0.1。

安全约束（--live）：
  * 白名单严格 {3, 6, 8, 13}，头部不驱动；
  * 单次点动 |Δtick| <= 100（服务端硬上限 120）；双端 clamp [50,3600]；
  * PC 端 SafetyGovernor 强制 6°/帧、45°/s、看门狗 0.5s、连续 3 次失败熔断；
  * 控制盒端 stream_server 本地 50Hz 平滑 + 同样的 clamp/步进/速度限幅；
  * 使能：服务端 READ(含重试)→goal=当前位→torque=1，任一路 READ 失败整单中止；
  * 结束/释放：TCP park 回起始位（保持扭矩，不失能）→ shutdown 关闭串口 fd
    → 通过 adb 删除控制盒 /tmp 临时文件。

用法：
    python scripts/model_check_server.py --port 8765 --open        # 纯 3D
    python scripts/model_check_server.py --port 8765 --live \
        --host <robot-ip> --adb "<adb>" --adb-serial <robot-ip>:5555 --open
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT), str(ROOT / "bridge")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

PAGE = ROOT / "tools" / "model_check" / "index.html"
MAPPING = ROOT / "model_mapping.json"
GLB_DEFAULT = ROOT / "model" / "web" / "robot_check.glb"

ARM_WHITELIST = (3, 6, 8, 13)
# 非 --live 纯 3D 预览白名单：已测上身 10 路（严禁 #1 与下肢 #19-30）；
# --live 真机路径仍严格使用 ARM_WHITELIST={3,6,8,13}。
from safety import PREVIEW_ALLOWED_SERVO_IDS as _PREVIEW_IDS  # noqa: E402
PREVIEW_WHITELIST = tuple(sorted(_PREVIEW_IDS))
HEAD_WHITELIST = (1, 2, 11)
ALL_INSTALLED_IDS = frozenset({
    1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17,
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30,
})
WHITELIST = ARM_WHITELIST        # 默认分组（手臂）
GROUP_WHITELISTS = {"arm": ARM_WHITELIST, "head": HEAD_WHITELIST}
MIN_TICK = 50
MAX_TICK = 3600
HARD_MAX_DELTA = {"arm": 120, "head": 80, "custom": 80}
DEFAULT_MAX_DELTA = {"arm": 100, "head": 80, "custom": 80}
MAX_STEP_DEG = 6.0
MAX_SPEED_DEG_S = 45.0
WATCHDOG_S = 0.5
MAX_CONSECUTIVE_ERRORS = 3

REMOTE_TMP_FILES = (
    "/tmp/figurobot_stream_server.py",
    "/tmp/smoother.py",
    "/tmp/figurobot_stream_server.log",
)

# ---- 实时模仿预览流（main_mimic_demo.py --preview-3d 推送，纯内存，不碰真机） ----
PREVIEW_STALE_S = 1.5
PREVIEW_LOCK = threading.Lock()
# 纯 3D 预览虚拟关节白名单（非 --live 专用，与真机舵机完全隔离）
VIRTUAL_JOINTS_WHITELIST = frozenset({"C04_左肩R"})
VIRTUAL_JOINT_DEG_MIN = -20.0
VIRTUAL_JOINT_DEG_MAX = 160.0
PREVIEW_STATE = {
    "seq": 0,
    "ts": None,
    "targets": {},
    "virtual_joints": {},
    "live": False,
    "mode": None,
    "source": None,
    "holding": False,
    "tripped": False,
    "client_seq": None,
}


def _preview_update(body: dict, whitelist=None, live: bool = False):
    """校验并覆盖保存最新一帧预览目标；返回 (seq, error)。

    whitelist=None 时默认按纯 3D 预览白名单（已测上身 10 路）；
    --live 时由 Handler 传入 ARM_WHITELIST({3,6,8,13})。
    非 --live 可选接收 "virtual_joints"（白名单 {"C04_左肩R"}，
    数值 clamp [-20,160]°）；--live 下直接忽略该字段。
    """
    allowed = PREVIEW_WHITELIST if whitelist is None else tuple(whitelist)
    if not isinstance(body, dict):
        return None, "body_must_be_object"
    raw = body.get("targets")
    if not isinstance(raw, dict) or not raw:
        return None, "targets_required"
    targets = {}
    for k, v in raw.items():
        if isinstance(k, bool):
            return None, "bad_servo_id"
        try:
            sid = int(k)
        except (TypeError, ValueError):
            return None, "bad_servo_id"
        if sid not in allowed:
            return None, "id_{}_not_whitelisted".format(sid)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None, "bad_tick"
        fv = float(v)
        if not math.isfinite(fv):
            return None, "bad_tick"
        targets[str(sid)] = int(round(_clamp(fv, MIN_TICK, MAX_TICK)))

    virtual_joints = {}
    if not live:
        raw_vj = body.get("virtual_joints")
        if raw_vj is not None:
            if not isinstance(raw_vj, dict):
                return None, "virtual_joints_must_be_object"
            for name, deg in raw_vj.items():
                if not isinstance(name, str) \
                        or name not in VIRTUAL_JOINTS_WHITELIST:
                    return None, "virtual_joint_{}_not_whitelisted".format(name)
                if isinstance(deg, bool) or not isinstance(deg, (int, float)):
                    return None, "bad_virtual_deg"
                fdeg = float(deg)
                if not math.isfinite(fdeg):
                    return None, "bad_virtual_deg"
                virtual_joints[name] = float(_clamp(
                    fdeg, VIRTUAL_JOINT_DEG_MIN, VIRTUAL_JOINT_DEG_MAX))

    with PREVIEW_LOCK:
        PREVIEW_STATE["seq"] += 1
        seq = PREVIEW_STATE["seq"]
        PREVIEW_STATE.update({
            "seq": seq,
            "ts": time.monotonic(),
            "targets": targets,
            "virtual_joints": virtual_joints,
            "live": bool(body.get("live")),
            "mode": str(body.get("mode") or "preview"),
            "source": str(body.get("source") or ""),
            "holding": bool(body.get("holding")),
            "tripped": bool(body.get("tripped")),
            "client_seq": body.get("client_seq"),
        })
    return seq, None


def _preview_snapshot() -> dict:
    """返回最新预览帧状态（供前端 30Hz 轮询）。active 按最后更新时间判断。"""
    now = time.monotonic()
    with PREVIEW_LOCK:
        st = dict(PREVIEW_STATE)
        targets = dict(st.get("targets") or {})
        virtual_joints = dict(st.get("virtual_joints") or {})
    last_ts = st.get("ts")
    age = None if last_ts is None else max(0.0, now - float(last_ts))
    active = bool(last_ts is not None and age is not None
                  and age <= PREVIEW_STALE_S)
    return {
        "ok": True,
        "active": active,
        "seq": int(st.get("seq") or 0),
        "age_s": None if age is None else round(age, 3),
        "stale_s": PREVIEW_STALE_S,
        "targets": targets,
        "virtual_joints": virtual_joints,
        "live": bool(st.get("live")),
        "mode": st.get("mode"),
        "source": st.get("source"),
        "holding": bool(st.get("holding")),
        "tripped": bool(st.get("tripped")),
        "client_seq": st.get("client_seq"),
    }


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


# ---------------------------------------------------------------------------
# GLB / 映射校验（沿用阶段 2）
# ---------------------------------------------------------------------------

def read_glb_json(path: Path) -> dict:
    with open(path, "rb") as f:
        magic, _version, _length = struct.unpack("<4sII", f.read(12))
        if magic != b"glTF":
            raise ValueError("not a GLB file: {}".format(path))
        chunk_len, chunk_type = struct.unpack("<II", f.read(8))
        if chunk_type != 0x4E4F534A:   # JSON
            raise ValueError("first GLB chunk is not JSON")
        return json.loads(f.read(chunk_len).decode("utf-8"))


def _glb_vertex_count(gltf: dict) -> int:
    total = 0
    for mesh in gltf.get("meshes", []):
        for prim in mesh.get("primitives", []):
            a = gltf.get("accessors", [])[prim["attributes"]["POSITION"]]
            total += int(a.get("count", 0))
    return total


def validate_mapping() -> tuple:
    errors = []
    warnings = []
    mapping = json.loads(MAPPING.read_text(encoding="utf-8"))
    glb_rel = (mapping.get("model") or {}).get("glb") or "model/web/robot_check.glb"
    glb_path = ROOT / glb_rel
    if not glb_path.exists():
        errors.append("GLB 不存在: {}".format(glb_rel))
        return False, {"ok": False, "errors": errors, "warnings": warnings}
    gltf = read_glb_json(glb_path)
    node_names = {n.get("name") for n in gltf.get("nodes", [])}
    bones = sorted(n for n in node_names
                   if n and (n.startswith("C") or n.startswith("P00")))
    joints = mapping.get("joints") or {}
    for sid in ("3", "6", "8", "13"):
        j = joints.get(sid)
        if not j:
            errors.append("缺少手臂关节 {}".format(sid))
            continue
        bone = j.get("bone")
        if bone and bone not in node_names:
            errors.append("关节 {} 骨骼 {} 不在 GLB 中".format(sid, bone))
        if j.get("axis") not in ("x", "y", "z"):
            errors.append("关节 {} axis 非法: {}".format(sid, j.get("axis")))
        if j.get("sign") not in (-1, 1):
            errors.append("关节 {} sign 必须为 ±1".format(sid))
        nt = j.get("neutral_tick")
        if not isinstance(nt, int):
            errors.append("关节 {} neutral_tick 缺失/非整数".format(sid))
        else:
            if not (50 <= nt <= 3600):
                errors.append("关节 {} neutral_tick={} 超出 [50,3600]".format(sid, nt))
            if nt == 2048:
                warnings.append("关节 {} neutral_tick 等于模型缺省 2048，确认是有意为之".format(sid))
            zero = j.get("zero_ini_tick")
            if isinstance(zero, int) and zero != nt:
                warnings.append("关节 {} neutral_tick({}) != zero_ini_tick({})（差 {:+.0f} tick）"
                                .format(sid, nt, zero, nt - zero))
    for sid in ("1", "2", "11"):
        if sid not in joints:
            errors.append("缺少头部关节 {}（只读盘点项）".format(sid))
    j11 = joints.get("11") or {}
    if j11.get("bone") is not None and not j11.get("verified", False):
        warnings.append("11 号头第三路为候选绑定 {}（verified=false，sign/neutral 待复测）".format(
            j11.get("bone")))
    j1 = joints.get("1") or {}
    if j1.get("status") == "unconfirmed_no_visible_head_response":
        warnings.append("1 号头 Y 未确认（+80 tick 真机无可见头部反应，未绑定骨骼）")
    if (joints.get("1") or {}).get("neutral_tick") is not None:
        warnings.append("头部 1 号 neutral_tick 应保持 null（未标定，不猜）")
    report = {
        "ok": not errors,
        "mapping_version": mapping.get("version"),
        "glb": glb_rel,
        "glb_vertices": _glb_vertex_count(gltf),
        "glb_bones": bones,
        "arm_joints": {
            sid: {
                "bone": joints.get(sid, {}).get("bone"),
                "axis": joints.get(sid, {}).get("axis"),
                "sign": joints.get(sid, {}).get("sign"),
                "neutral_tick": joints.get(sid, {}).get("neutral_tick"),
                "zero_ini_tick": joints.get(sid, {}).get("zero_ini_tick"),
                "verified": joints.get(sid, {}).get("verified"),
            } for sid in ("3", "6", "8", "13")
        },
        "head_joints": {
            sid: {
                "bone": joints.get(sid, {}).get("bone"),
                "neutral_tick": joints.get(sid, {}).get("neutral_tick"),
                "zero_ini_tick": joints.get(sid, {}).get("zero_ini_tick"),
                "status": joints.get(sid, {}).get("status"),
            } for sid in ("1", "2", "11")
        },
        "errors": errors,
        "warnings": warnings,
    }
    return not errors, report


# ---------------------------------------------------------------------------
# 阶段 3：真机点动会话（只有显式 arm() 才连接/使能）
# ---------------------------------------------------------------------------

class RobotPointSession:
    """白名单 4 路小幅点动：每次命令只动一路、单次 |Δ| <= 100 tick。"""

    def __init__(self, host: str, port: int = 19100, udp_port: int = 19101,
                 timeout: float = 2.0, group: str = "arm",
                 whitelist=None, max_delta=None,
                 adb: str = None, adb_serial: str = None) -> None:
        self.host = str(host)
        self.port = int(port)
        self.udp_port = int(udp_port)
        self.timeout = float(timeout)
        if group not in GROUP_WHITELISTS and group != "custom":
            raise ValueError("unknown group: {}".format(group))
        self.group = group
        if whitelist is None:
            if group == "custom":
                raise ValueError("custom group requires whitelist")
            whitelist = GROUP_WHITELISTS[group]
        self.whitelist = tuple(int(x) for x in whitelist)
        self.hard_max_delta = int(HARD_MAX_DELTA[group])
        if max_delta is None:
            max_delta = DEFAULT_MAX_DELTA[group]
        self.max_delta = min(int(max_delta), self.hard_max_delta)
        self.adb = adb
        self.adb_serial = adb_serial
        self.lock = threading.RLock()
        self.link = None
        self.gov = None
        self.armed = False
        self.start_positions = {}
        self.ticks = {}
        self.enabled_ids = set()
        self.active_id = None
        self.last_point = None
        self.last_release = None
        self.last_error = None

    # ---- 工具 ----

    def _make_link(self):
        from stream_client import StreamLink
        return StreamLink(self.host, self.port, self.timeout,
                          udp_port=self.udp_port)

    @staticmethod
    def _int_positions(resp) -> dict:
        out = {}
        for k, v in (resp.get("positions") or {}).items():
            out[int(k)] = int(v)
        return out

    def _state_locked(self, include_robot_status: bool = True) -> dict:
        st = {
            "live_enabled": True,
            "group": self.group,
            "host": self.host,
            "port": self.port,
            "udp_port": self.udp_port,
            "armed": bool(self.armed),
            "active_id": self.active_id,
            "enabled_ids": sorted(self.enabled_ids),
            "whitelist": list(self.whitelist),
            "min_tick": MIN_TICK,
            "max_tick": MAX_TICK,
            "max_delta_tick": self.max_delta,
            "hard_max_delta_tick": self.hard_max_delta,
            "limits": {"max_step_deg": MAX_STEP_DEG,
                       "max_speed_deg_s": MAX_SPEED_DEG_S,
                       "watchdog_s": WATCHDOG_S,
                       "max_consecutive_errors": MAX_CONSECUTIVE_ERRORS},
            "start_positions": {str(k): int(v) for k, v in sorted(self.start_positions.items())},
            "ticks": {str(k): int(v) for k, v in sorted(self.ticks.items())},
            "last_point": self.last_point,
            "last_release": self.last_release,
            "last_error": self.last_error,
            "connected": bool(self.armed and self.link is not None),
        }
        if include_robot_status and self.armed and self.link is not None:
            try:
                s = self.link.status()
                st["robot_status"] = {
                    "connected": s.get("connected"),
                    "tripped": s.get("tripped"),
                    "consecutive_errors": s.get("consecutive_errors"),
                    "enabled": s.get("enabled"),
                    "loop_hz_actual": (s.get("loop") or {}).get("hz_actual"),
                    "udp_rx_dt_ms": ((s.get("udp") or {}).get("rx_dt_ms")),
                }
            except Exception as exc:
                st["robot_status_error"] = str(exc)
        return st

    def state(self) -> dict:
        with self.lock:
            return self._state_locked()

    # ---- 使能 ----

    def arm(self) -> dict:
        with self.lock:
            if self.group == "custom":
                raise RuntimeError("custom 分组请使用 arm_single 单路使能接口")
            if self.armed:
                return self._state_locked()
            from safety import SafetyGovernor
            link = self._make_link()
            try:
                st = link.status()
                if not st.get("connected"):
                    raise RuntimeError("流式服务串口未连接: {}".format(st))
                srv_wl = set(int(x) for x in st.get("whitelist") or [])
                if not set(self.whitelist).issubset(srv_wl):
                    raise RuntimeError("服务端白名单 {} 未覆盖 {}（启动服务时需使用 --group {}）".format(
                        sorted(srv_wl), list(self.whitelist), self.group))
                rp = link.read_positions(list(self.whitelist))
                if not rp.get("ok"):
                    raise RuntimeError("准备阶段回读失败: {}".format(rp.get("errors")))
                positions = self._int_positions(rp)
                for sid in self.whitelist:
                    if sid not in positions:
                        raise RuntimeError("准备阶段回读缺 #{}".format(sid))
                    tick = positions[sid]
                    if not (MIN_TICK <= tick <= MAX_TICK):
                        raise RuntimeError("#{} 当前位置 {} 超出 [{},{}]".format(
                            sid, tick, MIN_TICK, MAX_TICK))
                # 服务端 enable：逐路 READ(含重试)->任一路失败整单中止->
                # 全部成功才 goal=当前位置 -> torque=1
                en = link.enable(list(self.whitelist), True)
                if not en.get("ok"):
                    raise RuntimeError("使能失败（服务端已中止，无默认写入）: {}".format(en))
                gov = SafetyGovernor(
                    whitelist=self.whitelist,
                    allowed_ids=self.whitelist,
                    min_tick=MIN_TICK, max_tick=MAX_TICK,
                    default_max_step_deg=MAX_STEP_DEG,
                    default_max_speed_deg_s=MAX_SPEED_DEG_S,
                    watchdog_s=WATCHDOG_S,
                    max_consecutive_errors=MAX_CONSECUTIVE_ERRORS)
                for sid in self.whitelist:
                    gov.configure_joint(sid, MAX_STEP_DEG, MAX_SPEED_DEG_S)
                gov.seed_current(positions, now=time.perf_counter())
                self.link = link
                self.gov = gov
                self.start_positions = dict(positions)
                self.ticks = dict(positions)
                self.armed = True
                self.last_error = None
                return self._state_locked()
            except Exception as exc:
                self.last_error = str(exc)
                try:
                    link.close()
                except Exception:
                    pass
                raise

    # ---- 候选单路模式（custom）：每次只操作当前选中 1 路 ----

    def _ensure_custom_link_locked(self):
        if self.link is not None:
            return
        from safety import SafetyGovernor
        link = self._make_link()
        try:
            st = link.status()
            if not st.get("connected"):
                raise RuntimeError("流式服务串口未连接: {}".format(st))
            srv_wl = set(int(x) for x in st.get("whitelist") or [])
            if not set(self.whitelist).issubset(srv_wl):
                raise RuntimeError("服务端白名单 {} 未覆盖候选 {}（启动服务需 --group custom --candidate-ids ...）".format(
                    sorted(srv_wl), list(self.whitelist)))
            gov = SafetyGovernor(
                whitelist=self.whitelist, allowed_ids=self.whitelist,
                min_tick=MIN_TICK, max_tick=MAX_TICK,
                default_max_step_deg=MAX_STEP_DEG,
                default_max_speed_deg_s=MAX_SPEED_DEG_S,
                watchdog_s=WATCHDOG_S,
                max_consecutive_errors=MAX_CONSECUTIVE_ERRORS)
            for sid in self.whitelist:
                gov.configure_joint(sid, MAX_STEP_DEG, MAX_SPEED_DEG_S)
            self.link = link
            self.gov = gov
        except Exception:
            try:
                link.close()
            except Exception:
                pass
            raise

    def _park_enabled_locked(self) -> dict:
        """把所有已使能候选按限速回各自 P0；保持扭矩（不发 torque_enable=0）。"""
        if not self.enabled_ids or self.link is None:
            return {"ok": True, "note": "nothing_enabled"}
        targets = {int(i): int(self.start_positions[i])
                   for i in sorted(self.enabled_ids)}
        res = self.link.park(targets, timeout_s=15.0)
        if not res.get("ok"):
            raise RuntimeError("park 已使能路回 P0 失败: {}".format(res))
        for sid, tick in targets.items():
            self.ticks[sid] = tick
        if self.gov is not None:
            self.gov.seed_current({i: self.ticks.get(i, self.start_positions[i])
                                   for i in self.enabled_ids},
                                  now=time.perf_counter())
        return res

    def arm_single(self, servo_id) -> dict:
        """custom 候选单路：切换先把当前已使能路回 P0（保持扭矩），再
        READ→goal=当前位→torque=1 使能新候选；同一时间只有 1 路 active。"""
        with self.lock:
            if self.group != "custom":
                raise RuntimeError("arm_single 仅用于 --group custom")
            try:
                sid = int(servo_id)
            except (TypeError, ValueError):
                raise ValueError("bad_servo_id")
            if isinstance(servo_id, bool) or sid not in self.whitelist:
                raise ValueError("id_{}_not_approved_candidate".format(servo_id))
            if self.active_id == sid:
                return self._state_locked()
            self._ensure_custom_link_locked()
            # 1) 若有当前路：先全部已使能路回 P0，保持扭矩（不使能/不失能切换）
            if self.active_id is not None and self.enabled_ids:
                self._park_enabled_locked()
            self.active_id = None
            # 2) 候选尚未使能：READ 当前位置 -> 服务端 enable(READ->goal=当前->torque=1)
            if sid not in self.enabled_ids:
                rp = self.link.read_positions([sid])
                if not rp.get("ok"):
                    raise RuntimeError("#{} 读取失败，中止使能（未写任何默认位置）: {}".format(
                        sid, rp.get("errors")))
                pos = self._int_positions(rp)
                if sid not in pos:
                    raise RuntimeError("#{} 回读缺读数，中止使能".format(sid))
                p0 = int(pos[sid])
                if not (MIN_TICK <= p0 <= MAX_TICK):
                    raise RuntimeError("#{} 当前位置 {} 超出 [{},{}]".format(
                        sid, p0, MIN_TICK, MAX_TICK))
                en = self.link.enable([sid], True)
                if not en.get("ok"):
                    raise RuntimeError("#{} 使能失败（服务端已中止，无默认写入）: {}".format(sid, en))
                pres = en.get("presents") or {}
                if str(sid) in pres:
                    p0 = int(pres[str(sid)])
                self.enabled_ids.add(sid)
                self.start_positions[sid] = p0
                self.ticks[sid] = p0
                self.armed = True
            else:
                # 已使能过（之前切换走了）：处在 P0（保持扭矩）
                p0 = int(self.start_positions.get(sid, self.ticks.get(sid)))
                self.ticks[sid] = p0
            self.active_id = sid
            if self.gov is not None:
                self.gov.seed_current({i: self.ticks.get(i, self.start_positions[i])
                                       for i in self.enabled_ids},
                                      now=time.perf_counter())
            self.last_error = None
            return self._state_locked()

    # ---- 单路小幅点动 ----

    def point(self, servo_id, delta_tick) -> dict:
        with self.lock:
            if not self.armed or self.link is None or self.gov is None:
                raise RuntimeError("not_armed: 请先在页面点『准备真机』")
            if self.group == "custom":
                if self.active_id is None:
                    raise RuntimeError("no_active_servo: 请先使能并选中一路候选")
                try:
                    _sid_check = int(servo_id)
                except (TypeError, ValueError):
                    _sid_check = None
                if _sid_check != self.active_id:
                    raise RuntimeError("only_active_servo_{}_allowed（一次只能操作当前选中的 1 路）".format(
                        self.active_id))
            try:
                sid = int(servo_id)
            except (TypeError, ValueError):
                raise ValueError("bad_servo_id")
            if isinstance(servo_id, bool) or sid not in self.whitelist:
                raise ValueError("id_{}_not_whitelisted".format(servo_id))
            if isinstance(delta_tick, bool):
                raise ValueError("bad_delta_tick")
            try:
                delta = int(delta_tick)
            except (TypeError, ValueError):
                raise ValueError("bad_delta_tick")
            if delta == 0:
                return {"ok": True, "servo_id": sid, "delta_tick": 0,
                        "noop": True, "ticks": {str(k): int(v) for k, v in sorted(self.ticks.items())}}
            if abs(delta) > self.max_delta or abs(delta) > self.hard_max_delta:
                raise ValueError("delta {} 超过单次上限 {} tick".format(delta, self.max_delta))
            old = int(self.ticks.get(sid, self.start_positions.get(sid)))
            target = int(round(_clamp(old + delta, MIN_TICK, MAX_TICK)))
            actual = int(target - old)
            if actual == 0:
                raise ValueError("#{} 已到限位 {}，无法继续".format(sid, old))

            desired = {k: int(v) for k, v in self.ticks.items()}
            desired[sid] = target
            periods = 1.0 / 25.0
            t_start = time.perf_counter()
            self.gov.seed_current(self.ticks, now=t_start)
            next_t = t_start + periods
            frames = 0
            reached = False
            last_err = None
            timeout_s = 6.0

            while time.perf_counter() - t_start < timeout_s:
                wait = next_t - time.perf_counter()
                if wait > 0:
                    if wait > 0.002:
                        time.sleep(wait - 0.001)
                    while time.perf_counter() < next_t:
                        pass
                now = time.perf_counter()
                sres = self.gov.update(desired, now, data_valid=True)
                if sres.tripped:
                    last_err = "safety_tripped: {}".format(self.gov.trip_reason)
                    break
                if sres.holding or not sres.targets:
                    next_t += periods
                    if next_t < now:
                        next_t = now + periods
                    continue
                res = self.link.send_udp_targets(dict(sres.targets))
                ok = bool(res.get("ok"))
                self.gov.notify_result(ok)
                if not ok:
                    last_err = res.get("error") or "udp_send_failed"
                    if self.gov.tripped:
                        break
                    next_t += periods
                    if next_t < now:
                        next_t = now + periods
                    continue
                frames += 1
                self.ticks = {int(k): int(v) for k, v in sres.targets.items()}
                if int(sres.targets.get(sid, -999999)) == target:
                    reached = True
                    break
                next_t += periods
                if next_t < now:
                    next_t = now + periods

            if not reached:
                self.last_error = last_err or "point_timeout"
                raise RuntimeError("点动未完成: {}（当前 #{}={}）".format(
                    last_err or "timeout", sid, self.ticks.get(sid)))

            # 只读回读确认（TCP；失败只记录，不改变已下发结果）
            readback = None
            rb_err = None
            try:
                rp = self.link.read_positions([sid])
                pos = self._int_positions(rp)
                if rp.get("ok") and sid in pos:
                    readback = int(pos[sid])
                else:
                    rb_err = str(rp.get("errors") or "readback_failed")
            except Exception as exc:
                rb_err = str(exc)

            result = {
                "ok": True,
                "servo_id": sid,
                "from_tick": old,
                "to_tick": target,
                "delta_tick": actual,
                "frames": frames,
                "elapsed_s": round(time.perf_counter() - t_start, 3),
                "readback_tick": readback,
                "readback_error": rb_err,
                "ticks": {str(k): int(v) for k, v in sorted(self.ticks.items())},
            }
            self.last_point = result
            self.last_error = None
            return result

    # ---- 回起始位（保持使能，不释放） ----

    def park_start(self, timeout_s: float = 15.0) -> dict:
        with self.lock:
            if not self.armed or self.link is None:
                raise RuntimeError("not_armed")
            if self.group == "custom":
                res = self._park_enabled_locked()
            else:
                targets = {int(k): int(v) for k, v in self.start_positions.items()}
                res = self.link.park(targets, timeout_s=timeout_s)
                if not res.get("ok"):
                    raise RuntimeError("park 失败: {}".format(res))
                self.ticks = dict(targets)
                if self.gov is not None:
                    self.gov.seed_current(self.ticks, now=time.perf_counter())
            return {"ok": True, "result": res,
                    "ticks": {str(k): int(v) for k, v in sorted(self.ticks.items())}}

    # ---- 结束并释放 ----

    def _adb_cleanup(self, shutdown_ok: bool) -> dict:
        if not self.adb:
            return {"ok": False, "note": "no_adb_configured_for_tmp_cleanup"}
        base = [self.adb]
        if self.adb_serial:
            base += ["-s", str(self.adb_serial)]
        out = {"ok": True, "commands": []}
        try:
            if not shutdown_ok:
                cmd = base + ["shell", "pkill -f figurobot_stream_server.py 2>/dev/null || true"]
                subprocess.run(cmd, capture_output=True, text=True, timeout=10,
                               encoding="utf-8", errors="replace")
                out["commands"].append("pkill_fallback")
            rm_cmd = base + ["shell", "rm -f " + " ".join(REMOTE_TMP_FILES)]
            r = subprocess.run(rm_cmd, capture_output=True, text=True, timeout=10,
                               encoding="utf-8", errors="replace")
            out["rm_rc"] = r.returncode
            if r.returncode != 0:
                out["ok"] = False
                out["stderr"] = (r.stderr or "").strip()[:300]
        except Exception as exc:
            out["ok"] = False
            out["error"] = str(exc)
        return out

    def release(self) -> dict:
        with self.lock:
            link = self.link
            start = dict(self.start_positions)
            was_armed = self.armed
            self.link = None
            self.gov = None
            self.armed = False
            self.active_id = None
            self.enabled_ids = set()
            out = {"ok": True, "was_armed": was_armed, "park": None,
                   "shutdown": None, "cleanup": None}
            if link is None:
                out["note"] = "not_connected"
                return out
            if was_armed and start:
                try:
                    out["park"] = link.park(start, timeout_s=15.0)
                except Exception as exc:
                    out["park"] = {"ok": False, "error": str(exc)}
            try:
                out["shutdown"] = link.shutdown_server()
            except Exception as exc:
                out["shutdown"] = {"ok": False, "error": str(exc)}
            shutdown_ok = bool((out["shutdown"] or {}).get("ok"))
            try:
                link.close()
            except Exception:
                pass
            out["cleanup"] = self._adb_cleanup(shutdown_ok)
            out["ok"] = bool((out["park"] or {}).get("ok", True)
                             and (shutdown_ok or out["park"] is None)
                             and (out["cleanup"] or {}).get("ok", True))
            self.last_release = out
            return out


# ---------------------------------------------------------------------------
# HTTP 服务
# ---------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    server_version = "FigurobotModelCheck/2.1"
    protocol_version = "HTTP/1.1"
    mapping_path = MAPPING
    glb_path = GLB_DEFAULT
    glb_rel = "model/web/robot_check.glb"
    live_enabled = False
    group = "arm"
    candidate_ids = ()
    session = None

    def log_message(self, fmt, *args):
        pass

    def _send_bytes(self, data: bytes, ctype: str, status: int = 200):
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, obj: dict, status: int = 200):
        self._send_bytes(json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                         "application/json; charset=utf-8", status)

    def _send_file(self, path: Path, ctype: str):
        if not path.exists():
            self._send_bytes(b"not found", "text/plain; charset=utf-8", 404)
            return
        self._send_bytes(path.read_bytes(), ctype)

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", 0) or 0)
        if length <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self):
        path = self.path.split("?")[0]
        try:
            if path in ("/", "/index.html"):
                self._send_file(PAGE, "text/html; charset=utf-8")
            elif path == "/model_mapping.json":
                self._send_file(self.mapping_path, "application/json; charset=utf-8")
            elif path == "/" + (self.glb_rel or "model/web/robot_check.glb").lstrip("/") \
                    or path == "/model/web/robot_check.glb":
                self._send_file(self.glb_path, "model/gltf-binary")
            elif path == "/api/health":
                ok, report = validate_mapping()
                report.update({
                    "mode": "live_robot_point_check" if self.live_enabled else "pure_3d_preview",
                    "group": self.group,
                    "whitelist": (list(self.candidate_ids or ()) if self.live_enabled
                                  else list(PREVIEW_WHITELIST)),
                    "live_enabled": bool(self.live_enabled),
                    "live_armed": bool(self.session.armed) if self.session else False,
                    "robot_link": "armed" if (self.session and self.session.armed)
                                  else ("available_lazy" if self.live_enabled else "not_connected"),
                    "preview_stream_active": _preview_snapshot()["active"],
                })
                self._send_json(report, 200 if ok else 500)
            elif path == "/api/preview":
                self._send_json(_preview_snapshot())
            elif path == "/api/robot/state":
                if not self.live_enabled or self.session is None:
                    self._send_json({"ok": False, "live_enabled": False,
                                     "error": "live_mode_disabled"}, 403)
                else:
                    st = self.session.state()
                    st["ok"] = True
                    self._send_json(st)
            else:
                self._send_bytes(b"not found", "text/plain; charset=utf-8", 404)
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, 500)

    def do_POST(self):
        path = self.path.split("?")[0]
        body = self._read_json()
        if path == "/api/preview":
            seq, err = _preview_update(
                body, ARM_WHITELIST if self.live_enabled else PREVIEW_WHITELIST,
                live=bool(self.live_enabled))
            if err:
                self._send_json({"ok": False, "error": err}, 400)
            else:
                self._send_json({"ok": True, "seq": seq})
            return
        if path.startswith("/api/robot/"):
            if not self.live_enabled or self.session is None:
                self._send_json({"ok": False, "live_enabled": False,
                                 "error": "live_mode_disabled（服务未用 --live 启动）"}, 403)
                return
            try:
                if path == "/api/robot/arm":
                    st = self.session.arm()
                    st["ok"] = True
                    self._send_json(st)
                elif path == "/api/robot/arm_single":
                    st = self.session.arm_single(body.get("servo_id"))
                    st["ok"] = True
                    self._send_json(st)
                elif path == "/api/robot/point":
                    res = self.session.point(body.get("servo_id"),
                                             body.get("delta_tick"))
                    self._send_json(res)
                elif path == "/api/robot/park_start":
                    self._send_json(self.session.park_start())
                elif path == "/api/robot/release":
                    self._send_json(self.session.release())
                else:
                    self._send_json({"ok": False, "error": "unknown_endpoint"}, 404)
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, 400)
            except RuntimeError as exc:
                if self.session is not None:
                    self.session.last_error = str(exc)
                self._send_json({"ok": False, "error": str(exc)}, 409)
            except Exception as exc:
                if self.session is not None:
                    self.session.last_error = str(exc)
                self._send_json({"ok": False, "error": "{}: {}".format(
                    type(exc).__name__, exc)}, 500)
            return
        self._send_json({"ok": False, "error": "not found"}, 404)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default="127.0.0.1",
                    help="本地 HTTP 监听地址（安全起见默认只听本机 127.0.0.1）")
    ap.add_argument("--host", default=None,
                    help="控制盒局域网 IP（--live 时必填，例如 <robot-ip>）")
    ap.add_argument("--port", type=int, default=8765, help="本地 HTTP 端口")
    ap.add_argument("--live", action="store_true",
                    help="显式开启真机联动（默认纯 3D 预览；仍需页面点『准备真机』才连接）")
    ap.add_argument("--robot-port", type=int, default=19100, help="控制盒 TCP 控制端口")
    ap.add_argument("--udp-port", type=int, default=19101, help="控制盒 UDP 推流端口")
    ap.add_argument("--group", choices=("arm", "head", "custom"), default="arm",
                    help="白名单分组：arm={3,6,8,13}（默认），head={1,2,11}，custom=候选 --candidate-ids")
    ap.add_argument("--candidate-ids", default="",
                    help="--group custom 时批准测试的候选 ID，逗号分隔（如 1,11,12,14,15,16,17）")
    ap.add_argument("--max-delta-tick", type=int, default=None,
                    help="单次点动上限（默认 arm=100/硬120；head=80/硬80）")
    ap.add_argument("--adb", default=os.environ.get("ADB") or "",
                    help="adb 路径（--live 释放时清理控制盒 /tmp 用）")
    ap.add_argument("--adb-serial", default=None,
                    help="adb 设备序列号（默认 <host>:5555）")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--open", action="store_true")
    args = ap.parse_args()

    ok, report = validate_mapping()
    if args.check:
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if ok else 1
    if not ok:
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 1

    session = None
    if args.group == "custom":
        try:
            group_wl = tuple(int(x) for x in str(args.candidate_ids or "").split(",")
                             if x.strip())
        except ValueError:
            print("--candidate-ids 格式错误", file=sys.stderr)
            return 2
        if not group_wl:
            print("--group custom 需要 --candidate-ids", file=sys.stderr)
            return 2
        bad = [i for i in group_wl if i not in ALL_INSTALLED_IDS]
        if bad:
            print("--candidate-ids 含未安装/非法 ID: {}".format(bad), file=sys.stderr)
            return 2
    else:
        group_wl = GROUP_WHITELISTS[args.group]
    group_hard = int(HARD_MAX_DELTA[args.group])
    group_default = int(DEFAULT_MAX_DELTA[args.group])
    Handler.group = args.group
    Handler.candidate_ids = tuple(group_wl)
    if args.live:
        if not args.host:
            print("--live 需要 --host <控制盒局域网IP>", file=sys.stderr)
            return 2
        max_delta = group_default if args.max_delta_tick is None else int(args.max_delta_tick)
        if not (1 <= max_delta <= group_hard):
            print("--max-delta-tick 必须在 1..{} 之间（group={}）".format(
                group_hard, args.group), file=sys.stderr)
            return 2
        adb_serial = args.adb_serial or "{}:5555".format(args.host)
        session = RobotPointSession(
            host=args.host, port=args.robot_port, udp_port=args.udp_port,
            group=args.group, whitelist=group_wl, max_delta=max_delta,
            adb=(args.adb or None), adb_serial=adb_serial)
        Handler.live_enabled = True
        Handler.session = session

    mapping = json.loads(MAPPING.read_text(encoding="utf-8"))
    glb_rel = (mapping.get("model") or {}).get("glb") or "model/web/robot_check.glb"
    Handler.glb_path = ROOT / glb_rel
    Handler.glb_rel = glb_rel

    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    url = "http://{}:{}/".format(args.bind, args.port)
    if args.live:
        print("[model-check] LIVE 真机联动已启用（group={}；页面需点『准备真机』才连接/使能）".format(
            args.group))
        print("[model-check] 目标直连：{}:{} (UDP {})，白名单 {}，单次上限 {} tick（硬上限 {}）".format(
            args.host, args.robot_port, args.udp_port, list(group_wl),
            session.max_delta, session.hard_max_delta))
    else:
        print("[model-check] 纯 3D 预览模式（不连接真机；group={}；预览白名单 {}）".format(
            args.group, list(PREVIEW_WHITELIST)))
    print("[model-check] 本地页面：{}".format(url))
    print("[model-check] 映射：model_mapping.json；模型：{}".format(glb_rel))
    print("[model-check] Ctrl+C 停止")
    sys.stdout.flush()
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[model-check] 收到 Ctrl+C，准备退出")
    finally:
        if session is not None and (session.armed or session.link is not None):
            try:
                rel = session.release()
                print("[model-check] 退出释放：{}".format(
                    json.dumps(rel, ensure_ascii=False)))
            except Exception as exc:
                print("[model-check] 退出释放失败：{}".format(exc))
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
