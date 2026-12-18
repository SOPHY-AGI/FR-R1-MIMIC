"""RTMPose → 机器人手臂模仿：摄像头入口（默认 dry-run，`--live` 才下发）。

数据流（本入口只做装配）：
    capture → pose_estimation.detect_pose → pose_schema.human_adapter
            → mapper.MimicMapper → safety.SafetyGovernor → 画面/CSV
                                                       ↘ robot_link（仅 --live）

**默认行为是 dry-run**：`SafetyGovernor` 照常限位/限速/看门狗，但结果只画在
画面上、写进 CSV，**没有任何网络出口**。只有显式 `--live` 才会通过
`robot_link.RobotLink` 把 safety 允许的 tick 写给机器人；且要求每个启用关节
`calibrated=true`、`robot_neutral_tick` 非空、桥接在线、当前姿态不是 danger。

用法：
    python main_mimic_demo.py                    # 正对机位 cam#1，dry-run
    python mimic_side.py --backend msmf          # 另一个终端：侧视进程
    python main_mimic_demo.py --side-view data/side_stream   # 正面 + 侧视
    python main_mimic_demo.py --list-cameras     # 先确认编号
    python main_mimic_demo.py --camera 2         # 换成 45° 那台
    python main_mimic_demo.py --video data/clip.mp4          # 离线回放
    python main_mimic_demo.py --record data/mimic_log.csv    # 逐帧落盘
    python main_mimic_demo.py --smooth-beta 0.02 --smooth-min-cutoff 0.6
    python main_mimic_demo.py --no-display --video clip.mp4 --record log.csv
    python main_mimic_demo.py --robot-status     # 只读：桥接/关节回读（不下发）
    python main_mimic_demo.py --live             # 真机下发（未标定会直接拒绝）
    python main_mimic_demo.py --live --live-hz 8 --ramp-ms 0  # 高频、不插值
    python main_mimic_demo.py --live --no-park-on-exit        # 退出保持最后目标

    # 无摄像头模拟 + 3D 预览（不连真机即可调试映射）：
    python scripts/model_check_server.py --port 8765 --open
    python main_mimic_demo.py --sim --sim-loop --no-display \
        --preview-3d http://127.0.0.1:8765
    # 无线直连真机 + 3D 同步（需明确批准后才跑）：
    python main_mimic_demo.py --sim --live --host 192.168.x.x \
        --preview-3d http://127.0.0.1:8765

    python main_mimic_demo.py --selftest         # 合成数据自测（不碰摄像头/模型）

按键（有窗口时）：
    n   采集 5 秒人体中立位（中位数）→ 写回 --config 的 human_neutral
    c   取消本次采集
    r   重置平滑与安全状态（换人 / 手抖得厉害时用）
    s   存快照（需 --snapshot PATH）
    q / ESC  退出

机位说明：
    默认正对机位。正面能测**肩的侧抬**；肘屈是矢状面动作，前臂朝镜头弯时
    会被透视缩短（线段太短 → `geom` → 该关节 N/A），属预期，45° 机位会好些。
"""

from __future__ import annotations

import argparse
import copy
import http.client
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional
from urllib.parse import urlsplit

# 本目录内的模块直接 import（cv2 / capture / overlay / pose_estimation 等
# 重依赖按需懒加载，保证 --sim --no-display 可在纯标准库 Python 下运行）
SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from mapper import HumanMeasurement, MimicMapper              # noqa: E402
from mimic_calib import NeutralCollector                      # noqa: E402
from mimic_config import (MimicConfigError, get_joint,        # noqa: E402
                          load_config, save_config)
from pose_schema import human_adapter                         # noqa: E402
from robot_link import (DEFAULT_BASE_URL, DEFAULT_TIMEOUT,    # noqa: E402
                        RobotLink, RobotLinkError)
from safety import (ALLOWED_SERVO_IDS, DEG_PER_TICK,          # noqa: E402
                    PREVIEW_ALLOWED_SERVO_IDS, TICKS_PER_DEG,
                    SafetyGovernor, SafetyResult, clamp_tick)

WINDOW_DRY = "Mimic Demo - dry-run (no robot)"
WINDOW_LIVE = "Mimic Demo - LIVE (robot)"

# 限速硬规则（配置只能更紧，不能放宽）：--live 真机严格保持
HARD_MAX_STEP_DEG = 6.0
HARD_MAX_SPEED_DEG_S = 45.0
# 非 --live 纯 3D 预览专用放宽（绝不作用于真机）
PREVIEW_MAX_STEP_DEG = 20.0
PREVIEW_MAX_SPEED_DEG_S = 180.0

REMOTE_TMP_FILES = (
    "/tmp/figurobot_stream_server.py",
    "/tmp/smoother.py",
    "/tmp/figurobot_stream_server.log",
)

# 与 mimic_overlay.joint_label 相同的手臂短标（纯标准库，无 cv2 依赖）
_SHORT_LABELS = {3: "L-elb", 8: "R-elb", 6: "R-shAbd", 13: "L-shP",
                 14: "R-shP"}


def joint_label(servo_id: int) -> str:
    sid = int(servo_id)
    return _SHORT_LABELS.get(sid, f"s{sid}")


class LivePreflightError(RuntimeError):
    """`--live` 的前置条件不满足（未标定 / 机器人离线 / 当前姿态危险）。"""


# ---------------------------------------------------------------------------
# 参数
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="RTMPose → 机器人手臂模仿（阶段 2：dry-run，不连机器人）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    src = p.add_mutually_exclusive_group()
    src.add_argument("--camera", type=int, default=1,
                     help="摄像头编号（默认 1 = 正对机位；认不准先 --list-cameras）")
    src.add_argument("--video", metavar="PATH",
                     help="离线视频回放（与 --camera 二选一）")
    src.add_argument("--sim", action="store_true",
                     help="无摄像头模拟骨架（复用 scripts/sim_pose_mimic.py 的 "
                          "22s 动作，25Hz；与 --camera/--video 互斥）")
    p.add_argument("--sim-loop", action="store_true",
                   help="--sim 循环播放（默认跑完当前预设后退出）")
    p.add_argument("--sim-preset",
                   choices=("default", "wave", "salute", "alternating",
                            "both", "showcase"),
                   default="default",
                   help="--sim 动作预设：default=原 22s 动作；wave/salute/"
                        "alternating/both/showcase 为新增示范预设")
    p.add_argument("--sim-hz", type=float, default=25.0,
                   help="--sim 模拟帧率（Hz）")
    p.add_argument("--preview-3d", metavar="URL", default=None,
                   help="把实时目标 tick 推给 3D 预览服务（如 "
                        "http://127.0.0.1:8765）；dry-run/live 均可用")
    p.add_argument("--preview-fast", action="store_true",
                   help="仅非 --live 纯 3D dry-run：3D 预览直接使用 mapper 输出，"
                        "绕过 safety 45°/s、6°/帧限速（--live 时拒绝；真机安全限速不变）")
    p.add_argument("--fusion-3d", action="store_true",
                   help="仅非 --live 纯 3D 预览：启用左右臂双目 3D 融合，"
                        "覆盖 #6/#13/#14 目标（--live 时拒绝）")
    p.add_argument("--fusion-flip-front", action="store_true",
                   help="--fusion-3d：翻转正面 dx_f 的符号")
    p.add_argument("--fusion-flip-side", action="store_true",
                   help="--fusion-3d：翻转侧视 dz 的符号（默认 sgn_s=-1 使前举 dz>0）")
    p.add_argument("--list-cameras", nargs="?", const=6, type=int, metavar="N",
                   help="只枚举 0..N-1 号摄像头（不跑主循环）")

    p.add_argument("--config", default=str(SCRIPT_DIR / "mimic_config.json"),
                   help="映射配置（按 n 采集中立位会写回这个文件）")
    p.add_argument("--record", metavar="CSV",
                   help="把每帧每个关节的读数/目标/限位限速标记写成 CSV")
    p.add_argument("--snapshot", metavar="PATH",
                   help="按 s 保存当前帧到这个路径")
    p.add_argument("--no-display", action="store_true",
                   help="不开窗口（离线批处理/远程跑时用，仍可 --record）")
    p.add_argument("--max-frames", type=int, default=None,
                   help="最多处理多少帧（离线回放调参时用）")
    p.add_argument("--width", type=int, default=None, help="摄像头期望宽度")
    p.add_argument("--height", type=int, default=None, help="摄像头期望高度")
    p.add_argument("--side-view", metavar="DIR", default=None,
                   help="侧视数据目录（mimic_side.py --out 的目录，读最新 "
                        "side_*.json）；启用后正面摄像头强制 DSHOW+MJPG，"
                        "避免两路同时开时抢源")
    p.add_argument("--side-timeout", type=float, default=0.6,
                   help="侧视 JSON 超过多少秒视为过期（秒）")

    p.add_argument("--neutral-seconds", type=float, default=5.0,
                   help="按 n 后采集中立位的时长（秒）")
    p.add_argument("--neutral-min-samples", type=int, default=30,
                   help="每个关节至少采到多少个有效样本才写回")

    p.add_argument("--smooth-off", action="store_true",
                   help="本次运行关掉 One Euro（不改配置文件）")
    p.add_argument("--smooth-beta", type=float, default=None,
                   help="覆盖配置里的 One Euro beta（越大越跟手）")
    p.add_argument("--smooth-min-cutoff", type=float, default=None,
                   help="覆盖配置里的 One Euro min_cutoff（越小静止越稳）")

    p.add_argument("--log-interval", type=float, default=1.0,
                   help="控制台读数打印间隔（秒；0 = 关闭）")
    p.add_argument("--debug-68", action="store_true",
                   help="每 0.5s 打印 #6/#8 精简调试行："
                        "human_angle → neutral → delta → tick（排查实时方向/镜像）")

    # ---- 阶段 4：机器人桥接 ----
    p.add_argument("--live", action="store_true",
                   help="真正向机器人下发（要求所有启用关节 calibrated=true；"
                        "桥接需先启动）")
    p.add_argument("--bridge", default=DEFAULT_BASE_URL,
                   help="figurobot HTTP 桥接地址（robot_bridge.py；未给 --host 时使用）")
    p.add_argument("--bridge-timeout", type=float, default=DEFAULT_TIMEOUT,
                   help="单次桥接请求超时（秒）")
    p.add_argument("--host", default=None,
                   help="控制盒局域网 IP；--live 时给出则走无线直连 StreamLink"
                        "（TCP 控制 + UDP 25Hz 推流），默认 dry-run 不连接")
    p.add_argument("--robot-port", type=int, default=19100,
                   help="控制盒 TCP 控制端口（--host 模式）")
    p.add_argument("--udp-port", type=int, default=19101,
                   help="控制盒 UDP 目标推流端口（--host 模式）")
    p.add_argument("--robot-timeout", type=float, default=2.0,
                   help="控制盒 TCP 请求超时（秒，--host 模式）")
    p.add_argument("--adb", default=os.environ.get("ADB") or "",
                   help="adb 路径（--host 退出时清理控制盒 /tmp 用）")
    p.add_argument("--adb-serial", default=None,
                   help="adb 设备序列号（默认 <host>:5555）")
    p.add_argument("--live-hz", type=float, default=None,
                   help="下发频率上限（Hz）；默认：--host 流式 25，HTTP 桥接 4")
    p.add_argument("--ramp-ms", type=int, default=0,
                   help="批量写插值总时长（毫秒；0 = 不插值，一步到位）。"
                        "建议设成两次下发的间隔，如 800~1200")
    p.add_argument("--ramp-steps", type=int, default=8,
                   help="插值步数（越大越平滑，帧数 = steps × 关节数）")
    p.add_argument("--park-on-exit", dest="park_on_exit", action="store_true",
                   default=True,
                   help="live 退出时发送中立目标，让机器人回自然姿态（默认开）")
    p.add_argument("--no-park-on-exit", dest="park_on_exit",
                   action="store_false",
                   help="live 退出时不回位（保持最后目标）")
    p.add_argument("--park-ramp-ms", type=int, default=4000,
                   help="回位插值总时长（毫秒；默认 4000，约 45°/s）")
    p.add_argument("--robot-status", action="store_true",
                   help="只读：打印桥接状态与关节回读后退出（不跑摄像头、不下发）")

    p.add_argument("--selftest", action="store_true",
                   help="合成数据自测（不碰摄像头/模型/机器人）")
    return p


def apply_overrides(cfg: dict, args: argparse.Namespace) -> dict:
    """把 --smooth-* 覆盖到配置副本上（**不写回文件**）。"""
    out = copy.deepcopy(cfg)
    sm = out["smoothing"]
    if args.smooth_off:
        sm["enabled"] = False
    if args.smooth_beta is not None:
        sm["beta"] = float(args.smooth_beta)
    if args.smooth_min_cutoff is not None:
        sm["min_cutoff"] = float(args.smooth_min_cutoff)
    return out


def build_safety(cfg: dict, preview: bool = False) -> SafetyGovernor:
    """按配置装配安全层。

    preview=False（默认，--live 真机）：白名单只能收紧，硬规则 6°/帧、45°/s
    只能更紧，绝不因配置放宽。
    preview=True（仅非 --live 纯 3D 预览）：放行已测上身 10 路，限速放宽到
    20°/帧、180°/s（只影响本地预览，不连接真机）。
    """
    g = cfg["global"]
    if preview:
        step = PREVIEW_MAX_STEP_DEG
        speed = PREVIEW_MAX_SPEED_DEG_S
        gov = SafetyGovernor(
            whitelist=PREVIEW_ALLOWED_SERVO_IDS,
            allowed_ids=PREVIEW_ALLOWED_SERVO_IDS,
            min_tick=g["tick_min"],
            max_tick=g["tick_max"],
            default_max_step_deg=step,
            default_max_speed_deg_s=speed,
            watchdog_s=g["watchdog_s"],
            max_consecutive_errors=g["max_consecutive_errors"],
        )
        for joint in cfg["joints"]:
            gov.configure_joint(joint["servo_id"], step, speed)
        return gov
    step = min(float(g["max_step_deg"]), HARD_MAX_STEP_DEG)
    speed = min(float(g["max_speed_deg_s"]), HARD_MAX_SPEED_DEG_S)
    gov = SafetyGovernor(
        whitelist=g["whitelist"],
        min_tick=g["tick_min"],
        max_tick=g["tick_max"],
        default_max_step_deg=step,
        default_max_speed_deg_s=speed,
        watchdog_s=g["watchdog_s"],
        max_consecutive_errors=g["max_consecutive_errors"],
    )
    for joint in cfg["joints"]:
        jstep = joint.get("max_step_deg")
        jspeed = joint.get("max_speed_deg_s")
        gov.configure_joint(
            joint["servo_id"],
            step if jstep is None else min(float(jstep), HARD_MAX_STEP_DEG),
            speed if jspeed is None else min(float(jspeed), HARD_MAX_SPEED_DEG_S))
    return gov


def _seed_targets(cfg: dict) -> dict:
    """启动时用 robot_neutral_tick 作为限速起点（还不知道真实位置）。"""
    return {int(j["servo_id"]): int(j["robot_neutral_tick"])
            for j in cfg["joints"]
            if j["enabled"] and j.get("robot_neutral_tick") is not None}


def _filter_live_cfg(cfg: dict):
    """--live 专用：真机白名单严格 {3,6,8,13}，禁用其余仅预览关节。

    配置里可以启用纯 3D 预览关节（如 #14）；--live 路径在这里硬过滤，
    绝不把预览关节带入 mapper / preflight / safety。
    """
    out = copy.deepcopy(cfg)
    dropped = []
    for joint in out["joints"]:
        sid = int(joint["servo_id"])
        if joint["enabled"] and sid not in ALLOWED_SERVO_IDS:
            joint["enabled"] = False
            dropped.append(f"{joint.get('name', '')}({sid})")
    return out, dropped


def _read_side_view(path, timeout: float) -> Optional[dict]:
    """读侧视进程发布的最新一帧；缺失/损坏/过期一律返回 None。

    `path` 是**目录**时读 `side_*.json` 里文件名最大的一个（侧视进程每帧
    写一个唯一文件，避免 Windows 单文件覆盖锁）；也兼容传入单个文件。
    None 在 mapper 里会变成 `no_side`（侧视来源的关节 N/A），不会阻塞
    正面来源的关节。过期判断用 `time.monotonic()`，同一台机器跨进程可比。
    """
    if not path:
        return None
    p = Path(path)
    try:
        if p.is_dir():
            files = sorted(p.glob("side_*.json"))
            if not files:
                return None
            p = files[-1]
        data = json.loads(p.read_text(encoding="utf-8"))
        ts = float(data.get("ts"))
    except (OSError, ValueError, TypeError):
        return None
    if time.monotonic() - ts > float(timeout):
        return None
    return data


def _enabled_joints(cfg: dict) -> list:
    return [j for j in cfg["joints"] if j["enabled"]]


def _check_live_config(cfg: dict) -> list:
    """--live 共同的配置硬闸：启用关节必须已标定且有中立位。"""
    enabled = _enabled_joints(cfg)
    if not enabled:
        raise LivePreflightError("配置里没有启用的关节，--live 无意义")
    uncal = [f"{j['name']}({j['servo_id']})" for j in enabled
             if not j.get("calibrated")]
    if uncal:
        raise LivePreflightError(
            "以下关节尚未标定（calibrated=false），拒绝 --live："
            + "、".join(uncal)
            + "。先做阶段 3 标定：回读 robot_neutral_tick、验证 sign/scale，"
              "再把对应关节的 calibrated 改成 true")
    no_neutral = [f"{j['name']}({j['servo_id']})" for j in enabled
                  if j.get("robot_neutral_tick") is None]
    if no_neutral:
        raise LivePreflightError(
            "以下关节缺 robot_neutral_tick，拒绝 --live："
            + "、".join(no_neutral)
            + "。阶段 3 Motion_Reset 后从 /api/pose 回读再写入配置")
    return enabled


def preflight_live(cfg: dict, link) -> dict:
    """`--live` 的硬闸：任何一条不满足就抛 LivePreflightError，绝不"带病下发"。

    检查顺序（先便宜后昂贵）：
        1. 配置：启用关节必须 calibrated=true，且 robot_neutral_tick 非空；
        2. 桥接：/api/status 的 connected 必须为 true；
        3. 机器人：/api/pose 的 safety.level 不能是 danger；
        4. 回读：每个启用关节必须 online 且有 raw tick（限速起点要真值）。
    返回 {'positions': {servo_id: raw tick}, 'safety': dict, 'status': dict}。
    `positions` 直接喂 safety.seed_current()，其余只用于启动日志。
    """
    enabled = _check_live_config(cfg)

    status = link.status()
    if not status.get("connected"):
        raise LivePreflightError(
            f"桥接在线但机器人未连接（/api/status: {status}）。"
            "检查 USB / adb devices，再重试")

    pose = link.read_pose(fast=True)
    level = (pose.get("safety") or {}).get("level")
    if level == "danger":
        raise LivePreflightError(
            "机器人当前姿态评估为 danger（有超限/极限位关节），拒绝 --live。"
            f"先人工处理：{(pose.get('safety') or {}).get('issues')}")

    positions = {}
    for key, joint in (pose.get("joints") or {}).items():
        if not isinstance(joint, dict) or not joint.get("online"):
            continue
        if joint.get("raw") is None:
            continue
        try:
            positions[int(key)] = int(joint["raw"])
        except (TypeError, ValueError):
            continue

    missing = [f"{j['name']}({j['servo_id']})" for j in enabled
               if int(j["servo_id"]) not in positions]
    if missing:
        raise LivePreflightError(
            "以下启用关节回读不到位置，拒绝 --live：" + "、".join(missing)
            + "。确认关节在线、串口没被 motion_main 抢占")

    return {
        "positions": {sid: tick for sid, tick in positions.items()
                      if sid in {int(j["servo_id"]) for j in enabled}},
        "safety": pose.get("safety") or {},
        "status": status,
    }


def preflight_live_stream(args, cfg: dict):
    """`--live --host` 无线直连前置：状态/白名单 + READ→goal=当前位→torque=1。

    服务端 stream_server.enable() 对每一路先 READ 当前位（失败快速重试 1 次），
    任一路仍失败则整单中止、不写任何默认位置；全部读成功后才写
    goal=当前位置 → torque_enable=1。
    返回 (link, positions, status, enable_resp)；任何失败抛 LivePreflightError
    并关闭连接。
    """
    enabled = _check_live_config(cfg)
    ids = [int(j["servo_id"]) for j in enabled]
    non_wl = [i for i in ids if i not in ALLOWED_SERVO_IDS]
    if non_wl:
        raise LivePreflightError(
            f"配置启用关节不在硬编码白名单 {sorted(ALLOWED_SERVO_IDS)}：{non_wl}")

    bridge_dir = str(SCRIPT_DIR / "bridge")
    if bridge_dir not in sys.path:
        sys.path.insert(0, bridge_dir)
    from stream_client import StreamLink, StreamLinkError

    link = StreamLink(args.host, args.robot_port, args.robot_timeout,
                      udp_port=args.udp_port)
    try:
        try:
            status = link.status()
        except StreamLinkError as exc:
            raise LivePreflightError(str(exc)) from exc
        if not status.get("connected"):
            raise LivePreflightError(
                f"流式服务串口未连接（status: {status}）。"
                "检查控制盒供电/USB、adb 连接与 stream_server 是否在运行")
        srv_wl = set(int(x) for x in status.get("whitelist") or [])
        if not set(ids).issubset(srv_wl):
            raise LivePreflightError(
                f"服务端白名单 {sorted(srv_wl)} 未覆盖启用关节 {sorted(ids)}"
                "（控制盒 stream_server 需以 --group arm 启动）")
        try:
            en = link.enable(ids, True)
        except StreamLinkError as exc:
            raise LivePreflightError(f"使能请求失败：{exc}") from exc
        if not en.get("ok"):
            raise LivePreflightError(
                "使能失败（服务端 READ→goal=当前位→torque=1 已中止，"
                f"未写任何默认位置）：errors={en.get('errors')} "
                f"error={en.get('error')}")
        presents = {}
        for k, v in (en.get("presents") or {}).items():
            try:
                presents[int(k)] = int(v)
            except (TypeError, ValueError):
                continue
        missing = [sid for sid in ids if sid not in presents]
        if missing:
            raise LivePreflightError(f"使能回读缺少关节 {missing}，已中止")
        for sid in ids:
            if not (50 <= presents[sid] <= 3600):
                raise LivePreflightError(
                    f"#{sid} 使能位置 {presents[sid]} 超出软限位 [50,3600]，已中止")
        positions = {sid: presents[sid] for sid in ids}
        return link, positions, status, en
    except Exception:
        try:
            link.close()
        except Exception:
            pass
        raise


def _cleanup_remote_tmp(args, shutdown_ok: bool) -> dict:
    """通过 adb 清理控制盒 /tmp 临时文件（退出时调用）。"""
    adb = (args.adb or os.environ.get("ADB") or shutil.which("adb") or "")
    if not adb:
        return {"ok": False,
                "note": "no_adb_configured_for_tmp_cleanup"
                        "（可用 bridge/stream_adb.py stop 手动清理）"}
    serial = args.adb_serial or (f"{args.host}:5555" if args.host else "")
    base = [adb] + (["-s", serial] if serial else [])
    out = {"ok": True, "adb": adb, "serial": serial, "commands": []}
    try:
        if not shutdown_ok:
            subprocess.run(
                base + ["shell", "pkill -f figurobot_stream_server.py "
                                "2>/dev/null || true"],
                capture_output=True, text=True, timeout=10,
                encoding="utf-8", errors="replace")
            out["commands"].append("pkill_fallback")
        r = subprocess.run(
            base + ["shell", "rm -f " + " ".join(REMOTE_TMP_FILES)],
            capture_output=True, text=True, timeout=10,
            encoding="utf-8", errors="replace")
        out["rm_rc"] = r.returncode
        if r.returncode != 0:
            out["ok"] = False
            out["stderr"] = (r.stderr or "").strip()[:300]
    except Exception as exc:
        out["ok"] = False
        out["error"] = str(exc)
    return out


class LiveSender:
    """按频率上限把 safety 允许的目标写给机器人，并把成败回报给 safety。

    只做"什么时候发 + 发完回报"，不做任何过滤/限幅（那是 safety 的事）。
    `send_targets()` 的失败不抛异常，统一走 `safety.notify_result(False)`，
    连续失败由 safety 熔断。

    **`safety.update()` 只在 `due()` 为真的帧调用**：这样限速的 dt 是真实
    的"两次下发间隔"（而不是摄像头帧间隔），单帧 6° 的步进上限才拦得住
    4Hz 下发时一次 11° 的跳变。

    `threaded=True` 时网络写放到后台线程：桥接一次批量写约 0.9s，同步发
    会把画面卡成 ~1 FPS。线程只做 `link.send_targets()`；
    `safety.update()` / `notify_result()` 仍全部在主线程，safety 无并发。
    """

    def __init__(self, link, safety: SafetyGovernor, hz: float,
                 threaded: bool = False, ramp_ms: int = 0,
                 ramp_steps: int = 8) -> None:
        self.link = link
        self.safety = safety
        self.hz = max(float(hz), 1e-6)
        self.period = 1.0 / self.hz
        self.ramp_ms = max(0, int(ramp_ms))
        self.ramp_steps = max(1, int(ramp_steps))
        self.last_send = -1e9
        self.last_result = None
        self.sent_total = 0
        self.fail_total = 0
        self.last_error = None
        # 后台发送：桥接一次批量写约 0.9s，同步发会把画面卡成 1 FPS。
        # 线程只负责网络写；safety.update / notify_result 仍全部在主线程。
        self.threaded = bool(threaded)
        self._lock = threading.Lock()
        self._pending = None
        self._busy = False
        self._result = None
        self._stop = threading.Event()
        self._thread = None

    # ---- 后台线程 ----
    def start(self) -> None:
        if not self.threaded or self._thread is not None:
            return
        self._thread = threading.Thread(target=self._worker, daemon=True,
                                        name="mimic-live-sender")
        self._thread.start()

    def stop(self, timeout: float = 1.5) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout)

    def _worker(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                targets = self._pending
                self._pending = None
            if targets is None:
                self._stop.wait(0.005)
                continue
            res = self.link.send_targets(targets, ramp_ms=self.ramp_ms,
                                         steps=self.ramp_steps)
            with self._lock:
                self._result = res
                self._busy = False

    def busy(self) -> bool:
        with self._lock:
            return self._busy

    def poll(self):
        """主线程每帧调用：取走后台发送结果并回报给 safety。"""
        with self._lock:
            res = self._result
            self._result = None
        if res is None:
            return None
        self.last_result = res
        self.sent_total += len(res.sent)
        self.fail_total += len(res.failed)
        self.last_error = res.error
        self.safety.notify_result(res.ok)
        return res

    def submit(self, sres, now: float):
        """主线程调用：把 safety 允许的目标交给后台线程。忙则跳过。"""
        if sres.tripped or sres.holding or not sres.targets:
            self.last_send = float(now)
            return False
        with self._lock:
            if self._busy:
                return False
            self._pending = dict(sres.targets)
            self._busy = True
            self.last_send = float(now)
        return True

    def due(self, now: float) -> bool:
        """这一帧是否到了下发时刻。

        允许约 10ms（最多 1/4 周期）的帧节拍抖动容差：25Hz 仿真帧（40ms）
        若因 Windows 定时略早落到门限前，旧实现会跳过整帧导致 25Hz 掉到
        15.4Hz。安全层仍按真实 dt 限速，提前一点下发不会突破限速。
        """
        tol = min(0.010, 0.25 * self.period)
        return float(now) - self.last_send >= self.period - tol

    def send(self, sres, now: float):
        """同步下发（自测 / 不启用后台线程时用）；返回 LinkResult。"""
        self.last_send = float(now)
        if sres.tripped or sres.holding or not sres.targets:
            return None
        res = self.link.send_targets(sres.targets, ramp_ms=self.ramp_ms,
                                     steps=self.ramp_steps)
        self.last_result = res
        self.sent_total += len(res.sent)
        self.fail_total += len(res.failed)
        self.last_error = res.error
        self.safety.notify_result(res.ok)
        return res

    def status_line(self) -> str:
        if self.last_result is None:
            return f"LIVE {self.hz:g}Hz waiting"
        res = self.last_result
        if res.ok:
            return (f"LIVE sent={len(res.sent)} ok  total={self.sent_total}"
                    f"  {res.elapsed_s * 1000:.0f}ms")
        return (f"LIVE FAIL sent={len(res.sent)} fail={len(res.failed)}"
                f"  {self.last_error or ''}")


class Preview3DPusher:
    """把最新目标 tick 非阻塞推给本地 3D 预览服务（model_check_server.py）。

    主线程 `submit()` 只在锁内覆盖单槽立即返回，不做任何网络 IO；
    独立 daemon 线程持有一条 HTTP 长连接，只发送最新一帧（旧帧直接丢弃）。
    网络失败只计数/重连，不影响主循环与真机链路。
    """

    def __init__(self, base_url: str, timeout: float = 0.2,
                 warn_interval: float = 3.0,
                 allowed_ids=None) -> None:
        raw = str(base_url or "").strip()
        if not raw:
            raise ValueError("--preview-3d URL 为空")
        if "://" not in raw:
            raw = "http://" + raw
        u = urlsplit(raw)
        if u.scheme not in ("http", "https") or not u.hostname:
            raise ValueError(f"非法 --preview-3d URL: {base_url!r}")
        self.scheme = u.scheme
        self.host = u.hostname
        self.port = u.port or (443 if u.scheme == "https" else 80)
        self.base_path = (u.path or "").rstrip("/")
        self.path = self.base_path + "/api/preview"
        self.url = f"{u.scheme}://{self.host}:{self.port}{self.base_path}"
        self.timeout = float(timeout)
        self.warn_interval = max(0.1, float(warn_interval))
        # 预览推流只放行允许的舵机：非 --live 为已测上身 10 路；
        # --live 仍严格 {3,6,8,13}（由调用方传入）。
        self.allowed_ids = frozenset(
            int(x) for x in (PREVIEW_ALLOWED_SERVO_IDS
                             if allowed_ids is None else allowed_ids))
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._latest = None
        self._seq = 0
        self._running = True
        self.sent = 0
        self.dropped = 0
        self.errors = 0
        self.last_error = None
        self._last_warn_ts = -1e9
        self._had_error = False
        self._thread = threading.Thread(target=self._worker, daemon=True,
                                        name="mimic-preview-3d")
        self._thread.start()

    def submit(self, payload: dict) -> None:
        """主线程调用：覆盖最新槽位后立即返回（仅保留最新帧）。"""
        with self._cv:
            if not self._running:
                return
            if self._latest is not None:
                self.dropped += 1
            self._seq += 1
            p = dict(payload)
            if p.get("live"):
                # --live 真机模式严禁携带纯 3D 虚拟关节字段
                p.pop("virtual_joints", None)
            raw_targets = p.get("targets") or {}
            p["targets"] = {
                str(int(sid)): int(tick)
                for sid, tick in raw_targets.items()
                if int(sid) in self.allowed_ids and tick is not None
            }
            p["client_seq"] = self._seq
            self._latest = p
            self._cv.notify()

    def _worker(self) -> None:
        conn = None
        while True:
            with self._cv:
                while self._running and self._latest is None:
                    self._cv.wait(0.1)
                if not self._running:
                    break
                payload = self._latest
                self._latest = None
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            try:
                if conn is None:
                    cls = (http.client.HTTPSConnection
                           if self.scheme == "https"
                           else http.client.HTTPConnection)
                    conn = cls(self.host, self.port, timeout=self.timeout)
                conn.request("POST", self.path, body=body,
                             headers={"Content-Type": "application/json",
                                      "Content-Length": str(len(body))})
                resp = conn.getresponse()
                data = resp.read()
                if resp.status != 200:
                    raise RuntimeError(f"HTTP {resp.status}: {data[:120]!r}")
                with self._lock:
                    self.sent += 1
                    recovered = self._had_error
                    self._had_error = False
                    self._last_warn_ts = -1e9
                    sent_now = self.sent
                if recovered:
                    print(f"[mimic] 3D 预览推流已恢复（sent={sent_now}）",
                          flush=True)
            except Exception as exc:
                now = time.monotonic()
                with self._lock:
                    self.errors += 1
                    self.last_error = str(exc)
                    self._had_error = True
                    should_warn = (now - self._last_warn_ts >= self.warn_interval)
                    if should_warn:
                        self._last_warn_ts = now
                    errors_now = self.errors
                    last_err = self.last_error
                if should_warn:
                    print(
                        f"[mimic] ⚠ 3D 预览推流失败（累计 {errors_now} 次，"
                        f"每 {self.warn_interval:g}s 最多提示一次）：{last_err}；"
                        f"目标 {self.url}/api/preview。请确认 "
                        f"`python scripts/model_check_server.py --port "
                        f"{self.port}` 正在运行，并刷新 3D 页面。",
                        flush=True)
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
                    conn = None
                with self._cv:
                    if self._running and self._latest is None:
                        self._cv.wait(0.05)
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass

    def stop(self, timeout: float = 1.0) -> None:
        with self._cv:
            self._running = False
            self._latest = None
            self._cv.notify_all()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=timeout)

    def stats(self) -> dict:
        with self._lock:
            return {"sent": self.sent, "dropped": self.dropped,
                    "errors": self.errors, "last_error": self.last_error}


class SimStats:
    """--sim 统计：目标范围/方向/限速/限位标记，供无摄像头自检输出。"""

    def __init__(self, cfg: dict) -> None:
        self.ids = [int(j["servo_id"]) for j in cfg["joints"] if j["enabled"]]
        self.preset = None
        self.neutral = {int(j["servo_id"]): j.get("robot_neutral_tick")
                        for j in cfg["joints"] if j["enabled"]}
        self.j13 = get_joint(cfg, 13) or {}
        self.frames = 0
        self.mapper_range = {}
        self.sent_range = {}
        self.human_range = {}
        self.detail_clamped = {sid: 0 for sid in self.ids}
        self.safety_clamped = {sid: 0 for sid in self.ids}
        self.rate_limited = {sid: 0 for sid in self.ids}
        self.max_step_tick = {sid: 0 for sid in self.ids}
        self.max_speed_deg_s = {sid: 0.0 for sid in self.ids}
        self.invalid_reasons = {}
        self._prev = {}
        self._prev_ts = {}
        self.dir13_peak = None   # (human_angle, tick) 最负的侧视角 = 最前抬

    def update(self, ts: float, mapping: dict, sres) -> None:
        self.frames += 1
        for sid in self.ids:
            d = (mapping.get("details") or {}).get(sid) or {}
            reason = d.get("reason")
            if reason:
                self.invalid_reasons[reason] = \
                    self.invalid_reasons.get(reason, 0) + 1
                continue
            ha = d.get("human_angle")
            tick = d.get("tick")
            if ha is not None:
                r = self.human_range.setdefault(sid, [ha, ha])
                r[0], r[1] = min(r[0], ha), max(r[1], ha)
                if sid == 13 and (self.dir13_peak is None
                                  or ha < self.dir13_peak[0]):
                    self.dir13_peak = (float(ha), tick)
            if tick is not None:
                r = self.mapper_range.setdefault(sid, [tick, tick])
                r[0], r[1] = min(r[0], tick), max(r[1], tick)
            if d.get("clamped"):
                self.detail_clamped[sid] += 1
        for sid_raw, val_raw in (sres.targets or {}).items():
            sid, val = int(sid_raw), int(val_raw)
            if sid not in self.ids:
                continue
            r = self.sent_range.setdefault(sid, [val, val])
            r[0], r[1] = min(r[0], val), max(r[1], val)
            if sres.clamped.get(sid):
                self.safety_clamped[sid] += 1
            if sres.rate_limited.get(sid):
                self.rate_limited[sid] += 1
            prev = self._prev.get(sid)
            prev_ts = self._prev_ts.get(sid)
            if prev is not None and prev_ts is not None:
                dt = float(ts) - float(prev_ts)
                if dt > 1e-6:
                    step = abs(val - prev)
                    self.max_step_tick[sid] = max(
                        self.max_step_tick[sid], step)
                    self.max_speed_deg_s[sid] = max(
                        self.max_speed_deg_s[sid],
                        step * DEG_PER_TICK / dt)
            self._prev[sid] = val
            self._prev_ts[sid] = float(ts)

    def summary(self, pusher: Optional[Preview3DPusher] = None) -> dict:
        out = {
            "frames": self.frames,
            "sim_preset": self.preset,
            "servo_ids": self.ids,
            "mapper_target_range": {
                str(k): {"min": int(v[0]), "max": int(v[1])}
                for k, v in sorted(self.mapper_range.items())},
            "sent_target_range": {
                str(k): {"min": int(v[0]), "max": int(v[1])}
                for k, v in sorted(self.sent_range.items())},
            "human_angle_range": {
                str(k): {"min": round(v[0], 2), "max": round(v[1], 2)}
                for k, v in sorted(self.human_range.items())},
            "mapper_clamped_counts": {
                str(k): v for k, v in sorted(self.detail_clamped.items())},
            "safety_clamped_counts": {
                str(k): v for k, v in sorted(self.safety_clamped.items())},
            "rate_limited_counts": {
                str(k): v for k, v in sorted(self.rate_limited.items())},
            "max_step_deg": {
                str(k): round(v * DEG_PER_TICK, 2)
                for k, v in sorted(self.max_step_tick.items())},
            "max_speed_deg_s": {
                str(k): round(v, 2)
                for k, v in sorted(self.max_speed_deg_s.items())},
            "invalid_reasons": dict(self.invalid_reasons),
        }
        n13 = self.neutral.get(13)
        if self.dir13_peak is not None and n13 is not None:
            ha, tick = self.dir13_peak
            lo = int(round(int(n13) + float(self.j13.get("min_deg", -40.0))
                           * TICKS_PER_DEG))
            hi = int(round(int(n13) + float(self.j13.get("max_deg", 40.0))
                           * TICKS_PER_DEG))
            out["dir13"] = {
                "neutral": int(n13),
                "human_angle_at_peak_forward": round(ha, 2),
                "tick_at_peak_forward": None if tick is None else int(tick),
                "forward_is_positive_tick": bool(
                    tick is not None and int(tick) > int(n13)),
                "angle_limit_tick_range": [lo, hi],
                "within_angle_limits": bool(
                    tick is not None and lo <= int(tick) <= hi),
            }
        if pusher is not None:
            out["preview_3d"] = {"url": pusher.url, **pusher.stats()}
        return out


# ---------------------------------------------------------------------------
# 双目 3D 融合（--fusion-3d，仅纯 3D 预览；不进入 --live）
# ---------------------------------------------------------------------------

FUSION_TORSO_RATIO = 0.58
FUSION_SHOULDER_SCALE = 0.85
FUSION_SHOULDER_WIDTH_MIN_PX = 15.0
FUSION_FALLBACK_ARM_MIN_PX = 10.0
FUSION_CONF_MIN = 0.3
FUSION_SIDE_SIGN_DEFAULT = -1.0   # 侧视 dz 默认取反，使前举对应 dz > 0
FUSION_AUTO_ZERO_S = 2.0
FUSION_RECAL_ZERO_S = 1.5
FUSION_NEUTRAL_TICK = {6: 2138, 13: 1178, 14: 1796}
# 当前实测机位的默认零位静态偏置（仅在 zero=default、未按 n 手动标定时扣除）
L_ROLL_DEFAULT_OFFSET_DEG = 22.5    # roll_out_L -= 22.5（virtual_joints / F3D 日志）
R_PITCH_DEFAULT_OFFSET_DEG = 15.5   # pitch_R -= 15.5（#14 目标 / F3D 日志）


def _clamp_value(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _schema_torso_px(schema: Optional[dict], frame_size) -> Optional[float]:
    """当前帧 shoulder midpoint(neck) → hip midpoint(pelvis) 像素距离。"""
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
        nx, ny = float(neck["x"]) * w, float(neck["y"]) * h
        px, py = float(pelvis["x"]) * w, float(pelvis["y"]) * h
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (nx, ny, px, py)):
        return None
    dist = math.hypot(px - nx, py - ny)
    return dist if dist > 1e-6 else None


def _shoulder_width_px(schema: Optional[dict],
                       frame_size) -> Optional[float]:
    """当前帧左右肩位置像素宽；左右肩都有效（位置存在）时返回距离。"""
    if not isinstance(schema, dict) or not frame_size:
        return None
    try:
        w, h = float(frame_size[0]), float(frame_size[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not (math.isfinite(w) and math.isfinite(h)) or w <= 0 or h <= 0:
        return None
    joints = schema.get("joints") or {}
    sl = (joints.get("shoulder_left_pitch") or {}).get("position")
    sr = (joints.get("shoulder_right_pitch") or {}).get("position")
    if not isinstance(sl, dict) or not isinstance(sr, dict):
        return None
    try:
        xl, yl = float(sl["x"]) * w, float(sl["y"]) * h
        xr, yr = float(sr["x"]) * w, float(sr["y"]) * h
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (xl, yl, xr, yr)):
        return None
    dist = math.hypot(xr - xl, yr - yl)
    return dist if dist > 1e-6 else None


def _front_arm_scales(schema: Optional[dict], frame_size,
                      measures: dict) -> dict:
    """--fusion-3d 正面逐侧尺度 L_f。

    优先 0.58*torso_px；pelvis 不可见（半身入镜）时：
      1) 左右肩均有效且肩宽 >=15px → L_f = 0.85 * shoulder_width_px
      2) 仍不可用 → 当帧该侧上臂像素长 >=10px
    全部只用当前帧，不使用任何历史长度。
    """
    torso_px = _schema_torso_px(schema, frame_size)
    if torso_px is not None:
        L = FUSION_TORSO_RATIO * torso_px
        if L > 1e-6:
            return {"L": L, "R": L}
    width = _shoulder_width_px(schema, frame_size)
    if width is not None and width >= FUSION_SHOULDER_WIDTH_MIN_PX:
        L = FUSION_SHOULDER_SCALE * width
        if L > 1e-6:
            return {"L": L, "R": L}
    out = {}
    for side in ("L", "R"):
        arm = ((measures or {}).get("arms") or {}).get(side) or {}
        sh, el = arm.get("shoulder_px"), arm.get("elbow_px")
        L = None
        if (isinstance(sh, (tuple, list)) and len(sh) >= 2
                and isinstance(el, (tuple, list)) and len(el) >= 2):
            try:
                dist = math.hypot(float(el[0]) - float(sh[0]),
                                  float(el[1]) - float(sh[1]))
                if math.isfinite(dist) and dist >= FUSION_FALLBACK_ARM_MIN_PX:
                    L = dist
            except (TypeError, ValueError):
                L = None
        out[side] = L
    return out


def _front_arm_projection(measures: dict, L_f: Optional[float], side: str,
                          flip_front: bool = False):
    """正面归一化 (dx_f, dy_f)；无效返回 None。"""
    if L_f is None or L_f <= 1e-6:
        return None
    arm = ((measures or {}).get("arms") or {}).get(side) or {}
    if not arm.get("valid_arm"):
        return None
    conf = arm.get("conf_arm")
    try:
        if conf is None or float(conf) < FUSION_CONF_MIN:
            return None
    except (TypeError, ValueError):
        return None
    sh, el = arm.get("shoulder_px"), arm.get("elbow_px")
    if not (isinstance(sh, (tuple, list)) and len(sh) >= 2
            and isinstance(el, (tuple, list)) and len(el) >= 2):
        return None
    try:
        dx_f = -(float(el[0]) - float(sh[0])) / L_f
        if flip_front:
            dx_f = -dx_f
        dy_f = -(float(el[1]) - float(sh[1])) / L_f
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(dx_f) and math.isfinite(dy_f)):
        return None
    return dx_f, dy_f


def _side_arm_projection(side_state: Optional[dict], side: str,
                         flip_side: bool = False):
    """侧视 fusion_3d 输入 (dz, dy_s)；无效返回 None。"""
    if not isinstance(side_state, dict) or not side_state.get("online"):
        return None
    arm = (side_state.get("arms") or {}).get(side) or {}
    if not arm.get("vec_valid"):
        return None
    dz_raw, dy_s = arm.get("dz_s"), arm.get("dy_s")
    if dz_raw is None or dy_s is None:
        return None
    sgn_s = 1.0 if flip_side else FUSION_SIDE_SIGN_DEFAULT
    try:
        dz = sgn_s * float(dz_raw)
        dy = float(dy_s)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(dz) and math.isfinite(dy)):
        return None
    return dz, dy


class FusionPreviewDriver:
    """--fusion-3d：左右臂融合、垂臂零位采集/标定与 #6/#13/#14 覆盖。"""

    def __init__(self, flip_front: bool = False, flip_side: bool = False,
                 auto_zero_s: float = FUSION_AUTO_ZERO_S,
                 recal_zero_s: float = FUSION_RECAL_ZERO_S) -> None:
        from fusion_3d import Fusion3D
        self.fusers = {"L": Fusion3D("L"), "R": Fusion3D("R")}
        self.flip_front = bool(flip_front)
        self.flip_side = bool(flip_side)
        self.auto_zero_s = float(auto_zero_s)
        self.recal_zero_s = float(recal_zero_s)
        self.last_out = {"L": None, "R": None}
        self._zero_active = False
        self._zero_started_ts = None
        self._zero_deadline_s = None
        self._zero_samples = {"L": [], "R": []}
        self.zero_calibrated = {"L": False, "R": False}
        # 默认直接使用模型站直零位（Fusion3D 内部 R_zero=I）：
        # 启动时不做 2.0s 自动标定；仅按 n 键手动触发 1.5s 重新标定。
        self.zero_status = "default"

    def start_zero_collection(self, ts: float, duration: float) -> None:
        self._zero_active = True
        self._zero_started_ts = float(ts)
        self._zero_deadline_s = float(ts) + max(0.0, float(duration))
        self._zero_samples = {"L": [], "R": []}
        self.zero_status = "calibrating"

    def _finish_zero(self) -> None:
        cal = {}
        any_ok = False
        for side in ("L", "R"):
            samples = self._zero_samples[side]
            if samples:
                try:
                    self.fusers[side].calibrate_zero(samples)
                    cal[side] = True
                    any_ok = True
                except ValueError:
                    cal[side] = False
            else:
                cal[side] = False
        self.zero_calibrated = cal
        self._zero_active = False
        self._zero_started_ts = None
        self._zero_deadline_s = None
        if cal["L"] and cal["R"]:
            self.zero_status = "ok"
        elif any_ok:
            self.zero_status = "partial"
        else:
            self.zero_status = "no_samples"

    def update(self, mapping: dict, schema: Optional[dict], frame_size,
               side_state: Optional[dict], ts: float) -> dict:
        ts = float(ts)
        if (self._zero_active and self._zero_deadline_s is not None
                and ts >= self._zero_deadline_s):
            self._finish_zero()

        measures = (mapping or {}).get("measures") or {}
        front_scales = _front_arm_scales(schema, frame_size, measures)
        valid_d = {}
        for side in ("L", "R"):
            front = _front_arm_projection(measures, front_scales.get(side),
                                          side, self.flip_front)
            side_in = _side_arm_projection(side_state, side, self.flip_side)
            out = self.fusers[side].update(front, side_in, now=ts)
            self.last_out[side] = out
            if not out.get("held") and out.get("d") is not None:
                valid_d[side] = out["d"]

        # 启动自动零位已关闭：默认 R_zero=I（zero=default）。
        # 仅在 n 键手动触发后（_zero_active=True）持续收集有效样本。
        if self._zero_active:
            for side, d in valid_d.items():
                self._zero_samples[side].append(d.copy())
        return self.last_out

    def _using_default_zero(self) -> bool:
        """仅 zero=default（未按 n 手动标定）时扣除默认静态偏置。"""
        return self.zero_status == "default"

    def _effective_l_roll(self) -> float:
        L = self.last_out.get("L") or {}
        val = float(L.get("roll_out_deg", 0.0))
        if not math.isfinite(val):
            val = 0.0
        if self._using_default_zero():
            val -= L_ROLL_DEFAULT_OFFSET_DEG
        return val

    def _effective_r_pitch(self) -> float:
        R = self.last_out.get("R") or {}
        val = float(R.get("pitch_deg", 0.0))
        if not math.isfinite(val):
            val = 0.0
        if self._using_default_zero():
            val -= R_PITCH_DEFAULT_OFFSET_DEG
        return val

    def targets(self) -> dict:
        L = self.last_out.get("L") or {}
        R = self.last_out.get("R") or {}
        lp = float(L.get("pitch_deg", 0.0))
        if not math.isfinite(lp):
            lp = 0.0
        rp = self._effective_r_pitch()
        rr = float(R.get("roll_out_deg", 0.0))
        if not math.isfinite(rr):
            rr = 0.0
        # 纯 3D 预览放宽前后抬/外展范围（不再截断到 ±40°/45°）
        t13 = FUSION_NEUTRAL_TICK[13] \
            + _clamp_value(lp, -60.0, 180.0) * TICKS_PER_DEG
        t14 = FUSION_NEUTRAL_TICK[14] \
            - _clamp_value(rp, -60.0, 180.0) * TICKS_PER_DEG
        t6 = FUSION_NEUTRAL_TICK[6] \
            - _clamp_value(rr, -20.0, 160.0) * TICKS_PER_DEG
        return {
            6: int(round(clamp_tick(t6))),
            13: int(round(clamp_tick(t13))),
            14: int(round(clamp_tick(t14))),
        }

    def log_text(self) -> str:
        L = self.last_out.get("L") or {}
        R = self.last_out.get("R") or {}
        lp = float(L.get("pitch_deg", 0.0))
        if not math.isfinite(lp):
            lp = 0.0
        rr = float(R.get("roll_out_deg", 0.0))
        if not math.isfinite(rr):
            rr = 0.0
        return (f"F3D L_pitch={lp:+.1f} "
                f"L_roll={self._effective_l_roll():+.1f} "
                f"R_pitch={self._effective_r_pitch():+.1f} "
                f"R_roll={rr:+.1f} "
                f"zero={self.zero_status}")

    def virtual_joints(self) -> dict:
        """纯 3D 预览虚拟关节：左肩外展骨骼 C04_左肩R（roll_out_L）。"""
        roll_l = self._effective_l_roll()
        return {"C04_左肩R": _clamp_value(roll_l, -20.0, 160.0)}


# ---------------------------------------------------------------------------
# 主循环
# ---------------------------------------------------------------------------

def run_pipeline(args: argparse.Namespace) -> None:
    base_cfg = load_config(args.config)
    cfg = apply_overrides(base_cfg, args)
    preview_mode = not args.live
    if args.live:
        cfg, _dropped = _filter_live_cfg(cfg)
        if _dropped:
            print("[mimic] --live 真机白名单严格 "
                  f"{sorted(ALLOWED_SERVO_IDS)}，已忽略仅预览关节："
                  + "、".join(_dropped), flush=True)

    sim = bool(getattr(args, "sim", False))
    use_stream = bool(args.live and args.host)
    if args.live_hz is None:
        args.live_hz = 25.0 if use_stream else 4.0
    # --sim 用高精度 perf_counter 做固定 25Hz 节拍与安全层时间基准
    clock = time.perf_counter if sim else time.monotonic

    mapper = MimicMapper(cfg)
    safety = build_safety(cfg, preview=preview_mode)
    display = not args.no_display
    overlay = None
    renderer = None
    cv2 = None
    if display:
        import cv2 as _cv2
        cv2 = _cv2
        from mimic_overlay import MimicOverlay
        from mimic_output import FrameRenderer
        overlay = MimicOverlay()
        renderer = FrameRenderer(draw_skeleton=True)
    recorder = None
    if args.record:
        from mimic_io import CsvRecorder
        recorder = CsvRecorder(args.record)
    collector = None
    seeded = False
    frame_no = 0
    last_log = -1e9
    last_dbg68 = -1e9
    fps_times = []
    sres = SafetyResult()
    side_state = None
    last_side_read = -1e9
    sim_stats = SimStats(cfg) if sim else None

    if args.snapshot:
        Path(args.snapshot).parent.mkdir(parents=True, exist_ok=True)

    # ---- 模拟模式准备：复用 scripts/sim_pose_mimic.py 的合成动作 ----
    sim_t0 = 0.0
    sim_period = 0.04
    sim_n_frames = 0
    sim_index = 0
    side_measurement = None
    sim_mod = None
    sim_preset = "default"
    sim_total = 22.0
    if sim:
        scripts_dir = str(SCRIPT_DIR / "scripts")
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        import sim_pose_mimic as sim_mod
        sim_preset = str(getattr(args, "sim_preset", "default") or "default")
        sim_total = sim_mod.preset_duration(sim_preset)
        args._sim_total = sim_total
        g = cfg["global"]
        side_measurement = HumanMeasurement(
            visibility_min=g["visibility_min"],
            edge_margin=g["edge_margin"],
            min_segment_ratio=g["min_segment_ratio"])
        sim_hz = max(1.0, float(args.sim_hz))
        sim_period = 1.0 / sim_hz
        sim_n_frames = int(round(sim_total * sim_hz)) + 1
        if args.side_view:
            print("[mimic] --sim 使用内置合成侧视，忽略 --side-view", flush=True)
        if sim_stats is not None:
            sim_stats.preset = sim_preset

    # ---- 阶段 4：只有显式 --live 才建链路；默认 dry-run 一个字节都不发 ----
    link = None
    live_sender = None
    live_positions = {}
    live_status = None
    enable_resp = None
    if args.live:
        if args.video:
            raise LivePreflightError(
                "--live 不能和 --video 一起用：离线回放会按录像驱动真机，"
                "容易做出意料之外的动作。先单独回放看数据")
        if use_stream:
            link, live_positions, live_status, enable_resp = \
                preflight_live_stream(args, cfg)
            safety.seed_current(live_positions, now=clock())
            seeded = True
            live_sender = LiveSender(link, safety, args.live_hz, threaded=True,
                                     ramp_ms=0, ramp_steps=1)
            live_sender.start()
        else:
            link = RobotLink(args.bridge, args.bridge_timeout)
            info = preflight_live(cfg, link)
            live_positions = info["positions"]
            live_status = info["status"]
            safety.seed_current(live_positions, now=clock())
            seeded = True
            live_sender = LiveSender(link, safety, args.live_hz, threaded=True,
                                     ramp_ms=args.ramp_ms,
                                     ramp_steps=args.ramp_steps)
            live_sender.start()

    # ---- 数据源（非 --sim）----
    src = None
    detect_pose = None
    if sim:
        source_label = "sim"
    elif args.video:
        from mimic_io import VideoFileSource
        src = VideoFileSource(args.video)
        source_label = f"video {Path(args.video).name}"
    else:
        import cv2 as _cv2
        from capture import CameraCapture
        if args.side_view:
            # 双摄时必须和侧视进程分开后端：正面 DSHOW+MJPG，侧视默认 MSMF
            src = CameraCapture(index=args.camera, width=args.width,
                                height=args.height,
                                backend=_cv2.CAP_DSHOW, fourcc="MJPG")
        else:
            src = CameraCapture(index=args.camera, width=args.width,
                                height=args.height)
        source_label = f"cam#{args.camera}"
        from pose_estimation import detect_pose as _detect_pose
        detect_pose = _detect_pose

    # ---- 3D 实时预览推流器（非阻塞，仅保留最新帧）----
    preview_pusher = None
    preview_last = {int(sid): int(tick)
                    for sid, tick in _seed_targets(cfg).items()}
    if args.preview_fast and args.live:
        raise LivePreflightError(
            "--preview-fast 仅用于非 --live 的纯 3D 预览，禁止绕过真机安全限速")
    if getattr(args, "fusion_3d", False) and args.live:
        raise LivePreflightError(
            "--fusion-3d 仅用于非 --live 的纯 3D 预览，禁止进入真机路径")
    if args.preview_3d:
        try:
            preview_pusher = Preview3DPusher(
                args.preview_3d,
                allowed_ids=(ALLOWED_SERVO_IDS if args.live
                             else PREVIEW_ALLOWED_SERVO_IDS))
        except ValueError as exc:
            raise MimicConfigError(f"--preview-3d 参数错误：{exc}") from exc
        if args.preview_fast:
            print("[mimic] preview-fast：3D 预览直接使用 mapper 输出（绕过 "
                  "safety 45°/s、6°/帧限速；safety 仍照常计算/显示，未连接真机）",
                  flush=True)
        _pv_mode = "模型 + 真机同步 LIVE" if args.live else "纯 3D 预览 dry-run"
        print(f"[mimic] 3D 预览推流：{preview_pusher.url}/api/preview"
              f"（{_pv_mode}；仅最新帧、非阻塞）；页面打开 {preview_pusher.url}/",
              flush=True)

    fusion = None
    if getattr(args, "fusion_3d", False):
        fusion = FusionPreviewDriver(
            flip_front=bool(getattr(args, "fusion_flip_front", False)),
            flip_side=bool(getattr(args, "fusion_flip_side", False)))
        print("[mimic] fusion-3d：左右臂双目 3D 融合已启用（仅纯 3D 预览）；"
              "默认使用模型站直零位 zero=default（不自动标定），"
              "运行中按 n 手动重新采集 1.5s",
              flush=True)

    window = WINDOW_LIVE if args.live else WINDOW_DRY
    if sim:
        mode_label = "SIM LIVE (robot)" if args.live else "SIM DRY-RUN (no robot)"
    else:
        mode_label = "LIVE (robot)" if args.live else "DRY-RUN (no robot)"
    _print_startup(args, cfg, source_label,
                   live_positions=live_positions, live_status=live_status)

    import contextlib
    ctx = contextlib.nullcontext(src) if sim else src
    sim_t0 = time.perf_counter()
    try:
        try:
            with ctx as src_obj:
                while True:
                    # ---------- 取帧 / 合成姿态 ----------
                    if sim:
                        if not args.sim_loop and sim_index >= sim_n_frames:
                            break
                        if sim_index > 0:
                            target_wall = sim_t0 + sim_index * sim_period
                            wait = target_wall - time.perf_counter()
                            if wait > 0.002:
                                time.sleep(wait - 0.001)
                            while time.perf_counter() < target_wall:
                                pass
                        if args.sim_loop:
                            sim_t = (sim_index * sim_period) % sim_total
                        else:
                            sim_t = sim_index * sim_period
                        ts = time.perf_counter()
                        angles = sim_mod.preset_angles(sim_t, sim_preset)
                        pose = sim_mod.front_pose_result(angles)
                        side_pose = sim_mod.side_pose_result(angles)
                        schema = human_adapter(pose)
                        side_schema = human_adapter(side_pose)
                        sm = side_measurement.update(
                            side_schema, sim_mod.FRAME_SIZE)
                        side_state = sim_mod._trim_side_measures(
                            sm, sim_mod.FRAME_SIZE, ts)
                        size = sim_mod.FRAME_SIZE
                        if display or args.snapshot:
                            import numpy as np
                            frame = np.zeros((size[1], size[0], 3),
                                             dtype=np.uint8)
                        else:
                            frame = None
                        sim_index += 1
                    else:
                        frame = src_obj.read()
                        if frame is None:
                            break
                        if args.video:
                            ts = frame_no / max(
                                float(getattr(src_obj, "fps", 30.0)), 1e-3)
                        else:
                            ts = clock()
                        pose = detect_pose(frame, cache_key="mimic")
                        schema = human_adapter(pose)
                        size = (frame.shape[1], frame.shape[0])
                        # 侧视 JSON 限流到 ~33Hz（侧视默认 --skip 2 约 15Hz 发布，
                        # 0.03s 读取间隔足以跟上，避免 10Hz 造成不必要的老帧滞后）
                        if args.side_view:
                            if ts - last_side_read >= 0.03:
                                side_state = _read_side_view(
                                    args.side_view, args.side_timeout)
                                last_side_read = ts
                        else:
                            side_state = None

                    mapping = mapper.update(schema, size, now=ts,
                                            side_measures=side_state)

                    if fusion is not None:
                        fusion.update(mapping, schema, size, side_state, ts)
                        for sid, tick in fusion.targets().items():
                            mapping["targets"][sid] = tick

                    if args.debug_68 and ts - last_dbg68 >= 0.5:
                        last_dbg68 = ts
                        _debug68_line(ts, pose, mapping, cfg)

                    if not seeded:
                        seed = _seed_targets(cfg)
                        if seed:
                            safety.seed_current(seed, now=ts)
                        seeded = True
                    # ---- 阶段 4：仅 --live 时下发（失败走 safety 熔断） ----
                    # 发送在后台线程：主循环不被网络写卡住，画面保持流畅。
                    # safety.update 仍只在"到下发时刻且后台空闲"时调用，让限速的
                    # dt 等于真实下发间隔；其余帧沿用上一帧的 sres 显示。
                    if live_sender is not None:
                        live_sender.poll()
                        if live_sender.due(ts) and not live_sender.busy():
                            sres = safety.update(mapping["targets"], ts,
                                                 data_valid=pose is not None)
                            live_sender.submit(sres, ts)
                    else:
                        sres = safety.update(mapping["targets"], ts,
                                             data_valid=pose is not None)

                    if sim_stats is not None:
                        sim_stats.update(ts, mapping, sres)

                    # ---- 3D 预览：非阻塞推送最新目标（仅最新帧） ----
                    # 默认推 safety 允许目标；--preview-fast 仅 dry-run 时直接推 mapper
                    # 输出以排查 45°/s 限速延迟（--live 已在上方硬拒绝）。
                    if preview_pusher is not None:
                        preview_allowed = (ALLOWED_SERVO_IDS if args.live
                                           else PREVIEW_ALLOWED_SERVO_IDS)
                        preview_src = (mapping["targets"]
                                       if (args.preview_fast and not args.live)
                                       else sres.targets)
                        for sid_raw, val in (preview_src or {}).items():
                            sid = int(sid_raw)
                            if val is not None and sid in preview_allowed:
                                preview_last[sid] = int(val)
                        preview_payload = {
                            "targets": {
                                str(sid): int(tick)
                                for sid, tick in sorted(preview_last.items())
                                if sid in preview_allowed},
                            "live": bool(args.live),
                            "mode": ("sim" if sim
                                     else ("video" if args.video else "camera")),
                            "source": source_label,
                            "holding": bool(sres.holding),
                            "tripped": bool(sres.tripped),
                            "preview_fast": bool(args.preview_fast and not args.live),
                            "ts": float(ts),
                        }
                        if fusion is not None and not args.live:
                            preview_payload["virtual_joints"] = \
                                fusion.virtual_joints()
                        preview_pusher.submit(preview_payload)

                    # ---- 中立位采集 ----
                    if collector is not None:
                        collector.add(mapping["details"], ts)
                        if collector.done(ts):
                            base_cfg, mapper = _finish_neutral(
                                collector, args, base_cfg, cfg)
                            collector = None

                    # ---- 记录 ----
                    if recorder is not None:
                        recorder.write(frame_no, ts, pose is not None,
                                       mapping, sres,
                                       neutral_capture=collector is not None)

                    # ---- 画面 ----
                    fps_now = _fps(fps_times, ts)
                    if display:
                        renderer.draw_skeleton_frame(frame, pose)
                        extra = _extra_lines(collector, ts, live_sender)
                        overlay.draw(frame, mapping, sres,
                                     source_label=source_label,
                                     pose_ok=pose is not None,
                                     fps=fps_now,
                                     extra_lines=extra,
                                     mode_label=mode_label)

                    # ---- 控制台 ----
                    if args.log_interval > 0 and ts - last_log >= args.log_interval:
                        last_log = ts
                        _log_line(ts, pose, mapping, sres, live_sender,
                                  fps=fps_now, fusion=fusion)

                    # ---- 窗口/按键 ----
                    if display:
                        cv2.imshow(window, frame)
                        key = cv2.waitKey(1) & 0xFF
                        if key == 27 or key == ord("q"):
                            break
                        if key == ord("n"):
                            if fusion is not None:
                                fusion.start_zero_collection(
                                    ts, FUSION_RECAL_ZERO_S)
                                print("[fusion-3d] 按 n：重新开始 1.5s "
                                      "垂臂零位标定", flush=True)
                            if collector is None:
                                collector = NeutralCollector(
                                    args.neutral_seconds,
                                    args.neutral_min_samples)
                                collector.start(ts)
                                print(f"[neutral] 开始采集 {args.neutral_seconds:g}s："
                                      "站正、双臂自然下垂、肘微屈", flush=True)
                            else:
                                print("[neutral] 已经在采集，按 c 可取消", flush=True)
                        elif key == ord("c") and collector is not None:
                            collector = None
                            print("[neutral] 已取消，未写回配置", flush=True)
                        elif key == ord("r"):
                            mapper.reset()
                            safety.reset()
                            seeded = False
                            sim_index = 0
                            sim_t0 = time.perf_counter()
                            print("[mimic] 平滑/安全状态已重置", flush=True)
                        elif key == ord("s") and args.snapshot:
                            cv2.imwrite(args.snapshot, frame)
                            print(f"[snapshot] 已存 {args.snapshot}", flush=True)

                    if args.max_frames is not None and frame_no + 1 >= args.max_frames:
                        break
                    frame_no += 1
        except RuntimeError as exc:
            # FrameSource.open() 失败时抛的；补一句怎么查编号
            print(f"[mimic] 数据源打开失败：{exc}")
            if not args.video and not sim:
                print("[mimic] 先跑 `python main_mimic_demo.py --list-cameras` "
                      "看有哪些编号，再用 --camera 指定")
            return
    finally:
        if live_sender is not None:
            live_sender.stop()
        if preview_pusher is not None:
            preview_pusher.stop()
        # live 退出回位：把机器人缓慢送回起始位并保持扭矩（不自动失能）
        if args.live and link is not None:
            if use_stream:
                if args.park_on_exit:
                    if not safety.tripped and live_positions:
                        try:
                            print("[mimic] 退出回位：TCP park 回起始位"
                                  "（控制盒本地限速，保持扭矩不失能）...", flush=True)
                            res = link.park(
                                {int(k): int(v)
                                 for k, v in live_positions.items()},
                                timeout_s=30.0)
                            print("[mimic] 回位结果："
                                  + json.dumps(res, ensure_ascii=False), flush=True)
                        except Exception as exc:
                            print(f"[mimic] 回位失败：{exc}", flush=True)
                    else:
                        print("[mimic] safety 已熔断或缺少起始位，跳过自动回位",
                              flush=True)
                try:
                    _pc_stats = {
                        "live_sent_total": getattr(live_sender, "sent_total", None),
                        "live_fail_total": getattr(live_sender, "fail_total", None),
                        "live_last_error": getattr(live_sender, "last_error", None),
                        "udp_sent": getattr(link, "udp_sent", None),
                        "udp_bytes": getattr(link, "udp_bytes", None),
                        "udp_errors": getattr(link, "udp_errors", None),
                        "udp_last_error": getattr(link, "last_udp_error", None),
                    }
                    print("[mimic] PC 端推流统计："
                          + json.dumps(_pc_stats, ensure_ascii=False), flush=True)
                    srv_stat = link.status()
                    _srv_brief = {
                        "status": {k: srv_stat.get(k) for k in (
                            "ok", "connected", "tripped",
                            "consecutive_errors", "enabled",
                            "writes_attempted", "writes_total",
                            "writes_failed", "write_status", "read_status",
                            "reads_total", "read_retries",
                            "read_retry_success", "holding",
                            "stream_active")},
                        "udp": srv_stat.get("udp"),
                        "loop": srv_stat.get("loop"),
                        "park": srv_stat.get("park"),
                    }
                    print("[mimic] 控制盒统计（关闭前）："
                          + json.dumps(_srv_brief, ensure_ascii=False), flush=True)
                except Exception as exc:
                    print(f"[mimic] 读取控制盒统计失败：{exc}", flush=True)
                shutdown_ok = False
                try:
                    print("[mimic] 关闭控制盒串口服务（shutdown，不失能）...",
                          flush=True)
                    shutdown_res = link.shutdown_server()
                    shutdown_ok = bool((shutdown_res or {}).get("ok"))
                    print("[mimic] shutdown："
                          + json.dumps(shutdown_res, ensure_ascii=False),
                          flush=True)
                except Exception as exc:
                    print(f"[mimic] shutdown 失败：{exc}", flush=True)
                try:
                    link.close()
                except Exception:
                    pass
                cleanup = _cleanup_remote_tmp(args, shutdown_ok)
                print("[mimic] 控制盒 /tmp 清理："
                      + json.dumps(cleanup, ensure_ascii=False), flush=True)
            elif args.park_on_exit:
                neutral = _seed_targets(cfg)
                if neutral:
                    try:
                        print("[mimic] 退出回位：发送中立目标 ...", flush=True)
                        res = link.send_targets(neutral,
                                                ramp_ms=args.park_ramp_ms,
                                                steps=20)
                        if res.ok:
                            print("[mimic] 回位完成", flush=True)
                        else:
                            print(f"[mimic] 回位失败：{res.error}", flush=True)
                    except Exception as exc:
                        print(f"[mimic] 回位失败：{exc}", flush=True)
        if recorder is not None:
            recorder.close()
            print(f"[record] 已写 {recorder.rows} 行 → {recorder.path}")
        if sim_stats is not None:
            print("[sim] ==== SUMMARY ====", flush=True)
            print(json.dumps(sim_stats.summary(preview_pusher),
                             ensure_ascii=False, indent=2), flush=True)
        if display and cv2 is not None:
            cv2.destroyAllWindows()


def _finish_neutral(collector: NeutralCollector, args, base_cfg: dict,
                    cfg: dict):
    """收尾：中位数写回配置 → 重建 mapper。返回 (新 base_cfg, 新 mapper)。"""
    names = {int(j["servo_id"]): joint_label(j["servo_id"])
             for j in cfg["joints"]}
    print("[neutral] 采集结果：")
    print(collector.report(names))

    new_cfg, applied, skipped = collector.apply(base_cfg)
    if not applied:
        print("[neutral] 没有关节达到最少样本数，**未写回**配置文件")
        return base_cfg, MimicMapper(cfg)

    save_config(args.config, new_cfg)
    # 把中立位同步到本次运行的 cfg（保留 CLI 覆盖的平滑参数）
    for joint in cfg["joints"]:
        updated = get_joint(new_cfg, int(joint["servo_id"]))
        if updated is not None:
            joint["human_neutral"] = updated["human_neutral"]

    for sid, value in sorted(applied.items()):
        print(f"  {names.get(sid, sid):<7} human_neutral = {value:+.2f}deg")
    for sid, why in sorted(skipped.items()):
        print(f"  {names.get(sid, sid):<7} 跳过（{why}）")
    print(f"[neutral] 已写回 {args.config}（只改 human_neutral）")
    return new_cfg, MimicMapper(cfg)


def _fps(times: list, ts: float, window: int = 30) -> float:
    """最近 N 帧的平均帧率（视频回放时就是文件 fps）。"""
    times.append(ts)
    if len(times) > window:
        del times[:-window]
    if len(times) < 2:
        return 0.0
    span = times[-1] - times[0]
    return (len(times) - 1) / span if span > 1e-6 else 0.0


def _extra_lines(collector, ts: float, live_sender=None) -> list:
    lines = []
    if collector is not None:
        elapsed = collector.progress(ts) * collector.duration_s
        counts = collector.counts()
        parts = [f"{joint_label(sid)}:{info['n']}"
                 for sid, info in sorted(counts.items())]
        lines.append(f"NEUTRAL {elapsed:.1f}/{collector.duration_s:.1f}s  "
                     + (" ".join(parts) if parts else "no samples yet"))
    if live_sender is not None:
        lines.append(live_sender.status_line())
    return lines


def _debug68_line(ts: float, pose, mapping: dict, cfg: dict) -> None:
    """--debug-68：每 0.5s 只打印 #6/#8 的 human→neutral→delta→tick。"""
    parts = []
    for sid in (6, 8):
        d = (mapping.get("details") or {}).get(sid) or {}
        jc = get_joint(cfg, sid) or {}
        neutral = jc.get("human_neutral")
        sign = jc.get("sign")
        ha = d.get("human_angle")
        delta = d.get("delta")
        deg = d.get("robot_deg")
        tick = d.get("tick")
        neutral_s = "--" if neutral is None else f"{float(neutral):+.2f}"
        ha_s = "--" if ha is None else f"{float(ha):+.1f}"
        delta_s = "--" if delta is None else f"{float(delta):+.1f}"
        deg_s = "--" if deg is None else f"{float(deg):+.1f}"
        tick_s = "--" if tick is None else f"{int(tick)}"
        sign_s = f"{int(sign):+d}" if sign is not None else "--"
        flags = []
        if d.get("reason"):
            flags.append(str(d["reason"]))
        if d.get("clamped"):
            flags.append("CLAMP")
        flag_s = ("/" + ",".join(flags)) if flags else ""
        parts.append(
            f"{joint_label(sid)} human={ha_s} neutral={neutral_s} "
            f"delta={delta_s} sign={sign_s} -> deg={deg_s} tick={tick_s}{flag_s}")
    print(f"[dbg68] t={ts:8.2f}s pose={'OK' if pose is not None else 'NONE'} | "
          + " | ".join(parts), flush=True)


def _log_line(ts: float, pose, mapping: dict, sres, live_sender=None,
              fps: Optional[float] = None, fusion=None) -> None:
    parts = []
    for sid, detail in mapping["details"].items():
        if not detail.get("enabled"):
            continue
        human = "--" if detail.get("human_angle") is None else \
            f"{detail['human_angle']:+.1f}"
        tick = "--" if detail.get("tick") is None else str(detail["tick"])
        flags = []
        if detail.get("reason"):
            flags.append(detail["reason"])
        if sres.rate_limited.get(int(sid)):
            flags.append("RATE")
        flag = ("/" + ",".join(flags)) if flags else ""
        parts.append(f"{joint_label(sid)}={human}deg->{tick}{flag}")
    if fusion is not None:
        parts.append(fusion.log_text())
    state = "OK" if pose is not None else "NONE"
    if sres.tripped:
        state += " TRIPPED"
    elif sres.holding:
        state += " HOLD"
    live = ""
    if live_sender is not None:
        live = f"  {live_sender.status_line()}"
    fps_txt = "" if fps is None else f" fps={fps:4.1f}"
    print(f"[mimic] t={ts:7.1f}s{fps_txt} pose={state} " + " ".join(parts)
          + live, flush=True)


def _print_startup(args, cfg: dict, source_label: str,
                   live_positions: dict = None, live_status: dict = None) -> None:
    g = cfg["global"]
    if args.live:
        if getattr(args, "host", None):
            print("[mimic] 阶段 4：**LIVE（无线直连 StreamLink）** —— "
                  "safety 允许的 tick 经 UDP 推流到机器人")
            serial = (live_status or {}).get("serial")
            print(f"[mimic] 控制盒：{args.host}:{args.robot_port}"
                  f"（UDP {args.udp_port}）"
                  + (f"，serial={serial}" if serial else "")
                  + f"；下发上限 {args.live_hz:g}Hz；控制盒本地 50Hz 平滑限速")
        else:
            print("[mimic] 阶段 4：**LIVE** —— safety 允许的 tick 会经桥接下发到机器人")
            extra = ""
            if live_status:
                extra = (f"（serial={live_status.get('serial')}）"
                         if live_status.get("serial") else "")
            print(f"[mimic] 桥接：{args.bridge}{extra}；"
                  f"下发上限 {args.live_hz:g}Hz（优先批量写，桥接约 0.8s/次）")
            if args.ramp_ms > 0:
                print(f"[mimic] 插值：ramp {args.ramp_ms}ms / {args.ramp_steps} 步"
                      "（目标铺成连续轨迹）")
            else:
                print("[mimic] 插值：关闭（--ramp-ms 0；机器人会一步到位）")
    else:
        print("[mimic] 阶段 2/3：**dry-run** —— 只算目标和限幅，不发任何指令")
    print(f"[mimic] 配置：{args.config}")
    if source_label == "sim":
        _preset = getattr(args, "sim_preset", "default")
        _dur = float(getattr(args, "_sim_total", 22.0))
        print(f"[mimic] 数据源：sim（无摄像头模拟骨架 预设={_preset} "
              f"{getattr(args, 'sim_hz', 25.0):g}Hz，{_dur:g}s"
              f"{'循环' if getattr(args, 'sim_loop', False) else '单次'}）")
    else:
        print(f"[mimic] 数据源：{source_label}；机位：{cfg.get('mount', 'unknown')}")
    if getattr(args, "side_view", None) and not getattr(args, "sim", False):
        print(f"[mimic] 侧视：{args.side_view}（读最新 side_*.json，"
              f"超时 {args.side_timeout:g}s；先启动 `python mimic_side.py`）")
    names = ", ".join(f"{j['name']}({j['servo_id']})" for j in cfg["joints"]
                      if j["enabled"])
    print(f"[mimic] 启用关节：{names}")
    if args.live:
        print(f"[mimic] 有效白名单：{sorted(set(g['whitelist']) & ALLOWED_SERVO_IDS)}"
              f"（硬编码 {sorted(ALLOWED_SERVO_IDS)} 的子集）")
    else:
        print(f"[mimic] 纯 3D 预览白名单（非 --live）："
              f"{sorted(PREVIEW_ALLOWED_SERVO_IDS)}"
              f"（严禁 #1 与下肢 #19-30）")
    uncal = [j["name"] for j in cfg["joints"]
             if j["enabled"] and not j.get("calibrated")]
    if uncal:
        print(f"[mimic] 尚未标定：{'、'.join(uncal)}"
              "（sign/neutral/scale 是占位值，tick 只用于看趋势）")
    if args.live and live_positions:
        print("[mimic] 限速起点（回读真值）：")
        for joint in cfg["joints"]:
            sid = int(joint["servo_id"])
            if not joint["enabled"]:
                continue
            raw = live_positions.get(sid)
            neutral = joint.get("robot_neutral_tick")
            delta = ("--" if raw is None or neutral is None
                     else f"{raw - int(neutral):+d}tick")
            print(f"    {joint['name']:<7} raw={raw}  neutral={neutral}  "
                  f"差 {delta}")
    if args.live:
        _step = min(float(g["max_step_deg"]), HARD_MAX_STEP_DEG)
        _speed = min(float(g["max_speed_deg_s"]), HARD_MAX_SPEED_DEG_S)
        print(f"[mimic] 安全：tick {g['tick_min']}-{g['tick_max']}，"
              f"单帧 {_step:g}°，{_speed:g}°/s，看门狗 {g['watchdog_s']:g}s")
    else:
        print(f"[mimic] 安全（纯 3D 预览）：tick {g['tick_min']}-{g['tick_max']}，"
              f"单帧 {PREVIEW_MAX_STEP_DEG:g}°，{PREVIEW_MAX_SPEED_DEG_S:g}°/s，"
              f"看门狗 {g['watchdog_s']:g}s")
    print(f"[mimic] 按键：n=采集中立位 {args.neutral_seconds:g}s  "
          f"r=重置  s=快照  q/ESC=退出"
          + ("  （--no-display：无按键）" if args.no_display else ""))


# ---------------------------------------------------------------------------
# 自测：合成 schema 把 mapper → safety → overlay/CSV/中立位 走一遍
# ---------------------------------------------------------------------------

def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def _synthetic_schema(px: dict, size: tuple = (640, 480)) -> dict:
    w, h = size
    landmarks = [(0.5, 0.5, 0.0, 0.0) for _ in range(17)]
    for pid, (x, y) in px.items():
        landmarks[pid] = (x / w, y / h, 0.0, 1.0)
    return human_adapter({"landmarks": landmarks, "image_size": size})


def selftest() -> None:
    import tempfile
    import numpy as np

    cfg = copy.deepcopy(load_config(str(SCRIPT_DIR / "mimic_config.json")))
    # 自测不依赖用户当前采集的 human_neutral / 标定 sign（它们会被 n 键和
    # calibrate_robot 改写）；固定成一组已知值，断言才稳定。
    # 13 号左肩：2026-12 真机实测 +tick 向前抬 → 侧视前抬为负角，故 sign=-1。
    test_signs = {3: 1, 8: -1, 6: 1, 13: -1, 14: 1}
    # 自测固定 6°/45°/s，避免用户把实拍速度调高后断言跟着变
    cfg["global"]["max_step_deg"] = 6.0
    cfg["global"]["max_speed_deg_s"] = 45.0
    for joint in cfg["joints"]:
        joint["human_neutral"] = 0.0
        joint["max_step_deg"] = 6.0
        joint["max_speed_deg_s"] = 45.0
        sid = int(joint["servo_id"])
        if sid in test_signs:
            joint["sign"] = test_signs[sid]
    mapper = MimicMapper(cfg)
    safety = build_safety(cfg)
    seed = _seed_targets(cfg)
    _assert(len(seed) == 5 and 14 in seed,
            f"expected 5 seeded joints (incl #14), got {seed}")
    neutral = {3: 1981, 6: 2138, 8: 2133, 13: 1178}

    # 正对镜头：人的左肩在画面右；双臂外展到水平、肘伸直
    px = {5: (400, 100), 6: (240, 100), 7: (520, 100), 8: (120, 100),
          9: (620, 100), 10: (20, 100)}
    # 侧视：左臂向前抬 90°（侧视里向前为负角），供 13 号 flexion 源
    side = {"online": True, "arms": {
        "L": {"valid_arm": True, "abduction_signed": -90.0,
              "reason_arm": None, "valid_elbow": True, "elbow_flex": 0.0,
              "reason_elbow": None},
        "R": {"valid_arm": True, "abduction_signed": 0.0,
              "reason_arm": None, "valid_elbow": True, "elbow_flex": 0.0,
              "reason_elbow": None},
    }}
    mapping = mapper.update(_synthetic_schema(px), (640, 480), now=0.0,
                            side_measures=side)

    # 左肩前抬 13：侧视左臂向前抬 90°（前抬为负角 -90°）× sign=-1 → +90°，
    #               clamp 到 +40° → 1178 + 455 = 1633（+tick = 向前抬）
    # 右肩外展 6 ：-90° × sign=+1，clamp 到 -40° → 2138 - 455 = 1683
    _assert(mapping["targets"][13] == 1633, f"L flex tick={mapping['targets'][13]}")
    _assert(mapping["targets"][6] == 1683, f"R abd tick={mapping['targets'][6]}")
    _assert(mapping["targets"][3] == 1981, f"L elbow tick={mapping['targets'][3]}")
    _assert(mapping["targets"][8] == 2133, f"R elbow tick={mapping['targets'][8]}")
    _assert(mapping["targets"][14] == 1796,
            f"#14 side R neutral tick={mapping['targets'][14]}")
    _assert(mapping["details"][13]["clamped"], "shoulder should be angle-clamped")

    # safety：seed 在 -1s，第一次下发被 6°/帧 限住（13 号从 1178 向上抬）
    safety.seed_current(seed, now=-1.0)
    res = safety.update(mapping["targets"], now=0.0, data_valid=True)
    _assert(res.targets[13] == neutral[13] + int(round(6.0 * 11.375)),
            f"safety step-limited tick={res.targets[13]}")
    _assert(res.rate_limited[13], "rate_limited flag")

    # 看门狗：0.6s 无有效数据 → holding
    res_hold = safety.update(mapping["targets"], now=0.7, data_valid=False)
    _assert(res_hold.holding and not res_hold.targets, "watchdog should hold")

    # 没人 → 全 None
    empty = mapper.update(human_adapter(None), (640, 480), now=1.0)
    _assert(all(v is None for v in empty["targets"].values()),
            "no pose must map to None")
    _assert(all(d["reason"] == "no_pose" for d in empty["details"].values()
                if d["enabled"]), "no pose reason")

    # overlay / CSV 录像器依赖 cv2；当前纯标准库环境没有 cv2 时跳过这两项绘制/IO 检查
    try:
        import cv2 as _selftest_cv2  # noqa: F401
        _has_cv2 = True
    except ImportError:
        _has_cv2 = False
        print("  [selftest] cv2 不可用，跳过 overlay / CSV 录像器检查")

    if _has_cv2:
        # overlay 能画（不校验像素内容，只要求不抛异常）
        from mimic_overlay import MimicOverlay
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        MimicOverlay().draw(frame, mapping, res, source_label="selftest",
                            pose_ok=True, fps=30.0,
                            extra_lines=["NEUTRAL 1.0/5.0s  L-shAbd:30"])
        _assert(int(frame.sum()) > 0, "overlay drew nothing")

    with tempfile.TemporaryDirectory() as td:
        if _has_cv2:
            # CSV：一行 = 一帧 × 一个关节
            from mimic_io import CsvRecorder
            cpath = str(Path(td) / "log.csv")
            with CsvRecorder(cpath) as rec:
                rec.write(0, 0.0, True, mapping, res)
            import csv
            with open(cpath, newline="", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            _assert(len(rows) == len(cfg["joints"]), f"csv rows={len(rows)}")
            _assert(rows[0]["safety_tick"] != "",
                    "safety tick should be recorded")

        # 中立位采集 → 写回 human_neutral → 保存/加载
        collector = NeutralCollector(duration_s=1.0, min_samples=10)
        collector.start(0.0)
        for i in range(20):
            collector.add(mapping["details"], now=i * 0.05)
        _assert(collector.done(1.0), "collector should finish")
        new_cfg, applied, skipped = collector.apply(cfg)
        _assert(set(applied) == {3, 6, 8, 13, 14}, f"applied={applied}")
        _assert(abs(applied[13] + 90.0) < 0.1, f"L flex neutral={applied[13]}")
        _assert(abs(applied[6] + 90.0) < 0.1, f"R abd neutral={applied[6]}")
        _assert(abs(applied[3]) < 0.1, f"L elbow neutral={applied[3]}")
        _assert(abs(applied[8]) < 0.1, f"R elbow neutral={applied[8]}")
        _assert(abs(applied[14]) < 0.1, f"R flex neutral={applied[14]}")
        out_path = str(Path(td) / "cfg.json")
        save_config(out_path, new_cfg)
        back = load_config(out_path)
        _assert(abs(get_joint(back, 13)["human_neutral"] + 90.0) < 0.1,
                "human_neutral should survive save/load")

    # ---- 阶段 4 软件侧：--live 的硬闸与发送节流 ----
    from robot_link import LinkResult

    class _FakeLink:
        def __init__(self, positions=None, connected=True, level="safe"):
            self.positions = (positions if positions is not None
                              else dict(neutral))
            self.connected = connected
            self.level = level
            self.batches = []

        def status(self):
            return {"connected": self.connected, "serial": "FAKE"}

        def read_pose(self, fast=True):
            return {
                "ok": True,
                "joints": {str(sid): {"online": True, "raw": tick}
                           for sid, tick in self.positions.items()},
                "safety": {"level": self.level},
            }

        def send_targets(self, targets, ramp_ms=0, steps=1):
            self.batches.append(dict(targets))
            self.last_ramp = (ramp_ms, steps)
            return LinkResult(ok=True, sent=dict(targets), elapsed_s=0.001)

    # 1) 未标定配置必须拒绝 --live（模板本身已标定，这里构造一份未标定的）
    cal_base, _dropped_live = _filter_live_cfg(cfg)
    _assert(all(int(j["servo_id"]) in ALLOWED_SERVO_IDS
                for j in cal_base["joints"] if j["enabled"]),
            "--live filter must keep only {3,6,8,13}")
    uncal = copy.deepcopy(cal_base)
    for joint in uncal["joints"]:
        joint["calibrated"] = False
    try:
        preflight_live(uncal, _FakeLink())
    except LivePreflightError as exc:
        _assert("未标定" in str(exc), f"unexpected message: {exc}")
    else:
        raise AssertionError("uncalibrated config must be rejected by --live")

    # 2) 已标定配置通过，并把回读位置作为限速起点
    cal = copy.deepcopy(cal_base)
    info = preflight_live(cal, _FakeLink())
    _assert(info["positions"] == neutral,
            f"positions={info['positions']}")
    _assert(info["status"]["serial"] == "FAKE", "status should be passed through")

    # 3) 当前姿态 danger / 关键关节回读不到 → 拒绝
    for bad, needle in ((_FakeLink(level="danger"), "danger"),
                        (_FakeLink(positions={3: 1981, 6: 2138, 8: 2133}),
                         "回读不到")):
        try:
            preflight_live(cal, bad)
        except LivePreflightError as exc:
            _assert(needle in str(exc), f"expected {needle!r} in {exc}")
        else:
            raise AssertionError(f"preflight should reject: {needle}")

    # 4) LiveSender：按频率上限节流，并把成功回报给 safety
    link = _FakeLink()
    gov = build_safety(cal)
    gov.seed_current(neutral, now=0.0)
    sender = LiveSender(link, gov, hz=10.0)
    _assert(sender.due(0.0), "first send should be due")
    small = {3: 2050, 6: 2138, 8: 2133, 13: 1178}
    sres = gov.update(small, now=0.0)
    _assert(sender.send(sres, 0.0) is not None, "first send should pass")
    _assert(not sender.due(0.05), "rate limit should skip")
    _assert(len(link.batches) == 1, f"batches={link.batches}")
    _assert(sender.due(0.11), "send should resume after period")
    sres = gov.update(small, now=0.11)
    _assert(sender.send(sres, 0.11) is not None, "second send should pass")
    _assert(gov.consecutive_errors == 0, "successful send should not count errors")

    # 4b) 25Hz 节拍抖动容差：38ms（略早于 40ms）仍应判 due，25ms 不应
    sender_j = LiveSender(_FakeLink(), gov, hz=25.0)
    sender_j.last_send = 1.0
    _assert(not sender_j.due(1.025), "25Hz should not fire at 25ms")
    _assert(sender_j.due(1.038), "25Hz should tolerate 2ms frame jitter")
    _assert(sender_j.due(1.040), "25Hz should fire at exact period")

    # 5) 4Hz 下发时 safety 的 dt 是 0.25s：限速取 min(6°, 45°/s×0.25s) = 6°，
    #    不能因为是"一帧"就只走 45°/s×1/30 的 1.5°
    gov4 = build_safety(cal)
    gov4.seed_current(neutral, now=0.0)
    sres4 = gov4.update({3: 2500, 6: 2138, 8: 2133, 13: 1178}, now=0.25)
    _assert(sres4.targets[3] == neutral[3] + int(round(6.0 * 11.375)),
            f"4Hz step should be 6deg, got {sres4.targets[3]}")

    # 6) 后台发送线程：submit 后不阻塞主线程，poll 能取回结果
    gov_t = build_safety(cal)
    gov_t.seed_current(neutral, now=0.0)
    link_t = _FakeLink()
    sender_t = LiveSender(link_t, gov_t, hz=10.0, threaded=True)
    sender_t.start()
    sres_t = gov_t.update(small, now=0.0)
    _assert(sender_t.submit(sres_t, 0.0), "submit should be accepted")
    deadline = time.monotonic() + 1.0
    while sender_t.busy() and time.monotonic() < deadline:
        time.sleep(0.005)
    res_t = sender_t.poll()
    _assert(res_t is not None and res_t.ok, f"threaded result={res_t}")
    _assert(len(link_t.batches) == 1, f"threaded batches={link_t.batches}")
    sender_t.stop()

    # 7) ramp 参数透传到 send_targets
    link_r = _FakeLink()
    gov_r = build_safety(cal)
    gov_r.seed_current(neutral, now=0.0)
    sender_r = LiveSender(link_r, gov_r, hz=10.0, ramp_ms=800, ramp_steps=8)
    sres_r = gov_r.update(small, now=0.0)
    _assert(sender_r.send(sres_r, 0.0) is not None, "ramp send should pass")
    _assert(link_r.last_ramp == (800, 8), f"ramp={link_r.last_ramp}")

    # ---- 8) --fusion-3d 参数 / --live 拒绝 / 目标公式 / 零位标定 ----
    parser = build_parser()
    a0 = parser.parse_args([])
    _assert(a0.fusion_3d is False and a0.fusion_flip_front is False
            and a0.fusion_flip_side is False, "fusion 参数默认必须关闭")
    a1 = parser.parse_args(["--fusion-3d", "--fusion-flip-front",
                            "--fusion-flip-side"])
    _assert(a1.fusion_3d and a1.fusion_flip_front and a1.fusion_flip_side,
            "fusion 参数解析失败")
    _old_argv = list(sys.argv)
    try:
        sys.argv = ["main_mimic_demo.py", "--fusion-3d", "--live"]
        try:
            main()
        except SystemExit as exc:
            _assert(int(exc.code) == 2, f"--fusion-3d --live code={exc.code}")
        else:
            raise AssertionError("--fusion-3d --live 必须拒绝退出码 2")
    finally:
        sys.argv = _old_argv

    empty_mapping = {"measures": {"arms": {"L": {"valid_arm": False},
                                           "R": {"valid_arm": False}}}}
    side_fwd = {"online": True, "arms": {
        "L": {"vec_valid": True, "dz_s": -1.0, "dy_s": 0.0},
        "R": {"vec_valid": True, "dz_s": -1.0, "dy_s": 0.0},
    }}
    drv = FusionPreviewDriver()
    drv.update(empty_mapping, None, (640, 480), side_fwd, ts=0.0)
    t = drv.targets()
    _assert(t[13] == 1178 + int(round(90.0 * TICKS_PER_DEG)),
            f"F3D #13 forward tick={t[13]}")
    _assert(t[14] == 1796 - int(round((90.0 - R_PITCH_DEFAULT_OFFSET_DEG)
                                      * TICKS_PER_DEG)),
            f"F3D #14 forward tick={t[14]}")
    _assert(t[6] == 2138, f"F3D #6 neutral tick={t[6]}")
    _assert("F3D L_pitch=+90.0" in drv.log_text()
            and "L_roll=-22.5" in drv.log_text()
            and "R_pitch=+74.5" in drv.log_text()
            and "zero=default" in drv.log_text(), drv.log_text())

    # 正面右臂向画面左（人右外展）→ roll_out_R=+90 → #6 = 2138-40*11.375
    px_abd = {5: (200, 100), 7: (200, 220), 9: (200, 340),
              6: (400, 100), 8: (300, 100), 10: (200, 100),
              11: (200, 272), 12: (400, 272)}
    schema_abd = _synthetic_schema(px_abd)
    meas_abd = HumanMeasurement().update(schema_abd, (640, 480))
    drv6 = FusionPreviewDriver()
    drv6.update({"measures": meas_abd}, schema_abd, (640, 480), None, ts=0.0)
    _assert(drv6.targets()[6] == 2138 - int(round(90.0 * TICKS_PER_DEG)),
            f"F3D #6 roll tick={drv6.targets()[6]}")
    # --fusion-flip-front 取反：同一画面变成向内 → clamp(-20) → #6 反向
    drv6f = FusionPreviewDriver(flip_front=True)
    drv6f.update({"measures": meas_abd}, schema_abd, (640, 480), None, ts=0.0)
    _assert(drv6f.targets()[6] == 2138 + int(round(20.0 * TICKS_PER_DEG)),
            f"F3D flip-front #6 tick={drv6f.targets()[6]}")
    # --fusion-flip-side 取反：前举 dz 变负 → pitch=-90 → clamp(-60) → #14 反向
    drvs = FusionPreviewDriver(flip_side=True)
    drvs.update(empty_mapping, None, (640, 480), side_fwd, ts=0.0)
    _assert(drvs.targets()[14] == 1796 + int(round(60.0 * TICKS_PER_DEG)),
            f"F3D flip-side #14 tick={drvs.targets()[14]}")

    # 默认零位：启动不自动标定，R_zero=I，日志 zero=default
    px_hang = {5: (200, 100), 7: (200, 220), 9: (200, 340),
               6: (400, 100), 8: (400, 220), 10: (400, 340),
               11: (200, 307), 12: (400, 307)}
    schema_hang = _synthetic_schema(px_hang)
    meas_hang = HumanMeasurement().update(schema_hang, (640, 480))
    side_bias = {"online": True, "arms": {
        "L": {"vec_valid": True, "dz_s": math.sin(math.radians(30.0)),
              "dy_s": -math.cos(math.radians(30.0))},
        "R": {"vec_valid": True, "dz_s": math.sin(math.radians(30.0)),
              "dy_s": -math.cos(math.radians(30.0))},
    }}
    drvz = FusionPreviewDriver()
    for ts_z in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5):
        drvz.update({"measures": meas_hang}, schema_hang, (640, 480),
                    side_bias, ts=ts_z)
    _assert(drvz.zero_status == "default"
            and drvz.zero_calibrated == {"L": False, "R": False},
            f"zero={drvz.zero_status} {drvz.zero_calibrated}")
    _assert("zero=default" in drvz.log_text(), drvz.log_text())
    # R_zero=I：侧视 -30° 偏置仍存在（未自动做零点补偿）
    _assert(abs(drvz.last_out["L"]["pitch_deg"]) > 5.0,
            f"default pitch should keep raw bias, "
            f"got {drvz.last_out['L']['pitch_deg']}")

    # 保留 n 键手动触发 1.5s 重新标定：满 1.5s 后 calibrating → ok
    drvz.start_zero_collection(3.0, FUSION_RECAL_ZERO_S)
    _assert(drvz.zero_status == "calibrating", drvz.zero_status)
    drvz.update({"measures": meas_hang}, schema_hang, (640, 480),
                side_bias, ts=3.5)
    _assert(drvz.zero_status == "calibrating", drvz.zero_status)
    drvz.update({"measures": meas_hang}, schema_hang, (640, 480),
                side_bias, ts=4.0)
    _assert(drvz.zero_status == "calibrating", drvz.zero_status)
    drvz.update({"measures": meas_hang}, schema_hang, (640, 480),
                side_bias, ts=4.5)
    _assert(drvz.zero_status == "ok"
            and drvz.zero_calibrated == {"L": True, "R": True},
            f"manual zero={drvz.zero_status} {drvz.zero_calibrated}")
    _assert(abs(drvz.last_out["L"]["pitch_deg"]) < 0.5
            and abs(drvz.last_out["R"]["pitch_deg"]) < 0.5,
            f"zero pitch L={drvz.last_out['L']['pitch_deg']} "
            f"R={drvz.last_out['R']['pitch_deg']}")
    tz = drvz.targets()
    _assert(tz == {6: 2138, 13: 1178, 14: 1796}, f"zero targets={tz}")
    _assert("zero=ok" in drvz.log_text(), drvz.log_text())

    # 预热（无有效样本）不会触发任何自动标定
    drvw = FusionPreviewDriver()
    for ts_w in (0.0, 0.5, 1.0, 2.0, 3.0):
        drvw.update(empty_mapping, None, (640, 480), None, ts=ts_w)
    drvw.update({"measures": meas_hang}, schema_hang, (640, 480),
                side_bias, ts=5.0)
    _assert(drvw.zero_status == "default" and not drvw._zero_active,
            f"no auto zero: status={drvw.zero_status} "
            f"active={drvw._zero_active}")

    # ---- 8b) 无 pelvis 半身入镜：当帧兜底尺度仍能产出有效样本 ----
    # 两肩有效且肩宽 200px >=15 → L_f = 0.85*200 = 170
    px_half = {5: (200, 100), 6: (400, 100),
               7: (200, 220), 8: (300, 200),
               9: (200, 340), 10: (200, 300)}   # 无 11/12 髋点
    schema_half = _synthetic_schema(px_half)
    meas_half = HumanMeasurement().update(schema_half, (640, 480))
    _assert(_schema_torso_px(schema_half, (640, 480)) is None,
            "half-body should have no torso_px")
    sc_half = _front_arm_scales(schema_half, (640, 480), meas_half)
    _assert(abs(sc_half["L"] - 170.0) < 0.5
            and abs(sc_half["R"] - 170.0) < 0.5, f"scales={sc_half}")
    drv_half = FusionPreviewDriver()
    drv_half.update({"measures": meas_half}, schema_half, (640, 480),
                    None, ts=0.0)
    _assert(not drv_half.last_out["R"]["held"],
            "半身无 pelvis 时右臂应有效")
    _assert(abs(drv_half.last_out["R"]["roll_out_deg"] - 45.0) < 0.5,
            f"half roll={drv_half.last_out['R']['roll_out_deg']}")
    _assert(drv_half.targets()[6] == 2138 - int(round(45.0 * TICKS_PER_DEG)),
            f"half #6 tick={drv_half.targets()[6]}")

    # 肩宽 10px <15 → 退化用当帧该侧上臂像素长（L=120, R=141.4 >=10）
    px_narrow = {5: (300, 100), 6: (310, 100),
                 7: (300, 220), 8: (210, 200),
                 9: (300, 340), 10: (110, 300)}
    schema_narrow = _synthetic_schema(px_narrow)
    meas_narrow = HumanMeasurement().update(schema_narrow, (640, 480))
    width_narrow = _shoulder_width_px(schema_narrow, (640, 480))
    _assert(width_narrow is not None and width_narrow < 15.0,
            f"narrow width={width_narrow}")
    sc_narrow = _front_arm_scales(schema_narrow, (640, 480), meas_narrow)
    _assert(abs(sc_narrow["L"] - 120.0) < 0.5
            and abs(sc_narrow["R"] - math.hypot(100.0, 100.0)) < 0.5,
            f"narrow scales={sc_narrow}")
    drv_narrow = FusionPreviewDriver()
    drv_narrow.update({"measures": meas_narrow}, schema_narrow, (640, 480),
                      None, ts=0.0)
    _assert(not drv_narrow.last_out["R"]["held"],
            "肩宽过小时应退化用上臂像素长")
    _assert(abs(drv_narrow.last_out["R"]["roll_out_deg"] - 45.0) < 0.5,
            f"narrow roll={drv_narrow.last_out['R']['roll_out_deg']}")

    # 肩宽和上臂都 <10px：两视角无效 → held（保持兜底，不引入历史长度）
    px_tiny = {5: (300, 100), 6: (310, 100),
               7: (300, 109), 8: (301, 100),
               9: (300, 200), 10: (200, 100)}
    schema_tiny = _synthetic_schema(px_tiny)
    meas_tiny = HumanMeasurement().update(schema_tiny, (640, 480))
    drv_tiny = FusionPreviewDriver()
    drv_tiny.update({"measures": meas_tiny}, schema_tiny, (640, 480),
                    None, ts=0.0)
    _assert(drv_tiny.last_out["R"]["held"] is True,
            "上臂 <10px 应无效 held")
    _assert(drv_tiny.targets() == {
        6: 2138, 13: 1178,
        14: 1796 + int(round(R_PITCH_DEFAULT_OFFSET_DEG * TICKS_PER_DEG)),
    }, f"tiny targets={drv_tiny.targets()}")

    print("  selftest_main_mimic: OK")


def print_robot_status(args: argparse.Namespace) -> None:
    """`--robot-status`：只读打印桥接 / 姿态 / zero / 配置中立位，不下发。

    这是"机器人到底连上没有"和阶段 3 回读中立位的第一站；不需要摄像头，
    也不会让任何关节动。
    """
    cfg = load_config(args.config)
    # 完整回读（fast=False）实测约 5~6s，状态检查给足超时；不沿用 live 的 3s
    link = RobotLink(args.bridge, max(float(args.bridge_timeout), 10.0))
    status = link.status()
    print(f"[robot] 桥接 {args.bridge}：connected={status.get('connected')} "
          f"serial={status.get('serial')} "
          f"protocol={status.get('protocol')}")
    if not status.get("connected"):
        print("[robot] 机器人未连接：检查 USB、`adb devices`、控制盒供电")
        return

    pose = link.read_pose(fast=False)
    safety = pose.get("safety") or {}
    print(f"[robot] safety：{safety.get('level')} "
          f"online={safety.get('online_count')}/{safety.get('total')}"
          + (f" issues={safety.get('issues')}" if safety.get("issues") else ""))
    zeros = {int(k): int(v) for k, v in (pose.get("zero_values") or {}).items()}
    joints = pose.get("joints") or {}

    print(f"[robot] {'id':>2} {'name':<7}{'on':>3}{'raw':>6}{'angle':>8}"
          f"{'zero':>6}{'neutral':>8}{'raw-zero':>9}  cfg")
    for key in sorted(joints, key=lambda k: int(k)):
        sid = int(key)
        joint = joints[key]
        cfg_joint = get_joint(cfg, sid)
        name = (cfg_joint or {}).get("name", "")
        raw = joint.get("raw")
        zero = zeros.get(sid)
        delta = ("--" if raw is None or zero is None else f"{raw - zero:+d}")
        neutral = (cfg_joint or {}).get("robot_neutral_tick")
        flags = []
        if cfg_joint is not None:
            if cfg_joint.get("enabled"):
                flags.append("enabled")
            if not cfg_joint.get("calibrated"):
                flags.append("UNCAL")
        raw_s = "--" if raw is None else str(raw)
        zero_s = "--" if zero is None else str(zero)
        neutral_s = "--" if neutral is None else str(neutral)
        print(f"[robot] {sid:>2} {name:<7}{'Y' if joint.get('online') else 'N':>3}"
              f"{raw_s:>6}{_fmt_angle(joint.get('angle')):>8}"
              f"{zero_s:>6}{neutral_s:>8}{delta:>9}  "
              + (",".join(flags) if flags else ""))

    print("[robot] 提示：neutral 是 mimic_config.json 里的 robot_neutral_tick"
          "（阶段 3 由 Motion_Reset 后回读写入）；--robot-status 只读，不动机器人")


def _fmt_angle(value) -> str:
    return "--" if value is None else f"{float(value):.1f}"


def main() -> None:
    args = build_parser().parse_args()
    if args.selftest:
        selftest()
        print("main_mimic_demo selftest: ALL PASSED")
        return

    if args.robot_status and args.live:
        print("[mimic] --robot-status 是只读检查，不能和 --live 一起用")
        sys.exit(2)
    if getattr(args, "fusion_3d", False) and args.live:
        print("[mimic] --fusion-3d 仅用于非 --live 的纯 3D 预览；"
              "禁止用于 --live 真机路径，已拒绝")
        sys.exit(2)
    if args.preview_fast and args.live:
        print("[mimic] --preview-fast 仅用于非 --live 的纯 3D 预览；"
              "--live 真机安全限速（6°/帧、45°/s）不可绕过，已拒绝")
        sys.exit(2)
    if args.sim_preset != "default" and not args.sim:
        print("[mimic] --sim-preset 需与 --sim 一起使用")
        sys.exit(2)
    if args.live_hz is not None and args.live_hz <= 0:
        print("[mimic] --live-hz 必须大于 0")
        sys.exit(2)
    if args.sim_hz <= 0:
        print("[mimic] --sim-hz 必须大于 0")
        sys.exit(2)
    if args.robot_timeout <= 0:
        print("[mimic] --robot-timeout 必须大于 0")
        sys.exit(2)
    if args.ramp_ms < 0:
        print("[mimic] --ramp-ms 不能为负")
        sys.exit(2)
    if args.ramp_steps < 1:
        print("[mimic] --ramp-steps 必须 >= 1")
        sys.exit(2)
    if args.park_ramp_ms <= 0:
        print("[mimic] --park-ramp-ms 必须大于 0")
        sys.exit(2)
    if args.bridge_timeout <= 0:
        print("[mimic] --bridge-timeout 必须大于 0")
        sys.exit(2)
    if args.side_timeout <= 0:
        print("[mimic] --side-timeout 必须大于 0")
        sys.exit(2)

    if args.list_cameras is not None:
        from capture import probe_cameras
        print(f"[cameras] 枚举 0..{args.list_cameras - 1}：")
        for row in probe_cameras(args.list_cameras):
            shape = row["shape"]
            size = f"{shape[1]}x{shape[0]}" if shape else "--"
            print(f"  #{row['index']}: {'可用' if row['opened'] else '不可用':<4} {size}")
        print("[cameras] #1 传统上是正对机位、#2 是扩展坞上的 45° 前侧"
              "（换插口会变，看画面确认）")
        return

    if args.robot_status:
        try:
            print_robot_status(args)
        except RobotLinkError as exc:
            print(f"[robot] {exc}")
            sys.exit(2)
        return

    try:
        run_pipeline(args)
    except KeyboardInterrupt:
        print("\n[mimic] 收到 Ctrl+C，已退出", flush=True)
    except LivePreflightError as exc:
        print(f"[mimic] --live 前置检查未通过：{exc}")
        sys.exit(2)
    except RobotLinkError as exc:
        print(f"[mimic] 机器人桥接错误：{exc}")
        sys.exit(2)
    except MimicConfigError as exc:
        print(f"[mimic] 配置错误：{exc}")
        sys.exit(2)


if __name__ == "__main__":
    main()
