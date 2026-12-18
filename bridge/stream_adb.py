#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通过无线 ADB 部署/启停控制盒上的常驻流式服务（仅用 ADB 推脚本和启停）。

纯无线直连架构：运行时不走 adb forward，PC 直接连控制盒局域网 IP：
    python bridge/stream_adb.py --adb <adb> --serial <IP>:5555 --host <IP> start
    python bridge/stream_adb.py --adb <adb> --serial <IP>:5555 --host <IP> status
    python bridge/stream_adb.py --adb <adb> --serial <IP>:5555 --host <IP> stop

start: push stream_server.py + smoother.py 到控制盒 /tmp → setsid -f 后台启动
       （TCP 控制端口 + UDP 目标端口）→ 等直连 status 就绪
stop : 通过直连 TCP shutdown 让服务端关闭串口并退出 → 删除 /tmp 临时文件
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from stream_client import (DEFAULT_HOST, DEFAULT_PORT, DEFAULT_UDP_PORT,  # noqa: E402
                           StreamLink, StreamLinkError)
from stream_server import (DEFAULT_BIND, DEFAULT_LOOP_HZ,  # noqa: E402
                           DEFAULT_SMOOTH_MS)

REMOTE_SCRIPT = "/tmp/figurobot_stream_server.py"
REMOTE_SMOOTHER = "/tmp/smoother.py"
REMOTE_LOG = "/tmp/figurobot_stream_server.log"
DEFAULT_SERIAL_DEV = os.environ.get("FIGUROBOT_SERIAL_DEV", "")


def _adb_cmd(adb: str, serial: str, *args: str, timeout: float = 15.0):
    base = [adb]
    if serial:
        base += ["-s", serial]
    base += list(args)
    return subprocess.run(base, capture_output=True, text=True,
                          encoding="utf-8", errors="replace", timeout=timeout)


def cmd_start(args) -> int:
    for local_name, remote in (("stream_server.py", REMOTE_SCRIPT),
                               ("smoother.py", REMOTE_SMOOTHER)):
        local = os.path.join(HERE, local_name)
        r = _adb_cmd(args.adb, args.serial, "push", local, remote)
        if r.returncode != 0:
            print(json.dumps({"ok": False, "step": "push " + local_name,
                              "stderr": r.stderr.strip()}, ensure_ascii=False))
            return 1
    cand_arg = ""
    cand_ids = str(getattr(args, "candidate_ids", "") or "").strip()
    if cand_ids:
        import re
        if not re.fullmatch(r"[0-9,\s]+", cand_ids):
            print(json.dumps({"ok": False, "step": "args",
                              "error": "bad --candidate-ids"}, ensure_ascii=False))
            return 2
        cand_arg = " --candidate-ids {}".format(cand_ids.replace(" ", ""))
    serial_arg = " --serial {}".format(args.serial_dev) \
        if getattr(args, "serial_dev", "") else ""
    shell_cmd = (
        "setsid -f python3 -u {script} --bind {bind} --port {port} "
        "--group {group}{cand_arg} --udp-port {udp} --loop-hz {loop_hz} --smooth-ms {smooth_ms}"
        "{serial_arg} </dev/null >{log} 2>&1"
    ).format(script=REMOTE_SCRIPT, bind=args.bind, port=int(args.port),
             group=getattr(args, "group", "arm"), cand_arg=cand_arg,
             udp=args.udp_port, loop_hz=args.loop_hz,
             smooth_ms=args.smooth_ms, serial_arg=serial_arg, log=REMOTE_LOG)
    r = _adb_cmd(args.adb, args.serial, "shell", shell_cmd)
    if r.returncode != 0:
        print(json.dumps({"ok": False, "step": "launch",
                          "stderr": r.stderr.strip()}, ensure_ascii=False))
        return 1
    link = StreamLink(args.host, args.port, timeout=1.0,
                      udp_port=args.udp_port)
    deadline = time.monotonic() + float(args.wait)
    last_err = None
    try:
        while time.monotonic() < deadline:
            try:
                st = link.status()
                print(json.dumps({"ok": True, "status": st}, ensure_ascii=False))
                return 0
            except StreamLinkError as exc:
                last_err = str(exc)
                time.sleep(0.2)
    finally:
        link.close()
    log_r = _adb_cmd(args.adb, args.serial, "shell", "cat " + REMOTE_LOG)
    print(json.dumps({"ok": False, "step": "wait_ready", "error": last_err,
                      "device_log": (log_r.stdout or "").strip()[-2000:]},
                     ensure_ascii=False))
    return 1


def cmd_status(args) -> int:
    link = StreamLink(args.host, args.port, timeout=2.0,
                      udp_port=args.udp_port)
    try:
        print(json.dumps(link.status(), ensure_ascii=False, indent=2))
        return 0
    except StreamLinkError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    finally:
        link.close()


def cmd_stop(args) -> int:
    shut = {"ok": False, "note": "server_not_reachable"}
    link = StreamLink(args.host, args.port, timeout=1.5,
                      udp_port=args.udp_port)
    try:
        shut = link.shutdown_server()
    except StreamLinkError as exc:
        shut = {"ok": False, "error": str(exc)}
        _adb_cmd(args.adb, args.serial, "shell",
                 "pkill -f figurobot_stream_server.py 2>/dev/null || true")
    finally:
        link.close()
    time.sleep(0.3)
    _adb_cmd(args.adb, args.serial, "shell",
             "rm -f {0} {1} {2}".format(REMOTE_SCRIPT, REMOTE_SMOOTHER, REMOTE_LOG))
    print(json.dumps({"ok": True, "shutdown": shut}, ensure_ascii=False))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--adb", default=os.environ.get("ADB") or shutil.which("adb") or "adb")
    ap.add_argument("--serial", default=os.environ.get("ANDROID_SERIAL", ""),
                    help="adb 设备序列号（无线为 IP:5555）；留空用唯一设备")
    ap.add_argument("--host", default=os.environ.get("ROBOT_HOST", DEFAULT_HOST),
                    help="运行时直连控制盒的局域网 IP（不走 adb forward）")
    ap.add_argument("--bind", default=DEFAULT_BIND,
                    help="控制盒监听地址（默认 0.0.0.0 供局域网直连）")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    ap.add_argument("--group", choices=("arm", "head", "custom"), default="arm",
                    help="白名单分组：arm={3,6,8,13}，head={1,2,11}，custom=候选 --candidate-ids")
    ap.add_argument("--candidate-ids", default="",
                    help="--group custom 时批准测试的候选 ID，逗号分隔")
    ap.add_argument("--loop-hz", type=float, default=DEFAULT_LOOP_HZ)
    ap.add_argument("--smooth-ms", type=float, default=DEFAULT_SMOOTH_MS,
                    help="临界阻尼平滑 95%% 响应时间（ms）；0 = 关闭本地插值直接透传")
    ap.add_argument("--serial-dev", default=DEFAULT_SERIAL_DEV,
                    help="控制盒上的舵机串口（默认从环境变量 FIGUROBOT_SERIAL_DEV 读取；留空自动匹配 usb-1a86*）")
    ap.add_argument("--wait", type=float, default=5.0)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("start")
    sub.add_parser("status")
    sub.add_parser("stop")
    args = ap.parse_args()
    if args.cmd == "start":
        return cmd_start(args)
    if args.cmd == "status":
        return cmd_status(args)
    if args.cmd == "stop":
        return cmd_stop(args)
    return 2


if __name__ == "__main__":
    sys.exit(main())
