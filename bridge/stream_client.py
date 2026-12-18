"""figurobot-mimic 的 PC 端流式客户端（纯无线直连，不走网页控制台/adb forward）。

链路：PC ──TCP 控制(状态/使能/回位/退出)──> 控制盒 stream_server.py
      PC ──UDP 25Hz 单向目标推流(seq)───> 控制盒本地 50Hz 平滑循环 ──> 舵机

只做传输与协议封装，不做安全判断（白名单/限位/限速/看门狗/熔断由 PC 端
`safety.SafetyGovernor` + 控制盒服务端两层负责）。对上层提供与
`robot_link.RobotLink` 兼容的核心方法（status / read_pose / read_positions /
send_targets），可直接喂给 `main_mimic_demo.LiveSender`。

用法（只读）：
    python bridge/stream_client.py --host 192.168.137.200 status
    python bridge/stream_client.py --host 192.168.137.200 read
    python bridge/stream_client.py --host 192.168.137.200 latency --count 30
    python bridge/stream_client.py --host 192.168.137.200 ctrl-latency --count 50
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time
from typing import Dict, Iterable, Optional

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 19100
DEFAULT_UDP_PORT = 19101
DEFAULT_TIMEOUT = 2.0


class StreamLinkError(RuntimeError):
    """TCP 连接/协议层错误（服务未启动、IP/端口不对、超时等）。"""


def _load_link_result():
    """复用 robot_link.LinkResult（供 LiveSender 使用）；找不到时退化到本地定义。"""
    try:
        from robot_link import LinkResult  # type: ignore
        return LinkResult
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        parent = os.path.dirname(here)
        if parent not in sys.path:
            sys.path.insert(0, parent)
        try:
            from robot_link import LinkResult  # type: ignore
            return LinkResult
        except Exception:
            from dataclasses import dataclass, field

            @dataclass
            class _LinkResult:
                ok: bool = True
                sent: Dict[int, int] = field(default_factory=dict)
                failed: Dict[int, str] = field(default_factory=dict)
                error: Optional[str] = None
                elapsed_s: float = 0.0

            return _LinkResult


_LinkResult = _load_link_result()


def _int_keys(d: dict) -> dict:
    out = {}
    for k, v in (d or {}).items():
        try:
            out[int(k)] = v
        except (TypeError, ValueError):
            out[k] = v
    return out


class StreamLink:
    """常驻流式服务的客户端：TCP 控制长连接 + UDP 单向实时推流。"""

    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT,
                 timeout: float = DEFAULT_TIMEOUT, udp_port: int = DEFAULT_UDP_PORT) -> None:
        self.host = str(host)
        self.port = int(port)
        self.udp_port = int(udp_port)
        self.timeout = float(timeout)
        self._sock: Optional[socket.socket] = None
        self._buf = b""
        self._next_id = 0
        self._udp_sock: Optional[socket.socket] = None
        self._udp_seq = 0
        self.udp_sent = 0
        self.udp_bytes = 0
        self.udp_errors = 0
        self.last_udp_error: Optional[str] = None
        self._lock = threading.Lock()
        self._closed = False

    # ---------- 连接管理 ----------

    def connect(self) -> "StreamLink":
        with self._lock:
            self._connect_locked()
        return self

    def _connect_locked(self) -> None:
        if self._sock is not None:
            return
        if self._closed:
            raise StreamLinkError("StreamLink 已关闭")
        try:
            sock = socket.create_connection((self.host, self.port),
                                            timeout=self.timeout)
        except OSError as exc:
            raise StreamLinkError(
                "连不上流式服务 {}:{}（{}）。确认控制盒上 stream_server.py 已启动、"
                "PC 与控制盒在同一热点网段且未被防火墙拦截".format(
                    self.host, self.port, exc)) from exc
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self._sock = sock
        self._buf = b""

    def close(self) -> None:
        with self._lock:
            self._close_locked()
        self._closed = True

    def _close_locked(self) -> None:
        sock = self._sock
        self._sock = None
        self._buf = b""
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        us = self._udp_sock
        if us is not None:
            try:
                us.close()
            except OSError:
                pass
            self._udp_sock = None

    # ---------- TCP 底层请求 ----------

    def _request_locked(self, cmd: str, fields: dict,
                        timeout: Optional[float] = None) -> dict:
        self._connect_locked()
        wait_s = self.timeout if timeout is None else float(timeout)
        self._next_id += 1
        req_id = self._next_id
        req = {"id": req_id, "cmd": cmd}
        req.update(fields)
        line = (json.dumps(req, ensure_ascii=False) + "\n").encode("utf-8")
        deadline = time.monotonic() + wait_s
        try:
            self._sock.sendall(line)
            while True:
                while b"\n" not in self._buf:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise socket.timeout("response timeout")
                    self._sock.settimeout(remaining)
                    chunk = self._sock.recv(4096)
                    if not chunk:
                        raise ConnectionError("server closed connection")
                    self._buf += chunk
                raw, self._buf = self._buf.split(b"\n", 1)
                if not raw.strip():
                    continue
                resp = json.loads(raw.decode("utf-8", errors="replace"))
                if resp.get("id") != req_id:
                    continue
                return resp
        except (OSError, ValueError, socket.timeout) as exc:
            self._close_locked()
            raise StreamLinkError("TCP 请求 {} 失败：{}".format(cmd, exc)) from exc

    def request(self, cmd: str, **fields) -> dict:
        with self._lock:
            return self._request_locked(cmd, fields)

    # ---------- TCP 业务接口 ----------

    def ping(self) -> dict:
        return self.request("ping")

    def status(self) -> dict:
        return self.request("status")

    def read_positions(self, ids: Optional[Iterable[int]] = None) -> dict:
        fields = {}
        if ids is not None:
            fields["ids"] = [int(i) for i in ids]
        t0 = time.perf_counter()
        resp = self.request("read_positions", **fields)
        resp["elapsed_s"] = time.perf_counter() - t0
        resp["positions"] = _int_keys(resp.get("positions") or {})
        resp["errors"] = _int_keys(resp.get("errors") or {})
        return resp

    def enable(self, ids: Iterable[int], enable: bool = True) -> dict:
        resp = self.request("enable", ids=[int(i) for i in ids],
                            enable=bool(enable))
        if "errors" in resp:
            resp["errors"] = _int_keys(resp["errors"])
        return resp

    def disable(self, ids: Iterable[int]) -> dict:
        return self.enable(ids, enable=False)

    def park(self, targets: Dict[int, int], timeout_s: float = 30.0) -> dict:
        """TCP 回位：控制盒本地 50Hz 平滑限速回到 targets 并保持。"""
        fields = {
            "targets": {str(int(k)): int(v) for k, v in targets.items()},
            "timeout_s": float(timeout_s),
        }
        resp = self.request("park", **fields)
        if "output" in resp:
            resp["output"] = _int_keys(resp["output"])
        return resp

    def shutdown_server(self) -> dict:
        return self.request("shutdown")

    # ---------- UDP 实时目标推流（无 ACK，不阻塞） ----------

    def _ensure_udp_locked(self) -> socket.socket:
        if self._udp_sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.settimeout(0.05)
            except OSError:
                pass
            self._udp_sock = sock
        return self._udp_sock

    def send_udp_targets(self, targets: Dict[int, int]) -> dict:
        with self._lock:
            sock = self._ensure_udp_locked()
            self._udp_seq += 1
            seq = self._udp_seq
            payload = {
                "seq": seq,
                "targets": {str(int(k)): int(v) for k, v in targets.items()},
            }
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            t0 = time.perf_counter()
            try:
                n = sock.sendto(data, (self.host, self.udp_port))
                ok = True
                err = None
                self.udp_sent += 1
                self.udp_bytes += int(n)
            except OSError as exc:
                ok = False
                err = str(exc)
                n = 0
                self.udp_errors += 1
                self.last_udp_error = err
            elapsed = time.perf_counter() - t0
            return {"ok": ok, "seq": seq, "bytes": n,
                    "elapsed_s": elapsed, "error": err}

    # ---------- 与 robot_link.RobotLink 兼容的接口 ----------

    def send_targets(self, targets: Dict[int, int], ramp_ms: int = 0,
                     steps: int = 1):
        """UDP 单向推流，返回 LinkResult；不阻塞等 ACK。

        ok 表示 UDP sendto 成功（不代表控制盒已收到）。ramp_ms/steps 仅为
        兼容旧接口保留：平滑由控制盒本地 50Hz 插值循环完成。
        """
        res = self.send_udp_targets(targets)
        ok = bool(res["ok"])
        return _LinkResult(ok=ok,
                           sent=dict(targets) if ok else {},
                           failed={},
                           error=res.get("error"),
                           elapsed_s=float(res["elapsed_s"]))

    def write_targets(self, targets: Dict[int, int]) -> dict:
        """兼容旧名：实时目标现在统一走 UDP（非阻塞）。"""
        return self.send_udp_targets(targets)

    def write_joint(self, servo_id: int, tick: int) -> dict:
        return self.send_udp_targets({int(servo_id): int(tick)})

    def read_pose(self, fast: bool = True) -> dict:
        """最小兼容 read_pose：只回读白名单关节（读不到标离线）。"""
        resp = self.read_positions()
        joints = {}
        for sid, tick in (resp.get("positions") or {}).items():
            joints[str(sid)] = {"online": True, "raw": int(tick)}
        for sid in (resp.get("errors") or {}):
            joints[str(sid)] = {"online": False, "raw": None}
        return {
            "ok": bool(resp.get("ok")),
            "joints": joints,
            "safety": {"level": "unknown", "issues": [],
                       "note": "stream server only reads whitelist joints"},
            "errors": resp.get("errors") or {},
        }


# ---------------------------------------------------------------------------
# CLI（只读命令；不提供写舵机入口）
# ---------------------------------------------------------------------------

def _percentile(sorted_vals, p: float):
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    idx = max(0, min(len(sorted_vals) - 1,
                     int(round(p * (len(sorted_vals) - 1)))))
    return sorted_vals[idx]


def _stats_ms(samples_s):
    if not samples_s:
        return {"min": None, "avg": None, "p95": None, "max": None}
    ms = sorted(float(x) * 1000.0 for x in samples_s)
    return {
        "min": round(ms[0], 3),
        "avg": round(sum(ms) / len(ms), 3),
        "p95": round(_percentile(ms, 0.95), 3),
        "max": round(ms[-1], 3),
    }


def _latency_cmd(link: StreamLink, count: int, ids: Optional[list]) -> int:
    try:
        link.read_positions(ids)
    except StreamLinkError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    samples = []
    failures = 0
    last = None
    for _ in range(max(1, int(count))):
        try:
            resp = link.read_positions(ids)
        except StreamLinkError as exc:
            failures += 1
            last = {"error": str(exc)}
            continue
        samples.append(float(resp.get("elapsed_s", 0.0)))
        last = resp
        if not resp.get("ok"):
            failures += 1
    out = {
        "ok": bool(samples),
        "count": len(samples),
        "failures": failures,
        "elapsed_ms": _stats_ms(samples),
        "last_response": last,
    }
    print(json.dumps(out, ensure_ascii=False))
    return 0 if samples else 1


def _ctrl_latency_cmd(link: StreamLink, count: int) -> int:
    """纯 TCP 控制往返（status，不读串口）：反映直连网络 + TCP_NODELAY 延迟。"""
    try:
        link.status()
    except StreamLinkError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    samples = []
    failures = 0
    for _ in range(max(1, int(count))):
        t0 = time.perf_counter()
        try:
            link.status()
            samples.append(time.perf_counter() - t0)
        except StreamLinkError:
            failures += 1
    out = {
        "ok": bool(samples),
        "count": len(samples),
        "failures": failures,
        "rtt_ms": _stats_ms(samples),
    }
    print(json.dumps(out, ensure_ascii=False))
    return 0 if samples else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    ap.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    ap.add_argument("--ids", default=None, help="逗号分隔，例如 3,6,8,13")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("read")
    sub.add_parser("ping")
    p_lat = sub.add_parser("latency")
    p_lat.add_argument("--count", type=int, default=30)
    p_ctrl = sub.add_parser("ctrl-latency")
    p_ctrl.add_argument("--count", type=int, default=50)
    args = ap.parse_args()

    ids = None
    if args.ids:
        ids = [int(x) for x in args.ids.split(",") if x.strip()]

    link = StreamLink(args.host, args.port, args.timeout, args.udp_port)
    try:
        if args.cmd == "status":
            print(json.dumps(link.status(), ensure_ascii=False, indent=2))
            return 0
        if args.cmd == "ping":
            print(json.dumps(link.ping(), ensure_ascii=False))
            return 0
        if args.cmd == "read":
            resp = link.read_positions(ids)
            resp["positions"] = {str(k): v for k, v in resp["positions"].items()}
            resp["errors"] = {str(k): v for k, v in resp["errors"].items()}
            print(json.dumps(resp, ensure_ascii=False, indent=2))
            return 0 if resp.get("ok") else 1
        if args.cmd == "latency":
            return _latency_cmd(link, args.count, ids)
        if args.cmd == "ctrl-latency":
            return _ctrl_latency_cmd(link, args.count)
        return 2
    except StreamLinkError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
