#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Figurobot 控制盒常驻流式服务端（放到控制盒 /tmp 运行）。

纯无线直连架构：
    PC ──TCP(19100, 控制/状态/使能/回位/退出)──┐
    PC ──UDP(19101, 25Hz 单向目标推流)─────────┤──> 控制盒 stream_server.py
                                              └──> 串口 1Mbps 舵机总线
    控制盒本地 50Hz 固定循环：二阶临界阻尼平滑插值 + 本地步进/速度限幅，
    把网络 25Hz 目标均匀细分后喂给舵机。

TCP（行 JSON，开 TCP_NODELAY）：
    {"id":1,"cmd":"status"}
    {"id":2,"cmd":"read_positions","ids":[3,6]}      只读（单次噪声快速重试 1 次）
    {"id":3,"cmd":"enable","ids":[3,6,8,13],"enable":true}
        -> 逐路 READ（失败快速重试 1 次）当前位置；任一路仍失败则整单中止、
           不写任何默认位置；全部读成功后才 写 goal=当前位置 -> 校验 STATUS
           -> 写 torque_enable=1 -> 校验 STATUS -> 回读 torque_enable 必须为 1
    {"id":4,"cmd":"park","targets":{"3":1982,"6":1930,...},"timeout_s":30}
        -> 控制盒本地按限速平滑回位并保持；结束后回读 present_position，
           返回 readback / readback_error_tick（真实到位误差）
    {"id":5,"cmd":"shutdown"}
UDP（单向，JSON 数据报）：
    {"seq":12,"targets":{"3":1981,"6":2138,"8":2133,"13":1178}}
    -> 服务端只保留最新 seq；seq 非递增的旧包/乱序包丢弃；
       目标经白名单 + [50,3600] clamp；0.5s 无有效包则平滑停住保持。

安全边界（PC 端 + 控制盒端双端）：
  * 白名单硬编码 {3, 6, 8, 13}；
  * tick clamp [50, 3600]；
  * 单帧步进 <= 6°，角速度 <= 45°/s（PC 安全层 25Hz + 本地循环 50Hz 各做一次）；
  * 看门狗 0.5s：无有效 UDP 目标则冻结在当前输出位置（舵机保持最后目标）；
  * 连续串口写/读失败达到阈值立即熔断：停止下发、关闭串口 fd、退出；
  * 每次 WRITE 后等待并校验该 ID 的 STATUS 应答（避免内核缓冲堆积），
    err 非 0 记入错误计数与日志；已知 0x10 计入 known_ignored_0x10
    （记录/日志但不按传输失败熔断，不静默当成功）；
  * enable 写后回读 torque_enable=1；park 结束后回读 present_position
    并报告真实到位误差；
  * 退出（shutdown/SIGTERM/SIGINT）关闭串口 fd，不发送失能。

纯标准库（控制盒 Python 3.8 无 pyserial）。
自测（不碰硬件）：python3 stream_server.py --selftest
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import select
import signal
import socket
import sys
import threading
import time
from collections import deque
from typing import Dict, List, Optional, Tuple

from smoother import (DEG_PER_TICK, MAX_TICK, MIN_TICK, TICKS_PER_DEG,
                      SmoothedChannel, clamp_tick)

# ---------- 安全边界（改这里 = 改安全边界） ----------
ARM_WHITELIST = frozenset({3, 6, 8, 13})   # 3=左肘 8=右肘 6=右肩外展 13=左肩前抬
HEAD_WHITELIST = frozenset({1, 2, 11})     # 仅显式 --group head 临时标定时启用
ALL_INSTALLED_IDS = frozenset({
    1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17,
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30,
})
GROUP_WHITELISTS = {"arm": ARM_WHITELIST, "head": HEAD_WHITELIST}
WHITELIST = ARM_WHITELIST                  # 默认仍为手臂白名单
MAX_STEP_DEG = 6.0                     # 单帧最大步进（约 68 tick）
MAX_SPEED_DEG_S = 45.0                 # 最大角速度
WATCHDOG_S = 0.5                       # 无有效指令多久进入保持
MAX_CONSECUTIVE_ERRORS = 3             # 连续失败熔断阈值
DEFAULT_TCP_PORT = 19100
DEFAULT_UDP_PORT = 19101
DEFAULT_BIND = "0.0.0.0"
DEFAULT_LOOP_HZ = 50.0
DEFAULT_SMOOTH_MS = 70.0
READ_TIMEOUT_S = 0.15
READ_RETRY_TIMEOUT_S = 0.08
WRITE_STATUS_TIMEOUT_S = 0.05          # WRITE 后等待该 ID STATUS 应答的超时
PARK_READBACK_TOLERANCE_TICK = 25      # 回位回读容差（约 2.2°，小于已知 3~4° 舵机死区）

# 个别舵机已知会返回 0x10（官方未定义，实测不影响驱动）。
# 这里不把它当传输失败熔断，但会记录计数与日志（绝不静默当成功）。
KNOWN_BENIGN_STATUS_ERRORS = frozenset({0x10})
STATUS_ERROR_NAMES = {
    0x00: "ok",
    0x01: "result_fail",
    0x02: "instruction_error",
    0x03: "crc_error",
    0x04: "data_range_error",
    0x05: "data_length_error",
    0x06: "data_limit_error",
    0x07: "access_error",
    0x10: "undefined_0x10(known_benign)",
}

# ---------- 协议常量（Dynamixel Protocol 2.0 变体，与 console 一致） ----------
FRAME_HEADER = [0xFF, 0x00, 0xFD, 0x00]
HEADER_BYTES = bytes(FRAME_HEADER)
CMD_PING = 0x01
CMD_READ = 0x02
CMD_WRITE = 0x03
INST_STATUS = 0x55
BROADCAST_ID = 0xFE

ADDR_TORQUE_ENABLE = 0x40
ADDR_GOAL_POSITION = 0x74
ADDR_PRESENT_POSITION = 0x84
ADDR_PRESENT_VOLTAGE = 0x90
POSITION_LENGTH = 4

DEFAULT_SERIAL = os.environ.get("FIGUROBOT_SERIAL_DEV", "")

_MARKER = bytes([0xFF, 0x00, 0xFD])
_STUFFED = bytes([0xFF, 0x00, 0xFD, 0xFD])


# ---------------------------------------------------------------------------
# 协议帧工具
# ---------------------------------------------------------------------------

def crc16(data: bytes) -> List[int]:
    """CRC-16 IBM/ANSI (poly 0x8005, init=0)，与官方 demo / console 一致。"""
    crc = 0
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return [crc & 0xFF, (crc >> 8) & 0xFF]


def apply_stuffing(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        if data[i:i + 3] == _MARKER:
            out += _STUFFED
            i += 3
        else:
            out.append(data[i])
            i += 1
    return bytes(out)


def remove_stuffing(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        if data[i:i + 4] == _STUFFED:
            out += _MARKER
            i += 4
        else:
            out.append(data[i])
            i += 1
    return bytes(out)


def build_frame(dev_id: int, instruction: int, params: List[int]) -> List[int]:
    params_b = bytes(params)
    payload = bytes([instruction]) + params_b
    stuffed = apply_stuffing(payload) if _MARKER in params_b else payload
    length = len(stuffed) + 2   # + CRC
    partial = bytearray(FRAME_HEADER)
    partial.append(dev_id & 0xFF)
    partial.append(length & 0xFF)
    partial.append((length >> 8) & 0xFF)
    partial += stuffed
    partial += bytes(crc16(bytes(partial)))
    return list(partial)


def build_read(dev_id: int, addr: int, length: int) -> List[int]:
    return build_frame(dev_id, CMD_READ,
                       [addr & 0xFF, (addr >> 8) & 0xFF,
                        length & 0xFF, (length >> 8) & 0xFF])


def build_write(dev_id: int, addr: int, value_bytes: List[int]) -> List[int]:
    return build_frame(dev_id, CMD_WRITE,
                       [addr & 0xFF, (addr >> 8) & 0xFF] + list(value_bytes))


def u32(v: int) -> List[int]:
    v = int(v) & 0xFFFFFFFF
    return [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF]


def parse_u32_le(data: bytes) -> int:
    return (data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24)) & 0xFFFFFFFF


def extract_status_frames(buf: bytearray) -> Tuple[List[dict], bytearray]:
    """从字节流里切出完整的 STATUS（0x55）帧，返回 (frames, 剩余未完成字节)。"""
    frames: List[dict] = []
    i = 0
    n = len(buf)
    if n < 4:
        return frames, bytearray(buf)
    while i <= n - 4:
        if buf[i:i + 4] == HEADER_BYTES:
            if i + 7 > n:
                return frames, bytearray(buf[i:])
            did = buf[i + 4]
            ln = buf[i + 5] | (buf[i + 6] << 8)
            if ln < 3:
                i += 1
                continue
            total = 7 + ln
            if i + total > n:
                return frames, bytearray(buf[i:])
            inst = buf[i + 7]
            if inst == INST_STATUS:
                err = buf[i + 8]
                params_raw = bytes(buf[i + 9:i + total - 2])
                frames.append({
                    "id": did,
                    "err": err,
                    "params": remove_stuffing(params_raw),
                })
            i += total
        else:
            i += 1
    keep = max(i, n - 3)
    return frames, bytearray(buf[keep:])


# ---------------------------------------------------------------------------
# 串口封装
# ---------------------------------------------------------------------------

class SerialBus:
    """打开一次舵机串口；读写帧的最小封装。"""

    def __init__(self, port: str, read_timeout: float = READ_TIMEOUT_S) -> None:
        self.port = port
        self.read_timeout = float(read_timeout)
        self.fd: Optional[int] = None
        self._rx = bytearray()

    def open(self) -> None:
        if self.fd is not None:
            return
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        import fcntl
        import termios
        fl = fcntl.fcntl(fd, fcntl.F_GETFL)
        fcntl.fcntl(fd, fcntl.F_SETFL, fl & ~os.O_NONBLOCK)
        a = termios.tcgetattr(fd)
        a[2] = (a[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB
                         | termios.PARODD)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        a[0] = 0
        a[1] = 0
        a[3] = 0
        a[4] = termios.B1000000
        a[5] = termios.B1000000
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        self.fd = fd
        self._rx = bytearray()

    def close(self) -> None:
        fd = self.fd
        self.fd = None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    def is_open(self) -> bool:
        return self.fd is not None

    def _require_fd(self) -> int:
        if self.fd is None:
            raise OSError("serial_closed")
        return self.fd

    def write_bytes(self, data: bytes) -> None:
        fd = self._require_fd()
        view = memoryview(data)
        total = 0
        while total < len(view):
            try:
                n = os.write(fd, view[total:])
            except InterruptedError:
                continue
            if n <= 0:
                raise OSError("serial_write_zero")
            total += n

    def drain(self, max_iters: int = 20) -> None:
        """非阻塞清掉缓冲区里的旧响应（避免上次写入的应答串到本次读取）。"""
        fd = self._require_fd()
        self._rx = bytearray()
        for _ in range(max_iters):
            try:
                r, _, _ = select.select([fd], [], [], 0)
            except (OSError, ValueError):
                return
            if not r:
                return
            try:
                chunk = os.read(fd, 512)
            except (BlockingIOError, InterruptedError):
                continue
            except OSError:
                return
            if not chunk:
                return

    def _read_status_frame(self, dev_id: int, timeout: float,
                           expect_params: Optional[int] = None
                           ) -> Tuple[Optional[bytes], Optional[int], Optional[str]]:
        """读取一帧指定 ID 的 STATUS 应答，返回 (params, err_code, reason)。

        reason 非 None 表示超时/串口错误（params 为 None）。不匹配的帧丢弃。
        """
        fd = self._require_fd()
        deadline = time.monotonic() + float(timeout)
        buf = self._rx
        while True:
            now = time.monotonic()
            if now >= deadline:
                self._rx = buf
                return None, None, "timeout"
            try:
                r, _, _ = select.select([fd], [], [], max(0.0, deadline - now))
            except (OSError, ValueError) as exc:
                self._rx = buf
                return None, None, "select_failed: {}".format(exc)
            if not r:
                continue
            try:
                chunk = os.read(fd, 512)
            except (BlockingIOError, InterruptedError):
                continue
            except OSError as exc:
                self._rx = buf
                return None, None, "read_failed: {}".format(exc)
            if not chunk:
                continue
            buf.extend(chunk)
            frames, buf = extract_status_frames(buf)
            for fr in frames:
                if fr["id"] != dev_id:
                    continue
                self._rx = buf
                params = bytes(fr["params"])
                if expect_params is not None and len(params) < expect_params:
                    return None, fr["err"], "short_params"
                return params, fr["err"], None

    def read_register(self, dev_id: int, addr: int, length: int,
                      timeout: Optional[float] = None
                      ) -> Tuple[Optional[int], Optional[int], Optional[str]]:
        """只读 READ 任意寄存器。返回 (value, err_code, reason)。"""
        timeout = self.read_timeout if timeout is None else float(timeout)
        self.drain()
        self.write_bytes(bytes(build_read(dev_id, addr, length)))
        params, err, reason = self._read_status_frame(
            dev_id, timeout, expect_params=length)
        if params is None:
            return None, err, reason
        if length == 4:
            return parse_u32_le(params[:4]), err, None
        return int.from_bytes(params[:length], "little", signed=False), err, None

    def read_position(self, dev_id: int, timeout: Optional[float] = None
                      ) -> Tuple[Optional[int], Optional[int], Optional[str]]:
        """只读 READ present_position。返回 (tick, err_code, reason)。"""
        return self.read_register(dev_id, ADDR_PRESENT_POSITION,
                                  POSITION_LENGTH, timeout=timeout)

    def _write_checked(self, dev_id: int, addr: int, value_bytes: List[int],
                       timeout: Optional[float] = None
                       ) -> Tuple[Optional[int], Optional[str]]:
        """写寄存器并等待同一 ID 的 STATUS 应答。

        返回 (err_code, reason)：
          - (0, None)           成功；
          - (零或非零, None)    STATUS 里的 err 字节（如 0x10 / 其他错误码）；
          - (None, "timeout")   等不到 STATUS；
          - (None, "oserror...") 串口写/读失败。
        """
        wait_s = WRITE_STATUS_TIMEOUT_S if timeout is None else float(timeout)
        self.drain()
        self.write_bytes(bytes(build_write(dev_id, addr, value_bytes)))
        _params, err, reason = self._read_status_frame(
            dev_id, wait_s, expect_params=0)
        if reason is not None:
            return None, reason
        return err, None

    def write_goal_position(self, dev_id: int, tick: int,
                            timeout: Optional[float] = None
                            ) -> Tuple[Optional[int], Optional[str]]:
        return self._write_checked(dev_id, ADDR_GOAL_POSITION, u32(int(tick)),
                                   timeout=timeout)

    def write_torque_enable(self, dev_id: int, enable: bool,
                            timeout: Optional[float] = None
                            ) -> Tuple[Optional[int], Optional[str]]:
        return self._write_checked(dev_id, ADDR_TORQUE_ENABLE,
                                   [1 if enable else 0], timeout=timeout)


def find_servo_port() -> Optional[str]:
    """优先稳定 by-id 路径；否则候选串口逐个只读探测 ID=3。"""
    if DEFAULT_SERIAL and os.path.exists(DEFAULT_SERIAL):
        return os.path.realpath(DEFAULT_SERIAL)
    cands = glob.glob("/dev/serial/by-id/usb-1a86_USB_Single_Serial_*") \
        + glob.glob("/dev/serial/by-id/usb-1a86*") \
        + glob.glob("/dev/ttyACM*")
    seen = set()
    for p in cands:
        real = os.path.realpath(p)
        if real in seen:
            continue
        seen.add(real)
        bus = SerialBus(real, read_timeout=0.15)
        try:
            bus.open()
            ok, _, _ = bus.read_position(3, timeout=0.15)
            if ok is not None:
                return real
        except Exception:
            pass
        finally:
            bus.close()
    return None


def _deque_stats_ms(samples: deque) -> dict:
    if not samples:
        return {"count": 0, "min_ms": None, "avg_ms": None,
                "p95_ms": None, "max_ms": None}
    vals = sorted(float(x) * 1000.0 for x in samples)
    idx = max(0, min(len(vals) - 1, int(round(0.95 * (len(vals) - 1)))))
    return {
        "count": len(vals),
        "min_ms": round(vals[0], 3),
        "avg_ms": round(sum(vals) / len(vals), 3),
        "p95_ms": round(vals[idx], 3),
        "max_ms": round(vals[-1], 3),
    }


# ---------------------------------------------------------------------------
# 服务实现
# ---------------------------------------------------------------------------

class StreamServer:
    def __init__(self, bus: SerialBus, port: int = DEFAULT_TCP_PORT,
                 whitelist=None, group: str = "arm",
                 max_errors: int = MAX_CONSECUTIVE_ERRORS,
                 bind_host: str = DEFAULT_BIND,
                 udp_port: int = DEFAULT_UDP_PORT,
                 loop_hz: float = DEFAULT_LOOP_HZ,
                 smooth_settle_ms: float = DEFAULT_SMOOTH_MS) -> None:
        if group not in GROUP_WHITELISTS and group != "custom":
            raise ValueError("unknown group: {}".format(group))
        self.group = group
        if group == "custom":
            base = frozenset(int(x) for x in (whitelist or ())) & ALL_INSTALLED_IDS
            if not base:
                raise ValueError("custom group requires non-empty whitelist")
            whitelist = base
            self.whitelist = base
        else:
            base = GROUP_WHITELISTS[group]
            if whitelist is None:
                whitelist = base
            self.whitelist = frozenset(int(x) for x in whitelist) & base
        self.bus = bus
        self.port = int(port)
        self.bind_host = str(bind_host)
        self.udp_port = int(udp_port)
        self.loop_hz = max(5.0, float(loop_hz))
        self.loop_period = 1.0 / self.loop_hz
        self.smooth_settle_ms = float(smooth_settle_ms)
        self.max_errors = int(max_errors)

        self.start_ts = time.perf_counter()
        self.lock = threading.RLock()

        # 舵机使能与本地插值状态
        self.enabled = set()
        self.channel = SmoothedChannel(
            settle_ms=self.smooth_settle_ms,
            min_tick=MIN_TICK, max_tick=MAX_TICK,
            max_step_deg=MAX_STEP_DEG, max_speed_deg_s=MAX_SPEED_DEG_S)
        self.written_tick: Dict[int, int] = {}

        # 串口错误熔断
        self.consecutive_errors = 0
        self.tripped = False
        self.requests = 0
        self.writes_attempted = 0
        self.writes_total = 0            # 仅统计 STATUS 校验通过的写入（含已知 0x10）
        self.writes_failed = 0           # 超时 + 非零错误码（不含已知 0x10）
        self.write_status_errors = 0
        self.write_timeouts = 0
        self.write_status_known = 0
        self.read_status_errors = 0
        self.read_status_known = 0
        self.status_events_by_id: Dict[int, Dict[str, int]] = {}
        self.last_write_error: Optional[str] = None
        self._status_logged_keys = set()
        self.reads_total = 0
        self.read_retries = 0
        self.read_retry_success = 0

        # UDP 实时目标
        self.udp_packets = 0
        self.udp_accepted = 0
        self.udp_old_dropped = 0
        self.udp_rejected = 0
        self.udp_lost_estimate = 0
        self.last_udp_seq = 0
        self.last_udp_repr_seq: Optional[int] = None
        self.last_udp_recv_ts: Optional[float] = None
        self.last_udp_sender = None
        self.prev_udp_rx_ts: Optional[float] = None
        self.udp_rx_dt = deque(maxlen=4096)   # 相邻 accepted UDP 包的接收间隔（秒）
        self.udp_targets: Optional[Dict[int, float]] = None
        self.udp_clamped_count = 0
        self.udp_error: Optional[str] = None

        # 本地循环统计
        self.loop_dt = deque(maxlen=4096)
        self.loop_work = deque(maxlen=4096)
        self.loop_ticks = 0
        self.loop_write_frames = 0
        self.loop_limit_hits = 0
        self.loop_clamp_hits = 0
        self.loop_overruns = 0
        self.loop_last_ts: Optional[float] = None
        self.watchdog_holding = False
        self.watchdog_hold_events = 0
        self.watchdog_hold_ticks = 0

        # 回位（TCP park）
        self.park_targets: Optional[Dict[int, float]] = None
        self.park_event = threading.Event()
        self.park_result: Optional[dict] = None
        self.park_started_ts: Optional[float] = None
        self.park_frames = 0

        self.running = True
        self._tcp_sock: Optional[socket.socket] = None
        self._udp_sock: Optional[socket.socket] = None
        self._threads: List[threading.Thread] = []

    # ----- 日志 -----

    @staticmethod
    def log(msg: str) -> None:
        print("[stream_server {}] {}".format(time.strftime("%H:%M:%S"), msg),
              flush=True)

    # ----- 熔断/错误计数（调用方持有 lock） -----

    def _note_success(self) -> None:
        self.consecutive_errors = 0

    def _note_failure(self, why: str) -> None:
        self.consecutive_errors += 1
        self.log("serial failure {}/{}: {}".format(
            self.consecutive_errors, self.max_errors, why))
        if self.consecutive_errors >= self.max_errors and not self.tripped:
            self.trip("consecutive_errors")

    def trip(self, reason: str) -> None:
        if self.tripped:
            return
        self.tripped = True
        self.log("TRIPPED ({}): stop sending, close serial, exit".format(reason))
        self.bus.close()

    # ----- 只读带重试 -----

    def _read_position_retry(self, sid: int
                             ) -> Tuple[Optional[int], Optional[int], Optional[str], bool]:
        """READ present_position；单次失败（超时/short_params/总线噪声）快速重试 1 次。"""
        tick, err_code, reason = self.bus.read_position(sid)
        if tick is not None:
            return tick, err_code, None, False
        self.read_retries += 1
        retry_timeout = min(getattr(self.bus, "read_timeout", READ_TIMEOUT_S),
                            READ_RETRY_TIMEOUT_S)
        self.log("read #{} failed ({}), quick retry once".format(sid, reason or err_code))
        tick2, err2, reason2 = self.bus.read_position(sid, timeout=retry_timeout)
        if tick2 is not None:
            self.read_retry_success += 1
            return tick2, err2, None, True
        return (None, err2 if err2 is not None else err_code,
                reason2 or reason or "read_failed", True)

    def _parse_ids(self, raw) -> Tuple[List[int], Optional[str]]:
        if raw is None:
            return [], None
        if not isinstance(raw, list):
            return [], "ids_must_be_list"
        out = []
        for x in raw:
            if isinstance(x, bool):
                return [], "bad_id"
            try:
                sid = int(x)
            except (TypeError, ValueError):
                return [], "bad_id"
            if sid not in self.whitelist:
                return [], "id_{}_not_whitelisted".format(sid)
            if sid not in out:
                out.append(sid)
        return out, None

    # ----- STATUS 校验 / 回读 -----

    def _record_status_event(self, sid: int, action: str,
                             err: Optional[int], source: str) -> None:
        key = "{}:{}".format(
            action, "0x{:02x}".format(int(err)) if err is not None else "no_status")
        d = self.status_events_by_id.setdefault(int(sid), {})
        d[key] = d.get(key, 0) + 1
        if err is None or int(err) == 0:
            return
        err_i = int(err)
        mark = (source, int(sid), str(action), err_i)
        if err_i in KNOWN_BENIGN_STATUS_ERRORS:
            if mark not in self._status_logged_keys:
                self._status_logged_keys.add(mark)
                self.log("STATUS {}#{} {} err=0x{:02x}（已知兼容：记录计数，"
                         "不按传输失败熔断；同组合后续只计数）".format(
                             source, sid, action, err_i))
        else:
            self.log("STATUS {}#{} {} err=0x{:02x} ({})".format(
                source, sid, action, err_i,
                STATUS_ERROR_NAMES.get(err_i, "unknown")))

    def _write_and_check(self, sid: int, action: str, write_fn
                         ) -> Tuple[bool, str]:
        """执行一次 WRITE 并校验 STATUS 应答；返回 (ok, message)。"""
        self.writes_attempted += 1
        try:
            err, reason = write_fn()
        except OSError as exc:
            msg = "oserror: {}".format(exc)
            self.writes_failed += 1
            self.last_write_error = "{}#{} {}".format(action, sid, msg)
            self.log("write ERROR {}#{} {}".format(action, sid, msg))
            self._note_failure("write {}#{} {}".format(action, sid, msg))
            return False, msg
        if reason is not None:
            self.writes_failed += 1
            self.write_timeouts += 1
            msg = "no_status: {}".format(reason)
            self._record_status_event(sid, action, None, "write")
            self.last_write_error = "{}#{} {}".format(action, sid, msg)
            self.log("write TIMEOUT {}#{} {}".format(action, sid, reason))
            self._note_failure("write {}#{} {}".format(action, sid, reason))
            return False, msg
        err_i = 0 if err is None else int(err)
        if err_i == 0:
            return True, "ok"
        if err_i in KNOWN_BENIGN_STATUS_ERRORS:
            self.write_status_known += 1
            self._record_status_event(sid, action, err_i, "write")
            return True, "known_status_0x{:02x}_accepted".format(err_i)
        self.writes_failed += 1
        self.write_status_errors += 1
        self._record_status_event(sid, action, err_i, "write")
        msg = "status_error_0x{:02x}({})".format(
            err_i, STATUS_ERROR_NAMES.get(err_i, "unknown"))
        self.last_write_error = "{}#{} {}".format(action, sid, msg)
        self._note_failure("write {}#{} err=0x{:02x}".format(action, sid, err_i))
        return False, msg

    def _read_verified(self, sid: int, addr: int, length: int, action: str,
                       timeout: Optional[float] = None
                       ) -> Tuple[Optional[int], Optional[str]]:
        """只读寄存器 + 校验 STATUS 错误码；返回 (value, error_text)。"""
        try:
            val, err_code, reason = self.bus.read_register(
                sid, addr, length, timeout=timeout)
        except OSError as exc:
            return None, "oserror: {}".format(exc)
        if val is None:
            msg = reason or ("status_err_0x{:02x}".format(int(err_code))
                             if err_code is not None else "read_failed")
            return None, msg
        if err_code is not None and int(err_code) != 0:
            err_i = int(err_code)
            self._record_status_event(sid, action, err_i, "read")
            if err_i in KNOWN_BENIGN_STATUS_ERRORS:
                self.read_status_known += 1
            else:
                self.read_status_errors += 1
                return None, "status_error_0x{:02x}({})".format(
                    err_i, STATUS_ERROR_NAMES.get(err_i, "unknown"))
        return int(val), None

    def _readback_positions_locked(self, targets: Dict[int, int]) -> dict:
        """回读 present_position 并与 targets 比较（调用方持有 self.lock）。"""
        actual: Dict[str, int] = {}
        errors: Dict[str, str] = {}
        for sid in sorted(targets):
            val, msg = self._read_verified(
                sid, ADDR_PRESENT_POSITION, POSITION_LENGTH, "park-readback")
            if val is None:
                val, msg = self._read_verified(
                    sid, ADDR_PRESENT_POSITION, POSITION_LENGTH,
                    "park-readback-retry", timeout=READ_RETRY_TIMEOUT_S)
            if val is None:
                errors[str(sid)] = msg or "read_failed"
                self.log("park readback FAIL #{}: {}".format(sid, errors[str(sid)]))
            else:
                actual[str(sid)] = int(val)
        diff: Dict[str, int] = {}
        for sid in sorted(targets):
            k = str(sid)
            if k in actual:
                diff[k] = int(actual[k] - int(targets[sid]))
        max_abs = max((abs(v) for v in diff.values()), default=None)
        within = bool(not errors and max_abs is not None
                      and max_abs <= PARK_READBACK_TOLERANCE_TICK)
        return {
            "readback": actual,
            "readback_error_tick": diff,
            "readback_max_abs_error_tick": max_abs,
            "readback_tolerance_tick": PARK_READBACK_TOLERANCE_TICK,
            "readback_within_tolerance": within,
            "readback_errors": errors,
        }

    def _seq_interval_hz(self) -> Optional[float]:
        if len(self.loop_dt) < 2:
            return None
        total = sum(self.loop_dt)
        if total <= 0:
            return None
        return round(len(self.loop_dt) / total, 2)

    def status_dict(self) -> dict:
        with self.lock:
            now = time.perf_counter()
            age = (None if self.last_udp_recv_ts is None
                   else round(now - self.last_udp_recv_ts, 4))
            return {
                "service": "figurobot-stream",
                "ok": True,
                "group": self.group,
                "pid": os.getpid(),
                "bind": self.bind_host,
                "port": self.port,
                "udp_port": self.udp_port,
                "serial": self.bus.port,
                "connected": bool(self.bus.is_open()),
                "whitelist": sorted(self.whitelist),
                "min_tick": int(MIN_TICK),
                "max_tick": int(MAX_TICK),
                "max_step_deg": MAX_STEP_DEG,
                "max_speed_deg_s": MAX_SPEED_DEG_S,
                "watchdog_s": WATCHDOG_S,
                "max_consecutive_errors": self.max_errors,
                "loop_hz_target": self.loop_hz,
                "smooth_settle_ms": self.smooth_settle_ms,
                "enabled": sorted(self.enabled),
                "last_targets": {str(k): v for k, v in sorted(self.written_tick.items())},
                "filter_out": {str(k): v for k, v in sorted(self.channel.out.items())},
                "holding": bool(self.udp_targets is None
                                or self.watchdog_holding),
                "stream_active": bool(self.udp_targets is not None
                                      and not self.watchdog_holding),
                "tripped": self.tripped,
                "consecutive_errors": self.consecutive_errors,
                "uptime_s": round(now - self.start_ts, 3),
                "requests": self.requests,
                "writes_attempted": self.writes_attempted,
                "writes_total": self.writes_total,
                "writes_failed": self.writes_failed,
                "write_status": {
                    "timeout_s": WRITE_STATUS_TIMEOUT_S,
                    "errors_nonzero": self.write_status_errors,
                    "timeouts": self.write_timeouts,
                    "known_ignored_0x10": self.write_status_known,
                    "last_error": self.last_write_error,
                    "events_by_id": {
                        str(k): dict(v)
                        for k, v in sorted(self.status_events_by_id.items())},
                },
                "read_status": {
                    "errors_nonzero": self.read_status_errors,
                    "known_ignored_0x10": self.read_status_known,
                },
                "reads_total": self.reads_total,
                "read_retries": self.read_retries,
                "read_retry_success": self.read_retry_success,
                "udp": {
                    "packets": self.udp_packets,
                    "accepted": self.udp_accepted,
                    "old_or_out_of_order_dropped": self.udp_old_dropped,
                    "rejected": self.udp_rejected,
                    "lost_estimate": self.udp_lost_estimate,
                    "last_seq": self.last_udp_repr_seq,
                    "last_recv_age_s": age,
                    "last_sender": (None if self.last_udp_sender is None
                                    else list(self.last_udp_sender)),
                    "clamped_targets": self.udp_clamped_count,
                    "rx_dt_ms": _deque_stats_ms(self.udp_rx_dt),
                    "rx_dt_note": "interval between accepted (seq-increasing) UDP packets",
                    "error": self.udp_error,
                },
                "loop": {
                    "hz_actual": self._seq_interval_hz(),
                    "ticks": self.loop_ticks,
                    "write_frames": self.loop_write_frames,
                    "limit_hits": self.loop_limit_hits,
                    "clamp_hits": self.loop_clamp_hits,
                    "overruns": self.loop_overruns,
                    "dt_ms": _deque_stats_ms(self.loop_dt),
                    "work_ms": _deque_stats_ms(self.loop_work),
                    "watchdog_holding": self.watchdog_holding,
                    "watchdog_hold_events": self.watchdog_hold_events,
                    "watchdog_hold_ticks": self.watchdog_hold_ticks,
                },
                "park": {
                    "active": self.park_targets is not None,
                    "result": self.park_result,
                },
            }

    # ----- 命令分发 -----

    def dispatch(self, req: dict) -> Tuple[dict, bool]:
        if not isinstance(req, dict):
            return {"ok": False, "error": "request_must_be_object"}, False
        with self.lock:
            self.requests += 1
        req_id = req.get("id")
        cmd = str(req.get("cmd") or "")

        if self.tripped:
            return {"id": req_id, "ok": False, "error": "tripped",
                    "tripped": True}, True

        try:
            if cmd in ("ping", "status"):
                resp = self.status_dict()
            elif cmd == "read_positions":
                resp = self.cmd_read_positions(req)
            elif cmd == "enable":
                resp = self.cmd_enable(req)
            elif cmd == "park":
                resp = self.cmd_park(req)
            elif cmd == "shutdown":
                self.log("shutdown requested")
                with self.lock:
                    self.running = False
                    self.bus.close()
                resp = {"ok": True, "shutdown": True}
                resp["id"] = req_id
                return resp, True
            elif cmd in ("write", "write_batch", "write_targets"):
                resp = {"ok": False,
                        "error": "use_udp_stream_for_realtime_targets"}
            else:
                resp = {"ok": False, "error": "unknown_cmd: {}".format(cmd)}
        except ValueError as exc:
            resp = {"ok": False, "error": "bad_value: {}".format(exc)}
        except OSError as exc:
            resp = {"ok": False, "error": "serial_error: {}".format(exc)}
            with self.lock:
                self._note_failure(str(exc))

        with self.lock:
            if self.tripped:
                resp["tripped"] = True
        if req_id is not None:
            resp["id"] = req_id
        tripped_now = False
        with self.lock:
            tripped_now = bool(self.tripped)
        return resp, tripped_now

    def cmd_read_positions(self, req: dict) -> dict:
        ids, err = self._parse_ids(req.get("ids"))
        if err:
            return {"ok": False, "error": err}
        if not ids:
            ids = sorted(self.whitelist)
        positions: Dict[str, int] = {}
        errors: Dict[str, str] = {}
        error_codes: Dict[str, Optional[int]] = {}
        retries = 0
        with self.lock:
            for sid in ids:
                try:
                    tick, err_code, reason, retried = self._read_position_retry(sid)
                except OSError as exc:
                    tick, err_code, reason, retried = None, None, "oserror: {}".format(exc), False
                if retried:
                    retries += 1
                if tick is None:
                    msg = reason or "read_failed"
                    if err_code is not None:
                        msg = "{}_err0x{:02x}".format(msg, err_code)
                    errors[str(sid)] = msg
                    error_codes[str(sid)] = err_code
                    self._note_failure("read #{} {}".format(sid, msg))
                    if self.tripped:
                        break
                else:
                    positions[str(sid)] = int(tick)
                    error_codes[str(sid)] = (None if err_code is None else int(err_code))
                    self.reads_total += 1
                    self._note_success()
            resp = {
                "ok": not errors and not self.tripped,
                "positions": positions,
                "errors": errors,
                "error_codes": error_codes,
                "retries": retries,
                "tripped": self.tripped,
            }
        return resp

    def cmd_enable(self, req: dict) -> dict:
        ids, err = self._parse_ids(req.get("ids"))
        if err:
            return {"ok": False, "error": err}
        if not ids:
            return {"ok": False, "error": "ids_required"}
        want = bool(req.get("enable", True))

        with self.lock:
            if not want:
                errors: Dict[str, str] = {}
                for sid in ids:
                    ok_w, msg = self._write_and_check(
                        sid, "disable",
                        lambda sid=sid: self.bus.write_torque_enable(sid, False))
                    if not ok_w:
                        errors[str(sid)] = msg
                        if self.tripped:
                            break
                        continue
                    self.enabled.discard(sid)
                    self.writes_total += 1
                    self._note_success()
                return {"ok": not errors and not self.tripped,
                        "enable": False, "disabled": ids, "errors": errors,
                        "tripped": self.tripped}

            # ---- 使能：先全部 READ（含 1 次快速重试）；任一路仍失败整单中止 ----
            presents: Dict[int, int] = {}
            read_errors: Dict[str, str] = {}
            retries = 0
            for sid in ids:
                try:
                    tick, err_code, reason, retried = self._read_position_retry(sid)
                except OSError as exc:
                    tick, err_code, reason, retried = None, None, "oserror: {}".format(exc), False
                if retried:
                    retries += 1
                if tick is None:
                    msg = reason or "read_failed"
                    if err_code is not None:
                        msg = "{}_err0x{:02x}".format(msg, err_code)
                    read_errors[str(sid)] = msg
                    self._note_failure("enable-read #{} {}".format(sid, msg))
                    if self.tripped:
                        break
                    continue
                if err_code not in (None, 0):
                    err_i = int(err_code)
                    self._record_status_event(sid, "enable-read", err_i, "read")
                    if err_i in KNOWN_BENIGN_STATUS_ERRORS:
                        self.read_status_known += 1
                    else:
                        self.read_status_errors += 1
                        msg = "read_status_error_0x{:02x}".format(err_i)
                        read_errors[str(sid)] = msg
                        self._note_failure("enable-read #{} {}".format(sid, msg))
                        if self.tripped:
                            break
                        continue
                self._note_success()
                if not (MIN_TICK <= tick <= MAX_TICK):
                    read_errors[str(sid)] = "present_out_of_range:{}".format(tick)
                    continue
                presents[sid] = int(tick)

            if read_errors or self.tripped:
                return {
                    "ok": False,
                    "enable": True,
                    "error": "aborted_on_read_failure_no_writes_sent",
                    "presents": {str(k): v for k, v in presents.items()},
                    "errors": read_errors,
                    "retries": retries,
                    "enabled": sorted(self.enabled),
                    "torque_readback": {},
                    "tripped": self.tripped,
                }

            # 全部读成功：逐路 写 goal=当前位置(校验 STATUS)
            # -> 写 torque_enable=1(校验 STATUS) -> 回读 torque_enable 必须为 1
            errors = {}
            enabled_now: List[int] = []
            torque_readback: Dict[str, int] = {}
            for sid in ids:
                tick = presents[sid]
                ok_w, msg = self._write_and_check(
                    sid, "enable-goal",
                    lambda sid=sid, tick=tick: self.bus.write_goal_position(sid, tick))
                if not ok_w:
                    errors[str(sid)] = "goal_write: {}".format(msg)
                    if self.tripped:
                        break
                    continue
                self.writes_total += 1
                ok_w, msg = self._write_and_check(
                    sid, "enable-torque",
                    lambda sid=sid: self.bus.write_torque_enable(sid, True))
                if not ok_w:
                    errors[str(sid)] = "torque_write: {}".format(msg)
                    if self.tripped:
                        break
                    continue
                self.writes_total += 1
                val, rb_err = self._read_verified(
                    sid, ADDR_TORQUE_ENABLE, 1, "enable-torque-readback")
                if val is None:
                    errors[str(sid)] = "torque_readback_failed: {}".format(rb_err)
                    self.log("enable readback FAIL #{}: {}".format(sid, rb_err))
                    self._note_failure("enable-readback #{} {}".format(sid, rb_err))
                    if self.tripped:
                        break
                    continue
                torque_readback[str(sid)] = int(val)
                if int(val) != 1:
                    errors[str(sid)] = (
                        "torque_readback_mismatch: got {} expected 1".format(val))
                    self.log("enable readback FAIL #{}: torque_enable={} (expected 1)"
                             .format(sid, val))
                    self._note_failure(
                        "enable-readback #{} torque={}".format(sid, val))
                    if self.tripped:
                        break
                    continue
                self.enabled.add(sid)
                enabled_now.append(sid)
                self.channel.y[sid] = float(tick)
                self.channel.v[sid] = 0.0
                self.channel.out[sid] = tick
                self.written_tick[sid] = tick
                self._note_success()

            # 新一轮流式会话：重置 UDP 序号/目标（PC 新连接 seq 从 1 开始）
            if enabled_now and not self.tripped:
                self.udp_targets = None
                self.last_udp_recv_ts = None
                self.prev_udp_rx_ts = None
                self.last_udp_seq = 0
                self.last_udp_repr_seq = None
                self.watchdog_holding = False
                self.watchdog_hold_ticks = 0

            return {
                "ok": not errors and not self.tripped,
                "enable": True,
                "presents": {str(k): v for k, v in presents.items()},
                "enabled": sorted(self.enabled),
                "enabled_now": enabled_now,
                "torque_readback": torque_readback,
                "errors": errors,
                "retries": retries,
                "tripped": self.tripped,
            }

    def cmd_park(self, req: dict) -> dict:
        raw = req.get("targets")
        if not isinstance(raw, dict) or not raw:
            return {"ok": False, "error": "targets_required"}
        timeout_s = req.get("timeout_s")
        timeout_s = 30.0 if timeout_s is None else max(0.1, float(timeout_s))
        parsed: Dict[int, float] = {}
        with self.lock:
            if not self.enabled:
                return {"ok": False, "error": "no_enabled_servos"}
            for k, v in raw.items():
                try:
                    sid = int(k)
                except (TypeError, ValueError):
                    return {"ok": False, "error": "bad_id: {}".format(k)}
                if sid not in self.whitelist:
                    return {"ok": False, "error": "id_{}_not_whitelisted".format(sid)}
                if sid not in self.enabled:
                    return {"ok": False, "error": "id_{}_not_enabled".format(sid)}
                if isinstance(v, bool):
                    return {"ok": False, "error": "bad_tick"}
                try:
                    fv = float(v)
                except (TypeError, ValueError):
                    return {"ok": False, "error": "bad_tick"}
                if math.isnan(fv) or math.isinf(fv):
                    return {"ok": False, "error": "non_finite_tick"}
                parsed[sid] = clamp_tick(fv)
            if not set(self.enabled).issubset(set(parsed.keys())):
                missing = sorted(set(self.enabled) - set(parsed.keys()))
                return {"ok": False, "error": "missing_enabled_ids: {}".format(missing)}
            self.park_targets = parsed
            self.park_result = None
            self.park_event.clear()
            self.park_started_ts = time.perf_counter()
            self.park_frames = 0
            # 回位期间停止 UDP 推流覆盖（清掉旧目标，防止回位完成后又跳回流式目标）
            self.udp_targets = None
            self.last_udp_recv_ts = None
            self.prev_udp_rx_ts = None
            self.watchdog_holding = False

        deadline = time.monotonic() + timeout_s
        while not self.park_event.wait(0.05):
            if self.tripped or not self.running:
                break
            if time.monotonic() >= deadline:
                break
        with self.lock:
            if self.park_event.is_set() and self.park_result is not None:
                resp = dict(self.park_result)
                resp["ok"] = True
                # 回位结束后回读真实 present_position，报告实际到位误差
                rb_targets = {int(k): int(round(v))
                              for k, v in parsed.items()}
                resp.update(self._readback_positions_locked(rb_targets))
                self.park_result = dict(resp)
            else:
                self.park_targets = None
                self.channel.hold()
                resp = {"ok": False, "error": "park_timeout_or_stopped",
                        "elapsed_s": round(time.perf_counter()
                                           - (self.park_started_ts or time.perf_counter()), 3),
                        "output": {str(k): v for k, v in sorted(self.channel.out.items())}}
            resp["tripped"] = self.tripped
        return resp

    # ----- UDP 接收线程 -----

    def _udp_thread_main(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((self.bind_host, self.udp_port))
            sock.settimeout(0.2)
        except OSError as exc:
            self.udp_error = "bind_failed: {}".format(exc)
            self.log("UDP " + self.udp_error)
            try:
                sock.close()
            except OSError:
                pass
            return
        self._udp_sock = sock
        self.log("UDP listening on {}:{}".format(self.bind_host, self.udp_port))
        try:
            while self.running and not self.tripped:
                try:
                    data, addr = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    if not self.running or self.tripped:
                        break
                    continue
                now = time.perf_counter()
                with self.lock:
                    self.udp_packets += 1
                    try:
                        msg = json.loads(data.decode("utf-8", errors="replace"))
                    except Exception:
                        self.udp_rejected += 1
                        continue
                    if not isinstance(msg, dict):
                        self.udp_rejected += 1
                        continue
                    seq = msg.get("seq")
                    if isinstance(seq, bool) or not isinstance(seq, int):
                        self.udp_rejected += 1
                        continue
                    if seq <= self.last_udp_seq:
                        self.udp_old_dropped += 1
                        continue
                    raw_targets = msg.get("targets")
                    if not isinstance(raw_targets, dict) or not raw_targets:
                        self.udp_rejected += 1
                        continue
                    parsed: Dict[int, float] = {}
                    bad = False
                    for k, v in raw_targets.items():
                        try:
                            sid = int(k)
                            fv = float(v)
                        except (TypeError, ValueError):
                            bad = True
                            break
                        if isinstance(v, bool) or math.isnan(fv) or math.isinf(fv):
                            bad = True
                            break
                        if sid not in self.whitelist or sid not in self.enabled:
                            bad = True
                            break
                        clamped = clamp_tick(fv)
                        if abs(clamped - fv) > 1e-6:
                            self.udp_clamped_count += 1
                        parsed[sid] = clamped
                    if bad or not parsed:
                        self.udp_rejected += 1
                        continue
                    if self.last_udp_seq > 0 and seq > self.last_udp_seq + 1:
                        self.udp_lost_estimate += seq - self.last_udp_seq - 1
                    self.last_udp_seq = seq
                    self.last_udp_repr_seq = seq
                    if self.prev_udp_rx_ts is not None:
                        rx_dt = now - self.prev_udp_rx_ts
                        if rx_dt >= 0.0:
                            self.udp_rx_dt.append(rx_dt)
                    self.prev_udp_rx_ts = now
                    self.last_udp_recv_ts = now
                    self.last_udp_sender = addr
                    if self.udp_targets is None:
                        self.udp_targets = {}
                    self.udp_targets.update(parsed)
                    self.udp_accepted += 1
        finally:
            try:
                sock.close()
            except OSError:
                pass
            self.log("UDP receiver stopped")

    # ----- 本地 50Hz 平滑循环线程 -----

    def _loop_tick_locked(self, now: float, dt: float) -> None:
        if self.tripped:
            return
        mode = "idle"
        targets: Optional[Dict[int, float]] = None
        if self.park_targets is not None:
            targets = self.park_targets
            mode = "park"
        elif self.udp_targets is not None and self.last_udp_recv_ts is not None:
            if now - self.last_udp_recv_ts <= WATCHDOG_S:
                targets = self.udp_targets
                mode = "udp"
            else:
                mode = "hold"

        if mode in ("udp", "park") and targets:
            if self.watchdog_holding:
                self.watchdog_holding = False
            t_use = {sid: val for sid, val in targets.items()
                     if sid in self.channel.y}
            if t_use:
                out, info = self.channel.step(t_use, dt)
                for sid, was_clamped in info["clamped"].items():
                    if was_clamped:
                        self.loop_clamp_hits += 1
                for sid, limited in info["rate_limited"].items():
                    if limited:
                        self.loop_limit_hits += 1
                for sid in sorted(out.keys()):
                    want = int(out[sid])
                    if self.written_tick.get(sid) == want:
                        continue
                    ok_w, msg = self._write_and_check(
                        sid, "goal",
                        lambda sid=sid, want=want:
                        self.bus.write_goal_position(sid, want))
                    if not ok_w:
                        prev = int(self.written_tick.get(sid, want))
                        # 回滚插值状态，保证下一次写入相对实际已下发位置仍受限
                        self.channel.out[sid] = prev
                        self.channel.y[sid] = float(prev)
                        self.channel.v[sid] = 0.0
                        if self.tripped:
                            return
                        continue
                    self.written_tick[sid] = want
                    self.loop_write_frames += 1
                    self.writes_total += 1
                    self._note_success()

            if self.park_targets is not None:
                self.park_frames += 1
                if all(self.channel.out.get(sid) == int(round(t))
                       for sid, t in self.park_targets.items()):
                    self.park_result = {
                        "ok": True,
                        "reached": True,
                        "frames": self.park_frames,
                        "elapsed_s": round(
                            now - (self.park_started_ts or now), 3),
                        "output": {str(k): v for k, v in
                                   sorted(self.channel.out.items())},
                    }
                    self.park_targets = None
                    self.channel.hold()
                    self.park_event.set()
        else:
            if mode == "hold":
                if not self.watchdog_holding:
                    self.watchdog_holding = True
                    self.watchdog_hold_events += 1
                    self.channel.hold()
                    self.log("UDP watchdog hold (no valid target for >{:.1f}s)".format(
                        WATCHDOG_S))
                self.watchdog_hold_ticks += 1
            # idle：不回位、不写入（保持最后目标）

    def _loop_thread_main(self) -> None:
        period = self.loop_period
        prev = time.perf_counter()
        next_t = prev + period
        while self.running and not self.tripped:
            # 等待到下一节拍：长等待 sleep，最后 ≤1ms 忙等降低抖动
            while True:
                now = time.perf_counter()
                if not self.running or self.tripped:
                    break
                rem = next_t - now
                if rem <= 0:
                    break
                if rem > 0.002:
                    time.sleep(rem - 0.001)
                # 最后 1ms 忙等
            if not self.running or self.tripped:
                break
            tick_t = time.perf_counter()
            dt_raw = tick_t - prev
            dt = dt_raw if dt_raw > 1e-5 else period
            work0 = time.perf_counter()
            with self.lock:
                self._loop_tick_locked(tick_t, dt)
            work = time.perf_counter() - work0
            with self.lock:
                self.loop_dt.append(dt)
                self.loop_work.append(work)
                self.loop_ticks += 1
            prev = tick_t
            next_t += period
            if next_t < tick_t:
                missed = int((tick_t - next_t) / period) + 1
                self.loop_overruns += missed
                next_t = tick_t + period
        self.log("local loop stopped")

    # ----- 线程管理 -----

    def start_background(self) -> None:
        t_udp = threading.Thread(target=self._udp_thread_main, daemon=True,
                                 name="stream-udp-rx")
        t_loop = threading.Thread(target=self._loop_thread_main, daemon=True,
                                  name="stream-local-loop")
        self._threads = [t_udp, t_loop]
        t_udp.start()
        t_loop.start()

    def stop_background(self, timeout: float = 1.5) -> None:
        self.running = False
        us = self._udp_sock
        if us is not None:
            try:
                us.close()
            except OSError:
                pass
        for t in self._threads:
            try:
                t.join(timeout=timeout)
            except RuntimeError:
                pass
        with self.lock:
            self.bus.close()

    # ----- TCP 服务 -----

    def stop(self, *_args) -> None:
        self.running = False

    def serve_tcp(self) -> None:
        lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        lsock.bind((self.bind_host, self.port))
        lsock.listen(4)
        lsock.settimeout(0.5)
        self._tcp_sock = lsock
        self.log("TCP listening on {}:{} (udp={}, loop={:g}Hz, smooth={:g}ms, serial={})".format(
            self.bind_host, self.port, self.udp_port, self.loop_hz,
            self.smooth_settle_ms, self.bus.port))
        try:
            while self.running and not self.tripped:
                try:
                    conn, addr = lsock.accept()
                except socket.timeout:
                    continue
                except OSError:
                    if not self.running:
                        break
                    raise
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(0.5)
                self.log("client connected {}".format(addr))
                try:
                    self.handle_conn(conn)
                finally:
                    try:
                        conn.close()
                    except OSError:
                        pass
                    self.log("client disconnected")
        finally:
            try:
                lsock.close()
            except OSError:
                pass
            self._tcp_sock = None
            self.log("TCP stopped (tripped={})".format(self.tripped))

    def handle_conn(self, conn: socket.socket) -> None:
        buf = b""
        while self.running and not self.tripped:
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buf += chunk
            if len(buf) > 65536:
                self.log("request too large, dropping client")
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    req = json.loads(line.decode("utf-8", errors="replace"))
                except Exception as exc:
                    resp, exit_now = {"ok": False, "error": "bad_json: {}".format(exc)}, False
                else:
                    resp, exit_now = self.dispatch(req)
                try:
                    conn.sendall((json.dumps(resp, ensure_ascii=False) + "\n").encode("utf-8"))
                except OSError:
                    return
                if exit_now:
                    return
            if self.tripped:
                return


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------

def selftest() -> None:
    fr = bytes(build_read(1, ADDR_PRESENT_POSITION, 4))
    assert fr[:4] == b"\xff\x00\xfd\x00", fr.hex()
    assert fr[4] == 1
    ln = fr[5] | (fr[6] << 8)
    assert ln == 7, ln
    assert len(fr) == 7 + ln
    assert fr[7] == CMD_READ
    raw = bytes([0x11, 0xFF, 0x00, 0xFD, 0x22])
    st = apply_stuffing(raw)
    assert st == bytes([0x11, 0xFF, 0x00, 0xFD, 0xFD, 0x22])
    assert remove_stuffing(st) == raw
    payload = bytes([INST_STATUS, 0x00]) + bytes(u32(2048))
    body = bytearray([0xFF, 0x00, 0xFD, 0x00, 3, (len(payload) + 2) & 0xFF,
                      ((len(payload) + 2) >> 8) & 0xFF])
    body += payload
    body += bytes(crc16(bytes(body)))
    frames, rest = extract_status_frames(bytearray(body))
    assert len(frames) == 1 and frames[0]["id"] == 3, frames
    assert parse_u32_le(frames[0]["params"][:4]) == 2048
    assert not rest
    frames, rest = extract_status_frames(bytearray(body[:-2]))
    assert not frames and bytes(rest) == bytes(body[:-2])
    assert clamp_tick(-5) == MIN_TICK and clamp_tick(99999) == MAX_TICK
    srv = StreamServer(SerialBus("/nonexistent"), 0, whitelist={3, 12})
    assert srv.whitelist == frozenset({3}), srv.whitelist
    resp, _ = srv.dispatch({"cmd": "read_positions", "ids": [12]})
    assert not resp["ok"] and "not_whitelisted" in resp.get("error", "")
    resp, _ = srv.dispatch({"cmd": "write", "targets": {"3": 2000}})
    assert not resp["ok"]

    # ---- 新增：WRITE STATUS 校验 / 已知 0x10 / timeout / enable 回读 / park 回读 ----
    class _FakeSerialBus(SerialBus):
        def __init__(self, reply=(b"", 0, None)):
            super().__init__("/nonexistent")
            self.fd = 0
            self.reply = reply
            self.sent = []
            self.drained = 0
        def drain(self):
            self.drained += 1
        def write_bytes(self, data):
            self.sent.append(bytes(data))
        def _read_status_frame(self, dev_id, timeout, expect_params=None):
            return self.reply

    fsb = _FakeSerialBus()
    assert fsb.write_goal_position(3, 2015) == (0, None)
    assert fsb.drained == 1 and fsb.sent and fsb.sent[0][4] == 3
    assert fsb.write_torque_enable(3, True) == (0, None)
    assert bytes(fsb.sent[-1]) == bytes(build_write(3, ADDR_TORQUE_ENABLE, [1]))
    fsb.reply = (b"", 0x10, None)
    assert fsb.write_goal_position(3, 2015) == (0x10, None)
    fsb.reply = (None, None, "timeout")
    assert fsb.write_goal_position(3, 2015) == (None, "timeout")
    fsb.reply = (bytes(u32(2015)), 0, None)
    assert fsb.read_register(3, ADDR_PRESENT_POSITION, 4) == (2015, 0, None)
    fsb.reply = (b"\x01", 0, None)
    assert fsb.read_register(3, ADDR_TORQUE_ENABLE, 1) == (1, 0, None)

    class _FakeBus:
        def __init__(self, presents=None, torque_after=1,
                     fail_goal=None, fail_torque=None,
                     status_err_goal=None, status_err_torque=None):
            self.port = "FAKE"
            self._open = True
            self.presents = dict(presents or {3: 2015, 6: 2097, 8: 2085, 13: 1093})
            self.torque = {sid: 1 for sid in self.presents}
            self.goal = dict(self.presents)
            self.torque_after = torque_after
            self.fail_goal = dict(fail_goal or {})
            self.fail_torque = dict(fail_torque or {})
            self.status_err_goal = dict(status_err_goal or {})
            self.status_err_torque = dict(status_err_torque or {})
            self.write_log = []
            self.read_log = []
        def is_open(self):
            return self._open
        def close(self):
            self._open = False
        def write_goal_position(self, sid, tick, timeout=None):
            self.write_log.append(("goal", sid, tick))
            if sid in self.fail_goal:
                return self.fail_goal[sid]
            if sid in self.status_err_goal:
                return self.status_err_goal[sid], None
            self.goal[sid] = tick
            return 0, None
        def write_torque_enable(self, sid, enable, timeout=None):
            self.write_log.append(("torque", sid, enable))
            if sid in self.fail_torque:
                return self.fail_torque[sid]
            if sid in self.status_err_torque:
                return self.status_err_torque[sid], None
            self.torque[sid] = self.torque_after if enable else 0
            return 0, None
        def read_position(self, sid, timeout=None):
            val, err, reason = self.read_register(
                sid, ADDR_PRESENT_POSITION, POSITION_LENGTH, timeout=timeout)
            return (int(val) if val is not None else None), err, reason
        def read_register(self, sid, addr, length, timeout=None):
            self.read_log.append(("read", sid, addr, length))
            if addr == ADDR_PRESENT_POSITION:
                if sid not in self.presents:
                    return None, None, "timeout"
                return int(self.presents[sid]), 0, None
            if addr == ADDR_TORQUE_ENABLE:
                if sid not in self.torque:
                    return None, None, "timeout"
                return int(self.torque[sid]), 0, None
            return None, None, "bad_addr"

    # 1) enable 成功：两次 WRITE 都校验 STATUS + torque_enable 回读 == 1
    okbus = _FakeBus()
    oksrv = StreamServer(okbus, 0, whitelist={3, 6, 8, 13}, group="arm")
    okresp, _ = oksrv.dispatch({"cmd": "enable", "ids": [3, 6], "enable": True})
    assert okresp["ok"] and okresp["enabled"] == [3, 6], okresp
    assert okresp["torque_readback"] == {"3": 1, "6": 1}, okresp
    assert oksrv.writes_attempted == 4 and oksrv.writes_total == 4
    assert oksrv.writes_failed == 0 and oksrv.write_status_errors == 0
    assert oksrv.status_dict()["write_status"]["errors_nonzero"] == 0

    # 2) 已知 0x10：接受但必须计数/记录，不能静默当成功
    bus10 = _FakeBus(status_err_goal={3: 0x10})
    srv10 = StreamServer(bus10, 0, whitelist={3}, group="arm")
    r10, _ = srv10.dispatch({"cmd": "enable", "ids": [3], "enable": True})
    assert r10["ok"] and r10["enabled"] == [3], r10
    assert srv10.write_status_known == 1 and srv10.write_status_errors == 0
    assert srv10.writes_attempted == 2 and srv10.writes_total == 2
    st10 = srv10.status_dict()
    assert st10["write_status"]["known_ignored_0x10"] == 1
    assert st10["write_status"]["events_by_id"]["3"]["enable-goal:0x10"] == 1

    # 3) 非零错误码（非 0x10）：拒绝并计入 errors/writes_failed
    buserr = _FakeBus(status_err_goal={3: 0x05})
    srverr = StreamServer(buserr, 0, whitelist={3}, group="arm")
    rerr, _ = srverr.dispatch({"cmd": "enable", "ids": [3], "enable": True})
    assert not rerr["ok"] and rerr["enabled"] == [], rerr
    assert "status_error_0x05" in rerr["errors"]["3"], rerr
    assert srverr.write_status_errors == 1 and srverr.writes_failed == 1
    assert srverr.writes_total == 0

    # 4) STATUS 超时：拒绝并计入 write_timeouts
    bust = _FakeBus(fail_goal={3: (None, "timeout")})
    srvt = StreamServer(bust, 0, whitelist={3}, group="arm")
    rt, _ = srvt.dispatch({"cmd": "enable", "ids": [3], "enable": True})
    assert not rt["ok"] and srvt.write_timeouts == 1
    assert srvt.writes_failed == 1 and rt["enabled"] == []

    # 5) enable 后 torque_enable 回读 != 1：拒绝使能（不只看写入计数）
    busr = _FakeBus(torque_after=0)
    srvr = StreamServer(busr, 0, whitelist={3}, group="arm")
    rrb, _ = srvr.dispatch({"cmd": "enable", "ids": [3], "enable": True})
    assert not rrb["ok"] and rrb["enabled"] == [], rrb
    assert "torque_readback_mismatch" in rrb["errors"]["3"], rrb

    # 6) 循环写：成功才更新 written_tick；错误时回滚 channel 状态
    busl = _FakeBus()
    srvl = StreamServer(busl, 0, whitelist={3}, group="arm")
    srvl.enabled.add(3)
    srvl.channel.y[3] = 2015.0
    srvl.channel.v[3] = 0.0
    srvl.channel.out[3] = 2015
    srvl.written_tick[3] = 2015
    now = time.perf_counter()
    srvl.udp_targets = {3: 2200.0}
    srvl.last_udp_recv_ts = now
    srvl._loop_tick_locked(now, 0.02)
    assert srvl.written_tick[3] > 2015 and srvl.writes_total == 1
    busl.status_err_goal[3] = 0x04
    prev_out = srvl.channel.out[3]
    prev_written = srvl.written_tick[3]
    srvl._loop_tick_locked(now + 0.02, 0.02)
    assert srvl.written_tick[3] == prev_written
    assert srvl.channel.out[3] == prev_out
    assert srvl.write_status_errors == 1 and srvl.writes_failed == 1

    # 7) park 回读误差与容差
    busp = _FakeBus(presents={3: 2030, 6: 2097})
    srvp = StreamServer(busp, 0, whitelist={3, 6}, group="arm")
    rb = srvp._readback_positions_locked({3: 2015, 6: 2097})
    assert rb["readback"] == {"3": 2030, "6": 2097}, rb
    assert rb["readback_error_tick"] == {"3": 15, "6": 0}, rb
    assert rb["readback_max_abs_error_tick"] == 15
    assert rb["readback_within_tolerance"] is True
    busp.presents[3] = 2050
    rb2 = srvp._readback_positions_locked({3: 2015, 6: 2097})
    assert rb2["readback_max_abs_error_tick"] == 35
    assert rb2["readback_within_tolerance"] is False
    del busp.presents[6]
    rb3 = srvp._readback_positions_locked({6: 2097})
    assert not rb3["readback_within_tolerance"]
    assert "6" in rb3["readback_errors"]

    # 8) cmd_park 完整流程：park_result 附带 present_position 回读误差
    buspk = _FakeBus(presents={3: 2030})
    srvpk = StreamServer(buspk, 0, whitelist={3}, group="arm")
    srvpk.enabled.add(3)
    srvpk.channel.y[3] = 2015.0
    srvpk.channel.v[3] = 0.0
    srvpk.channel.out[3] = 2015
    srvpk.written_tick[3] = 2015
    park_box = {}
    pt = threading.Thread(target=lambda: park_box.update(
        srvpk.dispatch({"cmd": "park", "targets": {"3": 2015},
                        "timeout_s": 2.0})[0]))
    pt.start()
    deadline = time.monotonic() + 1.0
    while srvpk.park_event.is_set() is False and time.monotonic() < deadline:
        now = time.perf_counter()
        srvpk._loop_tick_locked(now, 0.02)
        time.sleep(0.005)
    pt.join(timeout=2.0)
    assert park_box.get("ok") is True, park_box
    assert park_box.get("readback") == {"3": 2030}, park_box
    assert park_box.get("readback_error_tick") == {"3": 15}, park_box
    assert park_box.get("readback_max_abs_error_tick") == 15, park_box
    assert park_box.get("readback_within_tolerance") is True, park_box

    print("stream_server selftest: OK")


def once_read_main(port: str, ids: List[int], timeout: float) -> int:
    bus = SerialBus(port, read_timeout=timeout)
    t0 = time.perf_counter()
    result = {"ok": True, "port": port, "positions": {}, "errors": {}}
    try:
        bus.open()
        for sid in ids:
            tick, err_code, reason = bus.read_position(sid)
            if tick is None:
                result["errors"][str(sid)] = reason or "read_failed"
            else:
                result["positions"][str(sid)] = int(tick)
        result["ok"] = not result["errors"]
    except OSError as exc:
        result["ok"] = False
        result["error"] = str(exc)
    finally:
        bus.close()
    result["elapsed_s"] = round(time.perf_counter() - t0, 6)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result.get("ok") else 1


def bench_read_main(port: str, ids: List[int], rounds: int, timeout: float) -> int:
    """只读串口基准：连续多轮读取 4 路 present_position（不写任何舵机寄存器）。"""
    bus = SerialBus(port, read_timeout=timeout)
    samples = []
    fails = 0
    try:
        bus.open()
        for _ in range(3):
            for sid in ids:
                bus.read_position(sid)
        for _ in range(max(1, int(rounds))):
            t0 = time.perf_counter()
            ok = True
            for sid in ids:
                tick, _err, _reason = bus.read_position(sid)
                if tick is None:
                    ok = False
            dt = time.perf_counter() - t0
            if ok:
                samples.append(dt)
            else:
                fails += 1
    except OSError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    finally:
        bus.close()
    vals = sorted(samples)
    if not vals:
        print(json.dumps({"ok": False, "rounds": rounds, "fails": fails},
                         ensure_ascii=False))
        return 1
    idx = max(0, min(len(vals) - 1, int(round(0.95 * (len(vals) - 1)))))
    print(json.dumps({
        "ok": fails == 0,
        "port": port,
        "ids": ids,
        "rounds": rounds,
        "fails": fails,
        "round_ms": {
            "min": round(vals[0] * 1000, 3),
            "avg": round(sum(vals) / len(vals) * 1000, 3),
            "p95": round(vals[idx] * 1000, 3),
            "max": round(vals[-1] * 1000, 3),
        },
        "budget_20ms_ok": bool(vals[-1] * 1000 < 20.0),
    }, ensure_ascii=False))
    return 0 if fails == 0 else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default=DEFAULT_BIND,
                    help="监听地址（局域网直连用 0.0.0.0；仅本机用 127.0.0.1）")
    ap.add_argument("--group", choices=("arm", "head", "custom"), default="arm",
                    help="白名单分组：arm={3,6,8,13}（默认），head={1,2,11}（临时头部标定），"
                         "custom=仅 --candidate-ids 显式批准的候选 ID")
    ap.add_argument("--candidate-ids", default="",
                    help="--group custom 时批准测试的候选 ID，逗号分隔（如 1,11,12,14,15,16,17）")
    ap.add_argument("--port", type=int, default=DEFAULT_TCP_PORT,
                    help="TCP 控制端口")
    ap.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT,
                    help="UDP 实时目标推流端口")
    ap.add_argument("--loop-hz", type=float, default=DEFAULT_LOOP_HZ,
                    help="控制盒本地插值循环频率（默认 50Hz）")
    ap.add_argument("--smooth-ms", type=float, default=DEFAULT_SMOOTH_MS,
                    help="临界阻尼二阶平滑 95%% 阶跃响应时间（ms，默认 70）；"
                         "0 = 关闭本地插值直接透传（仍保留本地步进/速度限幅）")
    ap.add_argument("--serial", default=None,
                    help="舵机串口路径（默认优先 by-id 稳定路径）")
    ap.add_argument("--read-timeout", type=float, default=READ_TIMEOUT_S)
    ap.add_argument("--max-errors", type=int, default=MAX_CONSECUTIVE_ERRORS)
    ap.add_argument("--once-read", action="store_true",
                    help="一次性只读指定 IDs 后退出（延迟基线测试用）")
    ap.add_argument("--bench-read", action="store_true",
                    help="只读串口多轮基准测试后退出（不动舵机）")
    ap.add_argument("--bench-rounds", type=int, default=100)
    ap.add_argument("--ids", default=None)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        selftest()
        return 0

    active_whitelist = GROUP_WHITELISTS.get(args.group)
    if args.group == "custom":
        try:
            cand = [int(x) for x in str(args.candidate_ids or "").split(",")
                    if x.strip()]
        except ValueError:
            print("bad --candidate-ids", file=sys.stderr)
            return 2
        if not cand:
            print("--group custom 需要 --candidate-ids", file=sys.stderr)
            return 2
        bad = [i for i in cand if i not in ALL_INSTALLED_IDS]
        if bad:
            print("--candidate-ids 含未安装/非法 ID: {}".format(bad), file=sys.stderr)
            return 2
        active_whitelist = frozenset(cand)
    ids_arg = args.ids if args.ids is not None else ",".join(
        str(i) for i in sorted(active_whitelist))
    try:
        ids = [int(x) for x in str(ids_arg).split(",") if x.strip()]
    except ValueError:
        print("bad --ids", file=sys.stderr)
        return 2
    if any(i not in active_whitelist for i in ids):
        print("--ids 只能包含当前分组白名单 {}（group={}）".format(
            sorted(active_whitelist), args.group), file=sys.stderr)
        return 2

    port = args.serial or (DEFAULT_SERIAL
                           if (DEFAULT_SERIAL and os.path.exists(DEFAULT_SERIAL))
                           else find_servo_port())
    if not port:
        print(json.dumps({"ok": False, "error": "no_servo_serial"}, ensure_ascii=False))
        return 1

    if args.once_read:
        return once_read_main(port, ids, args.read_timeout)
    if args.bench_read:
        return bench_read_main(port, ids, args.bench_rounds, args.read_timeout)

    bus = SerialBus(port, read_timeout=args.read_timeout)
    try:
        bus.open()
    except Exception as exc:
        print("[stream_server] open failed {}: {}".format(port, exc), flush=True)
        return 1

    server = StreamServer(
        bus, port=args.port, whitelist=active_whitelist, group=args.group,
        max_errors=args.max_errors, bind_host=args.bind,
        udp_port=args.udp_port, loop_hz=args.loop_hz,
        smooth_settle_ms=args.smooth_ms)

    def _on_signal(signum, _frame):
        server.log("signal {} received, stopping".format(signum))
        server.stop()

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)
    try:
        signal.signal(signal.SIGPIPE, signal.SIG_IGN)
    except (AttributeError, ValueError):
        pass
    try:
        server.start_background()
        server.serve_tcp()
    finally:
        server.stop_background()
        bus.close()
        server.log("stopped (serial closed, tripped={})".format(server.tripped))
    return 0


if __name__ == "__main__":
    sys.exit(main())
