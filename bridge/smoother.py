#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""控制盒本地平滑插值（纯标准库；设备端与 PC 离线仿真共用）。

二阶临界阻尼滤波器（临界阻尼，无超调/不振铃）+ 本地软限位/步进/速度限幅：
    e(t) = y(t) - target
    e'' + 2*omega*e' + omega^2*e = 0
    e(0) = e0, e'(0) = v0

解析解（target 在一个步长内视为常数，dt 任意大也数值稳定）：
    e(t) = (e0 + (v0 + omega*e0)*t) * exp(-omega*t)
    v(t) = (v0 - omega*(v0 + omega*e0)*t) * exp(-omega*t)

参数 settle_ms = 阶跃响应达到 95% 的时间（毫秒）：
    omega*n = 4.744 / (settle_ms / 1000)
默认 70ms（用户建议 60–80ms 区间内，延迟小且不振铃）。
settle_ms <= 0 时关闭平滑（直接透传目标 tick），但仍执行本地 step/speed/clamp 限幅。

每帧还要经过与 PC 安全层一致的硬限幅：
    tick clamp [50, 3600]；单帧步进 <= 6°；角速度 <= 45°/s（按真实 dt）。
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

MIN_TICK = 50.0
MAX_TICK = 3600.0
POS_MAX = 4095.0
DEG_MAX = 360.0
TICKS_PER_DEG = POS_MAX / DEG_MAX
DEG_PER_TICK = DEG_MAX / POS_MAX
_SETTLE_CONST = 4.744   # 临界阻尼二阶系统 95% 阶跃响应 ≈ 4.744 / omega


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def clamp_tick(v: float) -> float:
    return clamp(float(v), MIN_TICK, MAX_TICK)


class SmoothedChannel:
    """多舵机平滑插值通道：y/v 为连续 tick 状态，out 为最近一次下发整数 tick。"""

    def __init__(self, settle_ms: float = 70.0,
                 min_tick: float = MIN_TICK, max_tick: float = MAX_TICK,
                 max_step_deg: float = 6.0,
                 max_speed_deg_s: float = 45.0) -> None:
        self.settle_ms = float(settle_ms)
        self.omega = (_SETTLE_CONST / (self.settle_ms / 1000.0)
                      if self.settle_ms > 0 else 0.0)
        self.min_tick = float(min_tick)
        self.max_tick = float(max_tick)
        self.max_step_deg = float(max_step_deg)
        self.max_speed_deg_s = float(max_speed_deg_s)
        self.y: Dict[int, float] = {}
        self.v: Dict[int, float] = {}
        self.out: Dict[int, int] = {}

    def reset(self, values: Dict[int, float]) -> None:
        self.y = {}
        self.v = {}
        self.out = {}
        for sid, val in values.items():
            tick = int(round(clamp(float(val), self.min_tick, self.max_tick)))
            self.y[int(sid)] = float(tick)
            self.v[int(sid)] = 0.0
            self.out[int(sid)] = tick

    def hold(self) -> None:
        """看门狗/空闲：冻结在当前已下发位置并清速度，之后从当前位置平滑恢复。"""
        for sid in list(self.out.keys()):
            self.y[sid] = float(self.out[sid])
            self.v[sid] = 0.0

    def step(self, targets: Dict[int, float], dt: float
             ) -> Tuple[Dict[int, int], Dict[str, dict]]:
        """推进一个本地循环节拍。

        只推进已在 y 里的舵机（即已使能/已 seed 的通道）；targets 里缺少某路
        则保持该路输出不变。返回 (new_out, info)。
        """
        dt = float(dt)
        if not (dt > 1e-9):
            dt = 1e-9
        info = {"clamped": {}, "rate_limited": {}, "changed": {}}
        new_out: Dict[int, int] = {}
        omega = self.omega
        for sid in sorted(self.y.keys()):
            if sid not in targets:
                new_out[sid] = self.out[sid]
                continue
            raw_target = float(targets[sid])
            if math.isnan(raw_target) or math.isinf(raw_target):
                new_out[sid] = self.out[sid]
                continue
            target = clamp(raw_target, self.min_tick, self.max_tick)
            info["clamped"][sid] = abs(target - raw_target) > 1e-6

            y = self.y[sid]
            v = self.v[sid]
            if omega <= 0.0:
                y_new = target
                v_new = 0.0
            else:
                e0 = y - target
                b = v + omega * e0
                decay = math.exp(-omega * dt)
                e_new = (e0 + b * dt) * decay
                v_new = (v - omega * b * dt) * decay
                y_new = target + e_new

            limit = min(self.max_step_deg,
                        self.max_speed_deg_s * dt) * TICKS_PER_DEG
            want_tick = int(round(clamp(y_new, self.min_tick, self.max_tick)))
            prev_out = self.out[sid]
            delta = want_tick - prev_out
            limited = False
            if abs(delta) > limit:
                want_tick = prev_out + int(math.copysign(limit, delta))
                want_tick = int(round(clamp(want_tick, self.min_tick, self.max_tick)))
                limited = True
            # 限幅后同步滤波状态，防止积分/速度继续累积（无 windup）
            if limited:
                y_new = float(want_tick)
                v_new = 0.0
            self.y[sid] = y_new
            self.v[sid] = v_new
            self.out[sid] = want_tick
            new_out[sid] = want_tick
            info["clamped"][sid] = bool(info["clamped"].get(sid))
            info["rate_limited"][sid] = limited
            info["changed"][sid] = (want_tick != prev_out)
        return new_out, info


# ---------------------------------------------------------------------------
# 自测
# ---------------------------------------------------------------------------

def selftest() -> None:
    # 1) 阶跃响应临界阻尼：单调、无超调、95% 时间接近 settle_ms
    ch = SmoothedChannel(settle_ms=70.0, max_step_deg=1000.0,
                         max_speed_deg_s=100000.0)
    ch.reset({3: 1000.0})
    t = 0.0
    dt = 0.001
    prev = 1000.0
    y70 = None
    for _ in range(400):
        out, _info = ch.step({3: 2000.0}, dt)
        t += dt
        if y70 is None and t >= 0.07 - 1e-9:
            y70 = ch.y[3]
        assert ch.y[3] >= prev - 1e-9, "must be monotonic (no overshoot)"
        assert ch.y[3] <= 2000.0 + 1e-6, "must not overshoot target"
        prev = ch.y[3]
    # 95% 处（t=70ms）y 应在 1950 附近
    assert y70 is not None and 1940.0 <= y70 <= 1960.0, y70
    assert ch.y[3] > 1999.0, ch.y[3]

    # 2) 本地限速：大阶跃被单帧步进/速度限制，且 clamp [50,3600]
    ch2 = SmoothedChannel(settle_ms=70.0, max_step_deg=6.0,
                          max_speed_deg_s=45.0)
    ch2.reset({3: 2000.0})
    for _ in range(50):
        out, _ = ch2.step({3: 3600.0}, 0.02)
        assert 2000 <= out[3] <= 3600
        prev = ch2.out[3]
    # 20ms 帧下速度限制 45°/s * 0.02 = 0.9° = 10.24 tick -> 单帧最多 10~11 tick
    ch3 = SmoothedChannel(settle_ms=70.0)
    ch3.reset({3: 1000.0})
    out, info = ch3.step({3: 3000.0}, 0.02)
    assert 1000 < out[3] <= 1012, out
    assert info["rate_limited"][3] is True
    # 超软限位 clamp
    ch3.reset({3: 1000.0})
    for _ in range(400):
        out, _ = ch3.step({3: 99999.0}, 0.02)
        assert out[3] <= 3600
        if out[3] == 3600:
            break
    assert ch3.out[3] == 3600

    # 3) hold 清速度
    ch4 = SmoothedChannel(settle_ms=70.0)
    ch4.reset({3: 1000.0})
    for _ in range(5):
        ch4.step({3: 2000.0}, 0.02)
    out_before = ch4.out[3]
    ch4.hold()
    assert ch4.out[3] == out_before and ch4.v[3] == 0.0
    assert ch4.y[3] == float(out_before)

    # 4) settle_ms=0：直接透传（小目标立即到位），大目标仍受本地限幅
    ch5 = SmoothedChannel(settle_ms=0.0)
    ch5.reset({3: 1000.0})
    out, info = ch5.step({3: 1005.0}, 0.02)
    assert out[3] == 1005 and not info["rate_limited"][3], out
    out2, info2 = ch5.step({3: 3000.0}, 0.02)
    assert out2[3] <= 1005 + 11, out2
    assert info2["rate_limited"][3] is True
    print("smoother selftest: OK")


if __name__ == "__main__":
    selftest()
