"""双目 2D → 人体三维上臂单位向量融合与 pitch/roll 解算（纯 numpy/math）。

人体坐标系约定：
    +x = 人的右侧
    +y = 向上
    +z = 向前
自然垂臂基准向量为 (0, -1, 0)。

输入（由各自视角下躯干长度归一化后的上臂向量投影）：
    正面视角 (dx_f, dy_f)      -> x-y 平面投影
    侧视视角 (dz_s, dy_s)      -> z-y 平面投影
    w_f = min(1, dx_f^2 + dy_f^2)
    w_s = min(1, dz_s^2 + dy_s^2)

融合公式：
    dy     = (w_f*dy_f + w_s*dy_s) / (w_f + w_s + 1e-6)
    dx     = dx_f
    dz_mag = sqrt(max(0, 1 - dx^2 - dy^2))
    dz     = w_s*dz_s + (1 - w_s)*sign(dz_s)*dz_mag
    d      = normalize([dx, dy, dz])

退化规则：
    * 正面无效/缺失 -> 只用侧视（dx=0）
    * 侧视无效/缺失 -> 只用正面（dz=0，前/后方向不可判）
    * 两侧都无效 -> 保持上一帧输出；首帧无历史时退回垂臂基准 (0,-1,0)

零位补偿：
    记录站姿垂臂样本的中位数单位向量 d0，构造将 d0 映到 (0,-1,0) 的
    最小旋转矩阵 R_zero；实时输出 d_cal = R_zero @ d，消除侧视 -30° 等
    系统偏置。

平滑与输出：
    d_cal 做 One Euro 滤波后重新单位化：
        dz_clean     = clamp(dz * max(0, 1 - dx^2), -1, 1)
        pitch_deg    = degrees(asin(dz_clean))
                      前举为正、后摆为负；连续无奇点，侧抬(dx≈±1)时
                      平滑归 0°（不再用 atan2(dz,-dy) 在 dy≈0 处爆炸）
        roll_out_deg = degrees(atan2(dx_out, hypot(dy, dz)))
                      右臂 dx_out=+dx，左臂 dx_out=-dx    外展为正

自检：python fusion_3d.py
"""

from __future__ import annotations

import math
import time
from typing import Iterable, Optional, Tuple

import numpy as np

DOWN = np.array([0.0, -1.0, 0.0], dtype=float)
_EPS = 1e-9


def _normalize(v: np.ndarray) -> Optional[np.ndarray]:
    """单位化向量；零向量/非有限返回 None。"""
    v = np.asarray(v, dtype=float)
    if v.shape != (3,) or not np.all(np.isfinite(v)):
        return None
    n = float(np.linalg.norm(v))
    if n < _EPS:
        return None
    return v / n


def _valid_pair(pair) -> Optional[Tuple[float, float]]:
    """校验 (a, b) 投影对：必须是两个有限数，且不是零向量/缺失。"""
    if pair is None:
        return None
    try:
        arr = np.asarray(pair, dtype=float).reshape(-1)
    except (TypeError, ValueError):
        return None
    if arr.size < 2:
        return None
    a, b = float(arr[0]), float(arr[1])
    if not (math.isfinite(a) and math.isfinite(b)):
        return None
    if a * a + b * b < 1e-12:
        return None
    return a, b


def fuse_upper_arm(front_xy, side_zy) -> Optional[np.ndarray]:
    """融合正面 (dx_f,dy_f) 与侧视 (dz_s,dy_s)，返回人体系单位向量 d。

    两个视角都无效时返回 None（调用方保持上一帧）。
    """
    front = _valid_pair(front_xy)
    side = _valid_pair(side_zy)
    if front is None and side is None:
        return None

    if front is not None:
        dx_f, dy_f = front
        w_f = min(1.0, dx_f * dx_f + dy_f * dy_f)
    else:
        dx_f = dy_f = 0.0
        w_f = 0.0

    if side is not None:
        dz_s, dy_s = side
        w_s = min(1.0, dz_s * dz_s + dy_s * dy_s)
    else:
        dz_s = dy_s = 0.0
        w_s = 0.0

    denom = w_f + w_s + 1e-6
    dy = (w_f * dy_f + w_s * dy_s) / denom
    dx = dx_f if front is not None else 0.0

    dz_mag = math.sqrt(max(0.0, 1.0 - dx * dx - dy * dy))
    if side is not None:
        if dz_s > 0.0:
            sgn = 1.0
        elif dz_s < 0.0:
            sgn = -1.0
        else:
            sgn = 0.0
        dz = w_s * dz_s + (1.0 - w_s) * sgn * dz_mag
    else:
        dz = 0.0

    return _normalize(np.array([dx, dy, dz], dtype=float))


def minimal_rotation_matrix(d0, target=DOWN) -> np.ndarray:
    """返回将单位向量 d0 旋转到 target 的最小旋转矩阵（3x3）。"""
    a = _normalize(np.asarray(d0, dtype=float))
    b = _normalize(np.asarray(target, dtype=float))
    if a is None or b is None:
        raise ValueError("d0/target 必须是三维非零向量")

    v = np.cross(a, b)
    c = float(np.dot(a, b))

    if c > 1.0 - 1e-12:
        return np.eye(3)
    if c < -1.0 + 1e-12:
        # 180°：绕任意垂直于 a 的轴旋转
        axis = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 \
            else np.array([0.0, 1.0, 0.0])
        axis = axis - float(np.dot(axis, a)) * a
        n = float(np.linalg.norm(axis))
        if n < _EPS:
            axis = np.array([0.0, 0.0, 1.0])
            n = 1.0
        axis = axis / n
        return 2.0 * np.outer(axis, axis) - np.eye(3)

    vx = np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=float)
    return np.eye(3) + vx + (vx @ vx) * (1.0 / (1.0 + c))


class _OneEuroVec3:
    """三分量 One Euro 过滤器（各分量独立参数化）。"""

    def __init__(self, min_cutoff: float = 1.0, beta: float = 0.05,
                 d_cutoff: float = 1.0, enabled: bool = True) -> None:
        if min_cutoff <= 0.0:
            raise ValueError("min_cutoff 必须 > 0")
        if d_cutoff <= 0.0:
            raise ValueError("d_cutoff 必须 > 0")
        if beta < 0.0:
            raise ValueError("beta 必须 >= 0")
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)
        self.enabled = bool(enabled)
        self._prev_x: Optional[np.ndarray] = None
        self._prev_dx: Optional[np.ndarray] = None
        self._prev_t: Optional[float] = None

    @staticmethod
    def _alpha(cutoff, dt: float):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def reset(self) -> None:
        self._prev_x = None
        self._prev_dx = None
        self._prev_t = None

    def update(self, x: np.ndarray, now: float) -> np.ndarray:
        x = np.asarray(x, dtype=float)
        if not self.enabled:
            self._prev_x = x.copy()
            self._prev_dx = np.zeros(3, dtype=float)
            self._prev_t = float(now)
            return x.copy()

        if self._prev_x is None or self._prev_t is None:
            self._prev_x = x.copy()
            self._prev_dx = np.zeros(3, dtype=float)
            self._prev_t = float(now)
            return x.copy()

        dt = float(now) - self._prev_t
        if dt <= 1e-6:
            dt = 1.0 / 30.0
        dx = (x - self._prev_x) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        edx = a_d * dx + (1.0 - a_d) * self._prev_dx
        cutoff = self.min_cutoff + self.beta * np.abs(edx)
        a = self._alpha(cutoff, dt)
        xhat = a * x + (1.0 - a) * self._prev_x
        self._prev_x = xhat
        self._prev_dx = edx
        self._prev_t = float(now)
        return xhat


def pitch_deg_from_vector(d) -> float:
    """连续无奇点的前/后抬角（度）：前举为正、后摆为负。

    dz_clean = clamp(dz * max(0, 1 - dx^2), -1, 1)
    pitch    = degrees(asin(dz_clean))
    侧抬时 |dx|≈1 → dz_clean→0，pitch 平滑归 0°；前/后举 dx≈0 时保持真值。
    """
    v = np.asarray(d, dtype=float).reshape(-1)
    dx = float(v[0])
    dz = float(v[2])
    dz_clean = max(-1.0, min(1.0, dz * max(0.0, 1.0 - dx * dx)))
    return math.degrees(math.asin(dz_clean))


class Fusion3D:
    """单臂双目融合 → 零位补偿 → One Euro → pitch/roll。

    side: "R"（右臂，dx_out=+dx）或 "L"（左臂，dx_out=-dx）。
    """

    def __init__(self, side: str = "R", min_cutoff: float = 1.0,
                 beta: float = 0.05, d_cutoff: float = 1.0,
                 smoothing: bool = True) -> None:
        s = str(side).strip().upper()
        if s in ("R", "RIGHT"):
            self.side = "R"
        elif s in ("L", "LEFT"):
            self.side = "L"
        else:
            raise ValueError("side 必须是 'R'/'L'")
        self.d0: Optional[np.ndarray] = None
        self.R_zero: np.ndarray = np.eye(3)
        self._filter = _OneEuroVec3(min_cutoff=min_cutoff, beta=beta,
                                    d_cutoff=d_cutoff, enabled=smoothing)
        self._last_output: Optional[dict] = None

    # ---------- 零位标定 ----------

    def calibrate_zero(self, samples: Iterable) -> Tuple[np.ndarray, np.ndarray]:
        """用站姿垂臂样本的中位数向量 d0 建立 R_zero（d0 → (0,-1,0)）。"""
        rows = []
        for s in samples:
            v = _normalize(np.asarray(s, dtype=float).reshape(-1))
            if v is not None and v.shape == (3,):
                rows.append(v)
        if not rows:
            raise ValueError("没有有效的零位样本")
        med = np.median(np.stack(rows, axis=0), axis=0)
        d0 = _normalize(med)
        if d0 is None:
            raise ValueError("零位样本中位数向量为零")
        self.d0 = d0
        self.R_zero = minimal_rotation_matrix(d0, DOWN)
        self._filter.reset()
        self._last_output = None
        return d0.copy(), self.R_zero.copy()

    def reset_zero(self) -> None:
        self.d0 = None
        self.R_zero = np.eye(3)
        self._filter.reset()
        self._last_output = None

    # ---------- 实时计算 ----------

    def _emit(self, d_raw: np.ndarray, d_cal: np.ndarray,
              d_smooth: np.ndarray, held: bool) -> dict:
        pitch = pitch_deg_from_vector(d_smooth)
        dx_out = float(d_smooth[0]) if self.side == "R" \
            else -float(d_smooth[0])
        if dx_out == 0.0:
            dx_out = 0.0
        roll = math.degrees(math.atan2(
            dx_out, math.hypot(float(d_smooth[1]), float(d_smooth[2]))))
        out = {
            "d": d_raw,
            "d_cal": d_cal,
            "d_smooth": d_smooth,
            "pitch_deg": pitch,
            "roll_out_deg": roll,
            "held": bool(held),
        }
        return out

    def _fallback_output(self, held: bool) -> dict:
        d = DOWN.copy()
        out = self._emit(d.copy(), d.copy(), d.copy(), held)
        self._last_output = out
        return out

    def update(self, front_xy=None, side_zy=None,
               now: Optional[float] = None) -> dict:
        """吃一帧双视角投影，返回 d/d_cal/d_smooth/pitch_deg/roll_out_deg。

        两侧都无效时保持上一帧（held=True）；无历史时退回垂臂基准。
        """
        d = fuse_upper_arm(front_xy, side_zy)
        if d is None:
            if self._last_output is not None:
                out = dict(self._last_output)
                out["held"] = True
                out["d"] = out["d"].copy()
                out["d_cal"] = out["d_cal"].copy()
                out["d_smooth"] = out["d_smooth"].copy()
                return out
            return self._fallback_output(held=True)

        d_cal = _normalize(self.R_zero @ d)
        if d_cal is None:
            d_cal = DOWN.copy()

        ts = time.monotonic() if now is None else float(now)
        d_sm = self._filter.update(d_cal, ts)
        d_smooth = _normalize(d_sm)
        if d_smooth is None:
            d_smooth = d_cal.copy()

        out = self._emit(d, d_cal, d_smooth, held=False)
        self._last_output = out
        return out


# 兼容别名
ArmFusion3D = Fusion3D


# ---------------------------------------------------------------------------
# 6 方向自检
# ---------------------------------------------------------------------------

def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def _assert_close(actual: float, expected: float, eps: float, msg: str) -> None:
    if abs(float(actual) - float(expected)) > eps:
        raise AssertionError(f"{msg}: expected {expected} ± {eps}, got {actual}")


def _assert_vec(actual: np.ndarray, expected, eps: float, msg: str) -> None:
    diff = float(np.linalg.norm(np.asarray(actual, float)
                                - np.asarray(expected, float)))
    if diff > eps:
        raise AssertionError(f"{msg}: expected {expected}, got {actual}")


def selftest() -> None:
    c45 = math.cos(math.radians(45.0))
    s45 = math.sin(math.radians(45.0))

    # 1) 自然下垂：正面 (0,-1) + 侧视 (0,-1)
    f = Fusion3D("R")
    r = f.update(front_xy=(0.0, -1.0), side_zy=(0.0, -1.0), now=0.0)
    _assert_vec(r["d_smooth"], (0, -1, 0), 1e-6, "右臂下垂 d")
    _assert_close(r["pitch_deg"], 0.0, 0.5, "右臂下垂 pitch")
    _assert_close(r["roll_out_deg"], 0.0, 0.5, "右臂下垂 roll")

    # 2) 右臂前举 90°：正面看向镜头投影为零（无效），侧视 (dz=1, dy=0)
    f = Fusion3D("R")
    r = f.update(front_xy=(0.0, 0.0), side_zy=(1.0, 0.0), now=0.0)
    _assert_vec(r["d_smooth"], (0, 0, 1), 1e-6, "右前举90 d")
    _assert_close(r["pitch_deg"], 90.0, 0.2, "右前举90 pitch")
    _assert_close(r["roll_out_deg"], 0.0, 0.2, "右前举90 roll")

    # 3) 右臂后摆 45°：d=(0,-cos45,-sin45)，正面 (0,-c45)，侧视 (-s45,-c45)
    f = Fusion3D("R")
    r = f.update(front_xy=(0.0, -c45), side_zy=(-s45, -c45), now=0.0)
    _assert_vec(r["d_smooth"], (0, -c45, -s45), 1e-3, "右后摆45 d")
    _assert_close(r["pitch_deg"], -45.0, 0.3, "右后摆45 pitch")
    _assert_close(r["roll_out_deg"], 0.0, 0.2, "右后摆45 roll")

    # 4) 右臂侧举 90°：d=(+1,0,0)，正面 (1,0)，侧视缺失；再验证双缺失保持
    f = Fusion3D("R")
    r = f.update(front_xy=(1.0, 0.0), side_zy=(0.0, 0.0), now=0.0)
    _assert_vec(r["d_smooth"], (1, 0, 0), 1e-6, "右侧举90 d")
    _assert_close(r["pitch_deg"], 0.0, 0.2, "右侧举90 pitch")
    _assert_close(r["roll_out_deg"], 90.0, 0.2, "右侧举90 roll_out")
    held = f.update(front_xy=None, side_zy=None, now=0.1)
    _assert(held["held"] is True, "双视角无效必须 held")
    _assert_close(held["roll_out_deg"], 90.0, 0.2, "双缺失保持上一帧")
    _assert_close(held["pitch_deg"], 0.0, 0.2, "双缺失保持 pitch")

    # 5) 左臂前举 90°：d=(0,0,1)，侧视 (1,0)
    f = Fusion3D("L")
    r = f.update(front_xy=None, side_zy=(1.0, 0.0), now=0.0)
    _assert_vec(r["d_smooth"], (0, 0, 1), 1e-6, "左前举90 d")
    _assert_close(r["pitch_deg"], 90.0, 0.2, "左前举90 pitch")
    _assert_close(r["roll_out_deg"], 0.0, 0.2, "左前举90 roll")

    # 6) 含 -30° 侧视偏置：站姿垂臂标定后归零
    bias = math.radians(-30.0)
    side_bias = (math.sin(bias), -math.cos(bias))  # 垂臂在侧视里偏 -30°
    samples = []
    for _ in range(7):
        samples.append(fuse_upper_arm((0.0, -1.0), side_bias))
    raw_check = Fusion3D("R", smoothing=False).update(
        front_xy=(0.0, -1.0), side_zy=side_bias, now=0.0)
    _assert(raw_check["pitch_deg"] < -20.0,
            f"标定前应看到偏置，got {raw_check['pitch_deg']}")
    f = Fusion3D("R")
    d0, R_zero = f.calibrate_zero(samples)
    _assert_vec(R_zero @ d0, (0, -1, 0), 1e-6, "R_zero @ d0 必须到 (0,-1,0)")
    r = f.update(front_xy=(0.0, -1.0), side_zy=side_bias, now=0.0)
    _assert_close(r["pitch_deg"], 0.0, 0.5, "标定后垂臂 pitch 归零")
    _assert_close(r["roll_out_deg"], 0.0, 0.5, "标定后垂臂 roll 归零")

    # 7) 左臂平举侧抬带小幅噪声：dx≈-0.95 时 dy≈0 不应让 pitch 爆炸
    noisy = np.array([-0.95, -0.05, -0.15], dtype=float)
    noisy = noisy / np.linalg.norm(noisy)
    f_noisy = Fusion3D("L", smoothing=False)
    r_noisy = f_noisy._emit(noisy, noisy, noisy, False)
    _assert(abs(r_noisy["pitch_deg"]) < 5.0,
            f"side-lift noisy pitch should be <5deg, "
            f"got {r_noisy['pitch_deg']}")

    print("  selftest_fusion_3d: OK (6 方向 + 保持 + 零位补偿 + 侧抬噪声)")
    print("fusion_3d selftest: ALL PASSED")


if __name__ == "__main__":
    selftest()
