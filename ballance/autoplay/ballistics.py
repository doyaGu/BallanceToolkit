"""Closed-form linear-damped airborne ballistics calibrated to libnmo IVP.

Under fixed 60 Hz frame stepping (`--delta 16.666666`, IVP `time_factor = 2.0`),
airborne motion obeys constant linear drag `k` (/frame), vertical gravity `g`
(u/frame^2), and camera/world-axis square key thrust `[-a, +a]^2` (so 45-degree
dual-key diagonals yield `sqrt(2) * a`).

    A(T) = (1 - exp(-k * T)) / k
    y(T) - y0 = (vy0 + g / k) * A(T) - (g / k) * T
    S(T) = a * (T - A(T)) / k
    r_max(T, v0, theta) = v0 * A(T) + S(T) / max(|cos(theta)|, |sin(theta)|)

Pure NumPy vectorized Newton iteration solves the monotonic descending branch
of `y(T) - y0 = -fall` to < 1e-6 frames without complex Lambert-W overhead.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..core.registry import load_spec

_SQRT2 = math.sqrt(2.0)


@dataclass(frozen=True, slots=True)
class BallFlightParams:
    """Calibrated per-frame airborne dynamics for one ball material."""

    ball: str
    gravity: float  # u / frame^2
    drag: float  # 1 / frame (continuous rate k = -ln(step_decay))
    air_accel: float  # single-key horizontal acceleration (u / frame^2)

    @property
    def terminal_speed(self) -> float:
        return self.gravity / self.drag

    @property
    def step_decay(self) -> float:
        return math.exp(-self.drag)

    @property
    def air_cruise_1key(self) -> float:
        return self.air_accel / self.drag


def _load_ball_flight_params() -> dict[str, BallFlightParams]:
    spec = load_spec('physics_calibration')
    section = spec['flight_dynamics']['balls']
    return {
        ball: BallFlightParams(
            ball=ball,
            gravity=float(entry['gravity_per_frame2']),
            drag=float(entry['linear_drag_per_frame']),
            air_accel=float(entry['air_key_accel_per_frame2']),
        )
        for ball, entry in section.items()
    }


BALL_FLIGHT_PARAMS: dict[str, BallFlightParams] = _load_ball_flight_params()


def decay_integral(t: np.ndarray | float, drag: float) -> np.ndarray | float:
    """Compute `A(t) = (1 - exp(-k * t)) / k` safely for small or large `k * t`."""
    kt = np.asarray(t, dtype=np.float64) * drag
    return -np.expm1(-np.minimum(kt, 700.0)) / drag


def hull_gain(dx: np.ndarray, dz: np.ndarray) -> np.ndarray:
    """Directional factor `1 / max(|ux|, |uz|)` for the world-axis square key hull.

    Equals `1.0` along cardinals and `sqrt(2)` along 45-degree diagonals.
    """
    norm = np.hypot(dx, dz)
    safe = np.where(norm > 1e-12, norm, 1.0)
    ux = np.abs(dx) / safe
    uz = np.abs(dz) / safe
    denom = np.maximum(ux, uz)
    return np.where(norm > 1e-12, 1.0 / np.maximum(denom, 1e-12), 1.0)


def fall_time_frames(
    fall: np.ndarray,
    vy0: np.ndarray | float,
    params: BallFlightParams,
    *,
    iterations: int = 8,
) -> np.ndarray:
    """Solve descending-branch flight duration `T >= 0` (frames) where `y0 - y(T) = fall`.

    Entries where the ball starts rising (`vy0 > 0`) first advance analytically to the
    apex `t_apex = ln(1 + vy0 / v_term) / k`, then solve the pure drop from `vy = 0`.
    Unreachable climbs (`fall + h_apex < 0`) return `NaN`.
    """
    fall_arr = np.asarray(fall, dtype=np.float64)
    vy_arr = np.broadcast_to(np.asarray(vy0, dtype=np.float64), fall_arr.shape).copy()
    g = params.gravity
    k = params.drag
    vt = g / k

    t_offset = np.zeros_like(fall_arr, dtype=np.float64)
    drop = fall_arr.copy()
    rising = vy_arr > 0.0
    if np.any(rising):
        vr = vy_arr[rising]
        ta = np.log1p(vr / vt) / k
        ea = -np.expm1(-k * ta)
        ha = (vr + vt) * (ea / k) - vt * ta
        t_offset[rising] = ta
        drop[rising] = drop[rising] + ha
        vy_arr[rising] = 0.0

    valid = np.isfinite(drop) & (drop >= 0.0)
    t = np.full_like(fall_arr, np.nan, dtype=np.float64)
    if not np.any(valid):
        return t

    d_v = drop[valid]
    vy_v = vy_arr[valid]
    # Monotonic initial guess bracketing both short ballistic drops and deep terminal falls.
    t_bal = (vy_v + np.sqrt(np.maximum(0.0, vy_v * vy_v + 2.0 * g * d_v))) / g
    t_term = d_v / vt + np.maximum(0.0, (vt + vy_v) / g)
    tv = np.where(k * t_bal > 0.8, np.maximum(t_bal, t_term), t_bal)
    tv = np.maximum(tv, 0.0)
    zero_mask = d_v <= 0.0
    tv = np.where(zero_mask, 0.0, tv)

    coef = vy_v + vt
    with np.errstate(divide='ignore', invalid='ignore'):
        for _ in range(iterations):
            kt = np.minimum(k * tv, 700.0)
            e = np.exp(-kt)
            A = -np.expm1(-kt) / k
            f = coef * A - vt * tv + d_v
            df = coef * e - vt
            safe_df = np.where(zero_mask | (np.abs(df) < 1e-15), 1.0, df)
            step = np.where(zero_mask | (np.abs(df) < 1e-15), 0.0, -f / safe_df)
            tv = np.maximum(0.0, tv + step)
            if np.max(np.abs(step)) < 1e-7:
                break

    t[valid] = t_offset[valid] + tv
    return t


def required_launch_speed(
    reach: np.ndarray,
    fall: np.ndarray,
    lip_slope: np.ndarray | float,
    dx: np.ndarray,
    dz: np.ndarray,
    params: BallFlightParams,
    *,
    sag: float = 1.0,
    thrust_scale: float = 1.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(v_req, T_frames)` along `(dx, dz)` to cover horizontal `reach` dropping `fall`.

    `v_req` is the minimum horizontal takeoff speed (u/frame, clamped >= 0) given full
    world-axis square key thrust scaled by `thrust_scale`. Positive `lip_slope` couples
    `vy0 = v_req * lip_slope` with two fixed-point updates.
    """
    r_arr = np.asarray(reach, dtype=np.float64)
    f_arr = np.asarray(fall, dtype=np.float64) + sag
    slope_arr = np.broadcast_to(np.asarray(lip_slope, dtype=np.float64), r_arr.shape)
    gain = hull_gain(np.asarray(dx, dtype=np.float64), np.asarray(dz, dtype=np.float64))
    a_eff = params.air_accel * thrust_scale * gain
    k = params.drag

    t = fall_time_frames(f_arr, 0.0, params)
    A = decay_integral(np.where(np.isfinite(t), t, 0.0), k)
    S = a_eff * (np.where(np.isfinite(t), t, 0.0) - A) / k
    with np.errstate(divide='ignore', invalid='ignore'):
        v_req = np.where(np.isfinite(t) & (A > 1e-9), np.maximum(0.0, (r_arr - S) / A), np.inf)

    has_lip = slope_arr > 0.0
    if np.any(has_lip):
        for _ in range(2):
            v_seed = np.where(np.isfinite(v_req), np.minimum(v_req, 1.5), 0.75)
            vy0 = np.where(has_lip, v_seed * slope_arr, 0.0)
            t = fall_time_frames(f_arr, vy0, params)
            t_safe = np.where(np.isfinite(t), t, 0.0)
            A = decay_integral(t_safe, k)
            S = a_eff * (t_safe - A) / k
            with np.errstate(divide='ignore', invalid='ignore'):
                v_req = np.where(
                    np.isfinite(t) & (A > 1e-9),
                    np.maximum(0.0, (r_arr - S) / A),
                    np.inf,
                )
    return v_req, t


def max_horizontal_reach(
    fall: float,
    v0: float,
    params: BallFlightParams,
    *,
    vy0: float = 0.0,
    sag: float = 1.0,
    diagonal: bool = True,
    thrust_scale: float = 1.0,
) -> float:
    """Upper bound on horizontal travel (units) after dropping `fall` from speed `v0`."""
    t_arr = fall_time_frames(np.array([fall + sag]), vy0, params)
    t = float(t_arr[0])
    if not math.isfinite(t) or t <= 0.0:
        return 0.0
    k = params.drag
    A = -math.expm1(-min(k * t, 700.0)) / k
    gain = _SQRT2 if diagonal else 1.0
    S = params.air_accel * thrust_scale * gain * (t - A) / k
    return max(0.0, v0 * A + S)


def damped_arc_points(
    x0: float,
    y0: float,
    z0: float,
    x1: float,
    z1: float,
    v0: float,
    vy0: float,
    t_total: float,
    params: BallFlightParams,
    *,
    samples: int = 8,
    thrust_scale: float = 1.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sample `(x, y, z)` at `samples` interior time fractions along the damped flight arc."""
    if samples <= 0 or t_total <= 0.0:
        empty = np.empty(0, dtype=np.float64)
        return empty, empty, empty
    dx, dz = x1 - x0, z1 - z0
    dist = math.hypot(dx, dz)
    ts = np.linspace(0.0, t_total, samples + 2, dtype=np.float64)[1:-1]
    k = params.drag
    vt = params.gravity / k
    A_t = -np.expm1(-np.minimum(k * ts, 700.0)) / k
    ys = y0 + (vy0 + vt) * A_t - vt * ts
    if dist <= 1e-12:
        return np.full(samples, x0), ys, np.full(samples, z0)
    A_tot = -math.expm1(-min(k * t_total, 700.0)) / k
    B_tot = (t_total - A_tot) / k
    # Scale constant horizontal acceleration so the representative trajectory hits (x1, z1) at t_total.
    ux, uz = dx / dist, dz / dist
    max_a = params.air_accel * thrust_scale / max(abs(ux), abs(uz))
    a_used = max(0.0, min(max_a, (dist - v0 * A_tot) / B_tot)) if B_tot > 1e-12 else 0.0
    rs = v0 * A_t + a_used * (ts - A_t) / k
    return x0 + ux * rs, ys, z0 + uz * rs
