"""Retail Ballance `DepthTestCubes` (`delay: 1` Group Iterator) timing budget model.

Grounded in retail Gameplay.nmo (`BallManager#2944`):
  Group Iterator#2189.Loop Out -> Box Box Intersection#2199.In
  Box Box Intersection#2199.True  -> Deactivate Ball#2509.In 0
  Box Box Intersection#2199.False -> Group Iterator#2189.Loop In (delay: 1)

With `M` members in `DepthTestCubes`, the iterator checks at most one box per
frame, so the worst-case revisit period for a given box is `M` frames (plus any
loop-restart overhead). Any falling ball whose dwell frames inside a death slab
are <= M can tunnel completely through the slab between consecutive checks.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from ..core.registry import load_spec
from .measures import BALL_RADIUS

_CALIBRATION_ENV = load_spec('physics_calibration')['measurement_environment']
_DZ_RULES = load_spec('game_rules')['death_zone_timing']

# Canonical IVP physics parameters loaded from `ballance/specs/physics_calibration.json`.
DEFAULT_FRAME_MS = float(_CALIBRATION_ENV['frame_ms'])
DEFAULT_GRAVITY_PER_FRAME2 = float(_CALIBRATION_ENV['gravity_per_frame2'])
DEFAULT_MAX_HORIZ_SPEED_PER_FRAME = float(_CALIBRATION_ENV['max_horiz_speed_per_frame'])
DEFAULT_ITERATOR_OVERHEAD_FRAMES = int(_DZ_RULES['iterator_overhead_frames'])
DEFAULT_SAFETY_FRAMES = int(_DZ_RULES['safety_frames'])
DEFAULT_MIN_LAYER_GAP = float(_DZ_RULES['min_layer_gap'])
DEFAULT_UPPER_BALL_CLEARANCE = float(_DZ_RULES['upper_ball_clearance'])
DEFAULT_LOWER_BALL_CLEARANCE = float(_DZ_RULES['lower_ball_clearance'])
DEFAULT_LAYER_MERGE_BAND = float(_DZ_RULES['layer_merge_band'])


@dataclass(frozen=True)
class DeathZoneTimingBudget:
    box_count: int
    slab_thickness: float
    drop_height: float
    initial_vy: float
    gravity_per_frame2: float
    include_ball_aabb: bool
    revisit_frames: int
    safety_frames: int
    entry_vy: float
    exit_vy: float
    fall_frames_to_slab: float
    dwell_frames: float
    min_required_thickness: float
    horizontal_escape_pad: float
    passes: bool
    recommendation: str

    def to_dict(self) -> dict[str, Any]:
        return {
            'box_count': self.box_count,
            'slab_thickness': round(self.slab_thickness, 4),
            'drop_height': round(self.drop_height, 4),
            'initial_vy': round(self.initial_vy, 4),
            'gravity_per_frame2': self.gravity_per_frame2,
            'include_ball_aabb': self.include_ball_aabb,
            'revisit_frames': self.revisit_frames,
            'safety_frames': self.safety_frames,
            'entry_vy': round(self.entry_vy, 4),
            'exit_vy': round(self.exit_vy, 4),
            'fall_frames_to_slab': round(self.fall_frames_to_slab, 2),
            'dwell_frames': round(self.dwell_frames, 2),
            'min_required_thickness': round(self.min_required_thickness, 3),
            'horizontal_escape_pad': round(self.horizontal_escape_pad, 3),
            'passes': self.passes,
            'recommendation': self.recommendation,
        }


def evaluate_death_slab_timing(
    *,
    box_count: int,
    slab_thickness: float,
    drop_height: float,
    initial_vy: float = 0.0,
    gravity_per_frame2: float = DEFAULT_GRAVITY_PER_FRAME2,
    max_horiz_speed: float = DEFAULT_MAX_HORIZ_SPEED_PER_FRAME,
    ball_radius: float = BALL_RADIUS,
    include_ball_aabb: bool = True,
    iterator_overhead_frames: int = DEFAULT_ITERATOR_OVERHEAD_FRAMES,
    safety_frames: int = DEFAULT_SAFETY_FRAMES,
) -> DeathZoneTimingBudget:
    """Evaluate whether a death slab of `slab_thickness` reliably catches a falling ball
    under retail `Group Iterator` 1-frame-per-box polling with `box_count` total Quader boxes."""
    if box_count < 1:
        raise ValueError('box_count must be >= 1')
    if slab_thickness <= 0.0:
        raise ValueError('slab_thickness must be positive')
    if drop_height < 0.0:
        raise ValueError('drop_height must be non-negative')
    if gravity_per_frame2 <= 0.0:
        raise ValueError('gravity_per_frame2 must be positive')

    v0 = max(0.0, float(initial_vy))
    g = float(gravity_per_frame2)
    # Distance ball falls before its bottom (y_c - R) reaches slab top (y_top):
    # Starting from upper surface y_start (y_c = y_start + R), bottom touches y_top after drop_height.
    entry_vy = math.sqrt(v0 * v0 + 2.0 * g * drop_height)
    fall_frames = (entry_vy - v0) / g

    # Effective overlap span through which Box Box Intersection(ActiveBall, Quader) stays True.
    ball_span = (2.0 * ball_radius) if include_ball_aabb else 0.0
    eff_span = slab_thickness + ball_span
    exit_vy = math.sqrt(entry_vy * entry_vy + 2.0 * g * eff_span)
    dwell_frames = (exit_vy - entry_vy) / g

    revisit_frames = int(box_count) + int(iterator_overhead_frames)
    needed_frames = revisit_frames + int(safety_frames)
    needed_eff_span = entry_vy * needed_frames + 0.5 * g * (needed_frames ** 2)
    min_req_thickness = max(0.1, needed_eff_span - ball_span)

    # Horizontal ballistic reach before reaching the slab top.
    horiz_pad = max(0.0, float(max_horiz_speed)) * fall_frames

    passes = dwell_frames > needed_frames
    if passes:
        rec = 'slab_ok'
    else:
        rec = (
            f'increase thickness >= {min_req_thickness:.2f}u, reduce DepthTestCubes count '
            f'(currently {box_count}), or replace with solid rails/walls'
        )

    return DeathZoneTimingBudget(
        box_count=int(box_count),
        slab_thickness=float(slab_thickness),
        drop_height=float(drop_height),
        initial_vy=v0,
        gravity_per_frame2=g,
        include_ball_aabb=include_ball_aabb,
        revisit_frames=revisit_frames,
        safety_frames=int(safety_frames),
        entry_vy=entry_vy,
        exit_vy=exit_vy,
        fall_frames_to_slab=fall_frames,
        dwell_frames=dwell_frames,
        min_required_thickness=min_req_thickness,
        horizontal_escape_pad=horiz_pad,
        passes=passes,
        recommendation=rec,
    )
