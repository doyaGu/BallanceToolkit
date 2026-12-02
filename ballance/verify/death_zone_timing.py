"""Compatibility re-export of `ballance.game.death_zone_timing`.

The retail `DepthTestCubes` (`delay: 1` Group Iterator) polling budget is an
engine-level game fact consumed by both `ballance.route` and `ballance.verify`.
"""

from __future__ import annotations

from ..game.death_zone_timing import (
    DEFAULT_GRAVITY_PER_FRAME2,
    DEFAULT_ITERATOR_OVERHEAD_FRAMES,
    DEFAULT_MAX_HORIZ_SPEED_PER_FRAME,
    DEFAULT_SAFETY_FRAMES,
    DeathZoneTimingBudget,
    evaluate_death_slab_timing,
)

__all__ = [
    'DEFAULT_GRAVITY_PER_FRAME2',
    'DEFAULT_ITERATOR_OVERHEAD_FRAMES',
    'DEFAULT_MAX_HORIZ_SPEED_PER_FRAME',
    'DEFAULT_SAFETY_FRAMES',
    'DeathZoneTimingBudget',
    'evaluate_death_slab_timing',
]
