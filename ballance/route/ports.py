"""Route ports and direct joints shared by free shapes and native adapters.

Canonical definitions live in `ballance.route.ir.ports`; re-exported here for
backward compatibility.
"""

from .ir.ports import (
    Connection,
    ConnectionError,
    EPSILON,
    Port,
    Section,
    cardinal,
    connect,
    entry,
    grid_slope,
    incoming,
    prepare_grid,
    profile_height,
    same_profile,
)

__all__ = [
    'Connection',
    'ConnectionError',
    'EPSILON',
    'Port',
    'Section',
    'cardinal',
    'connect',
    'entry',
    'grid_slope',
    'incoming',
    'prepare_grid',
    'profile_height',
    'same_profile',
]
