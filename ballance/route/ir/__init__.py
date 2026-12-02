"""Leaf intermediate representation (IR) for the route compiler.

This sub-package holds pure data models, source provenance, ports/grid-bridging,
and the declarative `PieceCatalog` loaded from `ballance/specs/piece_catalog.json`.
It never imports compiler adapters, layout execution, or downstream analysis passes.
"""

from .identity import Origin, Piece, identify, part_id, pointer
from .model import Part, Sector, Track
from .ports import (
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
from .specs import PIECE_CATALOG, PieceCatalog, PieceSpec

__all__ = [
    'Connection',
    'ConnectionError',
    'EPSILON',
    'Origin',
    'PIECE_CATALOG',
    'Part',
    'Piece',
    'PieceCatalog',
    'PieceSpec',
    'Port',
    'Section',
    'Sector',
    'Track',
    'cardinal',
    'connect',
    'entry',
    'grid_slope',
    'identify',
    'incoming',
    'part_id',
    'pointer',
    'prepare_grid',
    'profile_height',
    'same_profile',
]
