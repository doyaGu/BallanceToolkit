"""Acyclic piece adapter sub-package and unified `PIECE_REGISTRY` dispatcher."""

from .dispatch import PIECE_REGISTRY, lay_piece
from .primitives import PIECES, WIDTHS, dock_wide, place_element

__all__ = ['PIECES', 'PIECE_REGISTRY', 'WIDTHS', 'dock_wide', 'lay_piece', 'place_element']
