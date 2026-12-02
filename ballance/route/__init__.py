"""The single canonical `route.json` compiler for Ballance levels.

A route describes the track sector by sector in JSON (see
apps/ballance/scripts/ballance_build_level.py). `ballance.route.build.build()`
lays out native grid pieces, freeform paths, vertical 3D primitives, and
route-connected rooms (`layout`, `pieces`, `freeform`, `vertical`,
`room_slice`), partitions floors safely for Virtools Shadow/65k limits
(`shadow_split`), synthesizes timing-budgeted death zones (`falls`,
`layered_falls`), emits witness/semantics artifacts (`witness`, `gameplay`),
and writes the `nmo patch apply` project manifest (`manifest`).
"""
