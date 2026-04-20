"""Compatibility wrappers for the active SatNetSim constellation helpers."""

from mobility.scenario_geometry import (
    describe_active_geometry,
    geometry_preset_names,
    get_constellation_position,
    get_constellation_slot,
    get_geometry_preset_overrides,
    resolve_constellation_dimensions,
    resolve_constellation_geometry,
)

__all__ = [
    'describe_active_geometry',
    'geometry_preset_names',
    'get_constellation_position',
    'get_constellation_slot',
    'get_geometry_preset_overrides',
    'resolve_constellation_dimensions',
    'resolve_constellation_geometry',
]
