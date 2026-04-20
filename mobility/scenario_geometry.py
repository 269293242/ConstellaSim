"""Scenario geometry helpers for the current SatNetSim baseline.

The goal of this module is not high-fidelity orbital mechanics. It provides a
small, explainable geometry layer that lets the current LEO simulator create
more varied constellation and ground-station layouts for demos and baseline
experiments.
"""

from __future__ import annotations

import math
from copy import deepcopy

from utils import config


GEOMETRY_PRESET_OVERRIDES = {
    'default': {},
    'balanced_constellation': {
        'LEO_CONSTELLATION_NUM_PLANES': 3,
        'LEO_CONSTELLATION_SATS_PER_PLANE': 4,
        'LEO_ORBIT_RADIUS': 110,
        'LEO_ORBIT_BASE_ALTITUDE': 78,
        'LEO_INCLINATION_DEG': 53.0,
        'LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG': 12.0,
        'LEO_CONSTELLATION_PHASE_MODE': 'linear',
        'ENABLE_GROUND_STATIONS': True,
        'GROUND_STATION_COUNT': 3,
        'GROUND_STATION_LAYOUT': 'ring',
    },
    'compact_two_plane': {
        'LEO_CONSTELLATION_NUM_PLANES': 2,
        'LEO_CONSTELLATION_SATS_PER_PLANE': 5,
        'LEO_ORBIT_RADIUS': 78,
        'LEO_ORBIT_BASE_ALTITUDE': 70,
        'LEO_INCLINATION_DEG': 35.0,
        'LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG': 18.0,
        'LEO_CONSTELLATION_PHASE_MODE': 'alternating',
        'ENABLE_GROUND_STATIONS': True,
        'GROUND_STATION_COUNT': 2,
        'GROUND_STATION_LAYOUT': 'corner',
    },
    'sparse_multi_plane': {
        'LEO_CONSTELLATION_NUM_PLANES': 4,
        'LEO_CONSTELLATION_SATS_PER_PLANE': 3,
        'LEO_ORBIT_RADIUS': 150,
        'LEO_ORBIT_BASE_ALTITUDE': 86,
        'LEO_INCLINATION_DEG': 72.0,
        'LEO_CONSTELLATION_RAAN_SPACING_DEG': 55.0,
        'LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG': 20.0,
        'LEO_CONSTELLATION_PHASE_MODE': 'linear',
        'ENABLE_GROUND_STATIONS': True,
        'GROUND_STATION_COUNT': 4,
        'GROUND_STATION_LAYOUT': 'center-plus-edge',
    },
    'dense_gsl_demo': {
        'LEO_CONSTELLATION_NUM_PLANES': 2,
        'LEO_CONSTELLATION_SATS_PER_PLANE': 6,
        'LEO_ORBIT_RADIUS': 88,
        'LEO_ORBIT_BASE_ALTITUDE': 55,
        'LEO_INCLINATION_DEG': 40.0,
        'LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG': 10.0,
        'LEO_CONSTELLATION_PHASE_MODE': 'linear',
        'ENABLE_GROUND_STATIONS': True,
        'GROUND_STATION_COUNT': 4,
        'GROUND_STATION_LAYOUT': 'clustered',
        'GROUND_STATION_CLUSTER_RADIUS': 32.0,
    },
    'asymmetric_ground_demo': {
        'LEO_CONSTELLATION_NUM_PLANES': 3,
        'LEO_CONSTELLATION_SATS_PER_PLANE': 4,
        'LEO_ORBIT_RADIUS': 122,
        'LEO_ORBIT_BASE_ALTITUDE': 74,
        'LEO_INCLINATION_DEG': 61.0,
        'LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG': 14.0,
        'LEO_CONSTELLATION_PHASE_MODE': 'linear',
        'ENABLE_GROUND_STATIONS': True,
        'GROUND_STATION_LAYOUT': 'manual',
        'GROUND_STATION_COORDS': [
            (80.0, 120.0, 0.0),
            (520.0, 160.0, 0.0),
            (470.0, 480.0, 0.0),
            (210.0, 520.0, 0.0),
        ],
        'GROUND_STATION_COUNT': 4,
    },
}


def geometry_preset_names():
    return sorted(GEOMETRY_PRESET_OVERRIDES.keys())


def _normalize_layout_name(layout_name):
    return str(layout_name).strip().lower().replace('_', '-')


def _normalize_preset_name(preset_name):
    return str(preset_name or 'default').strip().lower().replace('-', '_')


def _normalize_phase_mode(phase_mode):
    normalized = str(phase_mode).strip().lower().replace('_', '-')
    if normalized not in {'aligned', 'linear', 'alternating'}:
        return 'linear'
    return normalized


def get_geometry_preset_overrides(preset_name):
    normalized = _normalize_preset_name(preset_name)
    return deepcopy(GEOMETRY_PRESET_OVERRIDES.get(normalized, {}))


def build_geometry_overrides(explicit_overrides=None):
    """Merge a named preset with explicit caller overrides.

    Explicit values always win over preset values.
    """
    explicit_overrides = deepcopy(explicit_overrides or {})
    preset_name = explicit_overrides.get('SCENARIO_GEOMETRY_PRESET', config.SCENARIO_GEOMETRY_PRESET)
    merged = get_geometry_preset_overrides(preset_name)
    merged.update(explicit_overrides)

    plane_count = int(merged.get('LEO_CONSTELLATION_NUM_PLANES', config.LEO_CONSTELLATION_NUM_PLANES))
    sats_per_plane = int(merged.get('LEO_CONSTELLATION_SATS_PER_PLANE', config.LEO_CONSTELLATION_SATS_PER_PLANE))
    if sats_per_plane > 0 and 'NUMBER_OF_DRONES' not in explicit_overrides:
        merged['NUMBER_OF_DRONES'] = max(1, plane_count) * sats_per_plane

    coords = merged.get('GROUND_STATION_COORDS', config.GROUND_STATION_COORDS)
    layout_name = _normalize_layout_name(merged.get('GROUND_STATION_LAYOUT', config.GROUND_STATION_LAYOUT))
    if layout_name == 'manual' and coords and 'GROUND_STATION_COUNT' not in explicit_overrides:
        merged['GROUND_STATION_COUNT'] = len(coords)

    return merged


def parse_coordinate_list(raw_value):
    """Parse a semicolon-delimited coordinate list such as '1,2,3;4,5,6'."""
    if raw_value is None:
        return []

    coords = []
    for chunk in str(raw_value).split(';'):
        chunk = chunk.strip()
        if not chunk:
            continue
        pieces = [piece.strip() for piece in chunk.split(',') if piece.strip()]
        if len(pieces) != 3:
            raise ValueError(
                f'Invalid coordinate "{chunk}". Expected comma-separated triples like "x,y,z;x,y,z".'
            )
        coords.append(tuple(float(piece) for piece in pieces))
    return coords


def resolve_constellation_geometry(n_nodes):
    num_planes = max(1, min(int(config.LEO_CONSTELLATION_NUM_PLANES), int(max(1, n_nodes))))

    requested_sats_per_plane = int(config.LEO_CONSTELLATION_SATS_PER_PLANE)
    if requested_sats_per_plane > 0:
        sats_per_plane = requested_sats_per_plane
        if num_planes * sats_per_plane < n_nodes:
            sats_per_plane = math.ceil(n_nodes / num_planes)
    else:
        sats_per_plane = math.ceil(n_nodes / num_planes)

    raan_spacing_deg = float(config.LEO_CONSTELLATION_RAAN_SPACING_DEG)
    if raan_spacing_deg <= 0:
        raan_spacing_deg = 360.0 / max(1, num_planes)

    intra_plane_phase_spacing_deg = float(config.LEO_CONSTELLATION_INTRA_PLANE_PHASE_SPACING_DEG)
    if intra_plane_phase_spacing_deg <= 0:
        intra_plane_phase_spacing_deg = 360.0 / max(1, sats_per_plane)

    return {
        'preset': str(config.SCENARIO_GEOMETRY_PRESET),
        'num_planes': num_planes,
        'sats_per_plane': sats_per_plane,
        'orbit_radius': float(config.LEO_ORBIT_RADIUS),
        'base_altitude': float(config.LEO_ORBIT_BASE_ALTITUDE),
        'inclination_deg': float(config.LEO_INCLINATION_DEG),
        'inclination_rad': math.radians(float(config.LEO_INCLINATION_DEG)),
        'raan_spacing_deg': raan_spacing_deg,
        'raan_spacing_rad': math.radians(raan_spacing_deg),
        'intra_plane_phase_spacing_deg': intra_plane_phase_spacing_deg,
        'intra_plane_phase_spacing_rad': math.radians(intra_plane_phase_spacing_deg),
        'inter_plane_phase_offset_deg': float(config.LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG),
        'inter_plane_phase_offset_rad': math.radians(float(config.LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG)),
        'phase_mode': _normalize_phase_mode(config.LEO_CONSTELLATION_PHASE_MODE),
        'center_x': float(config.MAP_LENGTH) / 2.0,
        'center_y': float(config.MAP_WIDTH) / 2.0,
    }


def resolve_constellation_dimensions(n_nodes):
    geometry = resolve_constellation_geometry(n_nodes)
    return geometry['num_planes'], geometry['sats_per_plane']


def get_constellation_slot(node_id, n_nodes):
    geometry = resolve_constellation_geometry(n_nodes)
    plane_index = min(node_id // geometry['sats_per_plane'], geometry['num_planes'] - 1)
    sat_index_in_plane = node_id % geometry['sats_per_plane']
    return plane_index, sat_index_in_plane, geometry['num_planes'], geometry['sats_per_plane']


def _plane_phase_offset_rad(plane_index, geometry):
    phase_mode = geometry['phase_mode']
    offset = geometry['inter_plane_phase_offset_rad']
    if phase_mode == 'aligned':
        return 0.0
    if phase_mode == 'alternating':
        return offset if plane_index % 2 else 0.0
    return plane_index * offset


def get_constellation_position(node_id, n_nodes, t_seconds=0.0):
    geometry = resolve_constellation_geometry(n_nodes)
    plane_index, sat_index, _, _ = get_constellation_slot(node_id, n_nodes)
    theta = (
        sat_index * geometry['intra_plane_phase_spacing_rad']
        + _plane_phase_offset_rad(plane_index, geometry)
        + float(config.LEO_ANGULAR_VELOCITY) * float(t_seconds)
    )
    raan = plane_index * geometry['raan_spacing_rad']

    x_orb = geometry['orbit_radius'] * math.cos(theta)
    y_orb = geometry['orbit_radius'] * math.sin(theta)

    x_inc = x_orb
    y_inc = y_orb * math.cos(geometry['inclination_rad'])
    z_inc = y_orb * math.sin(geometry['inclination_rad'])

    x = geometry['center_x'] + (x_inc * math.cos(raan) - y_inc * math.sin(raan))
    y = geometry['center_y'] + (x_inc * math.sin(raan) + y_inc * math.cos(raan))
    z = geometry['base_altitude'] + z_inc

    return [x, y, z]


def _edge_candidate_positions(z_height):
    margin = float(config.GROUND_STATION_EDGE_MARGIN)
    mid_x = float(config.MAP_LENGTH) / 2.0
    mid_y = float(config.MAP_WIDTH) / 2.0
    return [
        (margin, margin, z_height),
        (config.MAP_LENGTH - margin, margin, z_height),
        (config.MAP_LENGTH - margin, config.MAP_WIDTH - margin, z_height),
        (margin, config.MAP_WIDTH - margin, z_height),
        (mid_x, margin, z_height),
        (config.MAP_LENGTH - margin, mid_y, z_height),
        (mid_x, config.MAP_WIDTH - margin, z_height),
        (margin, mid_y, z_height),
    ]


def get_ground_station_positions():
    count = max(0, int(config.GROUND_STATION_COUNT))
    if count == 0:
        return []

    layout = _normalize_layout_name(config.GROUND_STATION_LAYOUT)
    z_height = float(config.GROUND_STATION_ALTITUDE)
    center_x = float(config.MAP_LENGTH) / 2.0
    center_y = float(config.MAP_WIDTH) / 2.0

    if layout == 'manual':
        coords = [tuple(point) for point in config.GROUND_STATION_COORDS[:count]]
        if coords:
            return coords
        layout = 'ring'

    if layout == 'corner':
        candidates = _edge_candidate_positions(z_height)
        if count <= len(candidates):
            return candidates[:count]
        positions = list(candidates)
        ring_positions = []
        for idx in range(count - len(candidates)):
            theta = 2 * math.pi * idx / max(1, count - len(candidates))
            radius = 0.32 * min(config.MAP_LENGTH, config.MAP_WIDTH)
            ring_positions.append((
                center_x + radius * math.cos(theta),
                center_y + radius * math.sin(theta),
                z_height,
            ))
        return positions + ring_positions

    if layout == 'clustered':
        cluster_center = config.GROUND_STATION_CLUSTER_CENTER or (center_x, center_y, z_height)
        if len(cluster_center) == 2:
            cluster_center = (cluster_center[0], cluster_center[1], z_height)
        radius = float(config.GROUND_STATION_CLUSTER_RADIUS)
        if count == 1:
            return [tuple(cluster_center)]
        positions = []
        for idx in range(count):
            theta = 2 * math.pi * idx / count
            positions.append((
                cluster_center[0] + radius * math.cos(theta),
                cluster_center[1] + radius * math.sin(theta),
                cluster_center[2],
            ))
        return positions

    if layout == 'center-plus-edge':
        positions = [(center_x, center_y, z_height)]
        if count == 1:
            return positions
        radius = float(config.GROUND_STATION_RING_RADIUS_SCALE) * min(config.MAP_LENGTH, config.MAP_WIDTH)
        start_angle = math.radians(float(config.GROUND_STATION_RING_START_ANGLE_DEG) + 45.0)
        for idx in range(count - 1):
            theta = start_angle + (2 * math.pi * idx / max(1, count - 1))
            positions.append((
                center_x + radius * math.cos(theta),
                center_y + radius * math.sin(theta),
                z_height,
            ))
        return positions

    radius = float(config.GROUND_STATION_RING_RADIUS_SCALE) * min(config.MAP_LENGTH, config.MAP_WIDTH)
    start_angle = math.radians(float(config.GROUND_STATION_RING_START_ANGLE_DEG))
    positions = []
    for idx in range(count):
        theta = start_angle + (2 * math.pi * idx / count)
        positions.append((
            center_x + radius * math.cos(theta),
            center_y + radius * math.sin(theta),
            z_height,
        ))
    return positions


def describe_active_geometry(n_nodes):
    satellite_geometry = resolve_constellation_geometry(n_nodes)
    return {
        'geometry_preset': str(config.SCENARIO_GEOMETRY_PRESET),
        'num_planes': int(satellite_geometry['num_planes']),
        'sats_per_plane': int(satellite_geometry['sats_per_plane']),
        'orbit_radius': float(satellite_geometry['orbit_radius']),
        'altitude': float(satellite_geometry['base_altitude']),
        'inclination_deg': float(satellite_geometry['inclination_deg']),
        'raan_spacing_deg': float(satellite_geometry['raan_spacing_deg']),
        'intra_plane_phase_spacing_deg': float(satellite_geometry['intra_plane_phase_spacing_deg']),
        'inter_plane_phase_offset_deg': float(satellite_geometry['inter_plane_phase_offset_deg']),
        'phase_mode': str(satellite_geometry['phase_mode']),
        'ground_station_layout': _normalize_layout_name(config.GROUND_STATION_LAYOUT),
        'ground_station_count': int(config.GROUND_STATION_COUNT),
    }
