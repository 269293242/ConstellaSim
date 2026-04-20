import argparse
import csv
import json
import os

from experiments.harness import deterministic_regression, randomized_regression, run_matrix
from mobility.scenario_geometry import geometry_preset_names, parse_coordinate_list
from utils import config

FLOW_TYPE_COLUMN_ORDER = [
    'satellite->satellite',
    'satellite->ground_station',
    'ground_station->satellite',
]


def _parse_int_list(raw_value, default):
    if raw_value is None:
        return [default]
    return [int(item.strip()) for item in raw_value.split(',') if item.strip()]


def _flow_column_prefix(flow_key):
    return flow_key.replace('->', '_to_').replace('-', '_')


def _flatten_run_for_csv(run):
    config_block = run.get('config', {})
    summary = run.get('summary', {})
    row = {
        'seed': run.get('seed'),
        'mode': config_block.get('mode'),
        'sim_time_us': config_block.get('sim_time_us'),
        'slot_duration_us': config_block.get('slot_duration_us'),
        'satellite_count': config_block.get('satellite_count', config_block.get('number_of_drones')),
        'number_of_drones': config_block.get('number_of_drones'),
        'constellation_planes': config_block.get('constellation_planes'),
        'geometry_preset': config_block.get('geometry_preset'),
        'num_planes': config_block.get('num_planes'),
        'sats_per_plane': config_block.get('sats_per_plane'),
        'ground_stations_enabled': config_block.get('ground_stations_enabled'),
        'ground_station_count': config_block.get('ground_station_count'),
        'ground_station_layout': config_block.get('ground_station_layout'),
        'generated_packets': summary.get('generated_packets'),
        'arrived_packets': summary.get('arrived_packets'),
        'pdr_percent': summary.get('pdr_percent'),
        'average_delay_ms': summary.get('average_delay_ms'),
        'average_mac_delay_ms': summary.get('average_mac_delay_ms'),
        'total_throughput_kbps': summary.get('total_throughput_kbps'),
        'average_packet_throughput_kbps': summary.get('average_packet_throughput_kbps'),
        'delivered_data_bits': summary.get('delivered_data_bits'),
        'average_hop_count': summary.get('average_hop_count'),
        'min_hop_count': summary.get('min_hop_count'),
        'max_hop_count': summary.get('max_hop_count'),
        'control_packet_tx_count': summary.get('control_packet_tx_count'),
        'ack_packet_tx_count': summary.get('ack_packet_tx_count'),
        'data_packet_tx_count': summary.get('data_packet_tx_count'),
        'routing_load_proxy': summary.get('routing_load_proxy'),
        'collision_count': summary.get('collision_count'),
        'average_topology_aware_neighbor_count': summary.get('average_topology_aware_neighbor_count'),
        'average_isl_eligible_degree': summary.get('average_isl_eligible_degree'),
        'average_gsl_visible_satellites': summary.get('average_gsl_visible_satellites'),
        'isolation_events': summary.get('isolation_events'),
        'success': summary.get('success'),
    }

    flow_metrics = summary.get('flow_metrics', {})
    for flow_key in FLOW_TYPE_COLUMN_ORDER:
        flow_summary = flow_metrics.get(flow_key, {})
        prefix = _flow_column_prefix(flow_key)
        row[f'{prefix}_generated_packets'] = flow_summary.get('generated_packets', 0)
        row[f'{prefix}_arrived_packets'] = flow_summary.get('arrived_packets', 0)
        row[f'{prefix}_pdr_percent'] = flow_summary.get('pdr_percent', 0.0)
        row[f'{prefix}_average_delay_ms'] = flow_summary.get('average_delay_ms', 0.0)
        row[f'{prefix}_aggregate_throughput_kbps'] = flow_summary.get('aggregate_throughput_kbps', 0.0)
        row[f'{prefix}_total_throughput_kbps'] = flow_summary.get(
            'total_throughput_kbps',
            flow_summary.get('aggregate_throughput_kbps', 0.0),
        )
        row[f'{prefix}_average_packet_throughput_kbps'] = flow_summary.get('average_packet_throughput_kbps', 0.0)
        row[f'{prefix}_average_hop_count'] = flow_summary.get('average_hop_count', 0.0)
        row[f'{prefix}_min_hop_count'] = flow_summary.get('min_hop_count', 0)
        row[f'{prefix}_max_hop_count'] = flow_summary.get('max_hop_count', 0)

    return row


def _write_csv_summary(csv_path, payload):
    rows = [_flatten_run_for_csv(run) for run in payload.get('runs', [])]
    if not rows:
        return

    output_dir = os.path.dirname(csv_path)
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)

    with open(csv_path, 'w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def build_parser():
    parser = argparse.ArgumentParser(description='Run SatNetSim experiments and regression checks.')
    parser.add_argument('--seeds', help='Comma-separated seeds', default='2025')
    parser.add_argument('--durations-us', help='Comma-separated simulation durations in microseconds',
                        default=str(int(config.SIM_TIME)))
    parser.add_argument('--mode', choices=['deterministic', 'randomized'], default='randomized')
    parser.add_argument('--slot-durations-us', help='Comma-separated slot durations in microseconds')
    parser.add_argument('--satellite-counts', '--node-counts', dest='node_counts',
                        help='Comma-separated satellite counts')
    parser.add_argument('--plane-counts', help='Comma-separated constellation plane counts')
    parser.add_argument('--geometry-preset', choices=geometry_preset_names(), default=config.SCENARIO_GEOMETRY_PRESET)
    parser.add_argument('--satellites-per-plane', type=int, help='Explicit satellites per plane for all runs.')
    parser.add_argument('--orbit-radius', type=float, help='Simplified orbit radius in the local frame.')
    parser.add_argument('--altitude', type=float, help='Baseline satellite altitude in the local frame.')
    parser.add_argument('--inclination-deg', type=float, help='Constellation inclination in degrees.')
    parser.add_argument('--raan-spacing-deg', type=float, help='RAAN spacing between orbital planes in degrees.')
    parser.add_argument('--intra-plane-phase-spacing-deg', type=float,
                        help='Phase spacing between satellites in the same plane, in degrees.')
    parser.add_argument('--inter-plane-phase-offset-deg', type=float,
                        help='Extra phase offset applied across planes, in degrees.')
    parser.add_argument('--phase-mode', choices=['aligned', 'linear', 'alternating'],
                        help='How inter-plane phase offsets are applied.')
    gs_group = parser.add_mutually_exclusive_group()
    gs_group.add_argument('--enable-ground-stations', dest='enable_ground_stations', action='store_true')
    gs_group.add_argument('--disable-ground-stations', dest='enable_ground_stations', action='store_false')
    parser.set_defaults(enable_ground_stations=None)
    parser.add_argument('--ground-station-count', type=int, help='Number of ground stations to place.')
    parser.add_argument('--ground-station-layout',
                        choices=['ring', 'manual', 'corner', 'clustered', 'center-plus-edge'],
                        help='Ground-station placement profile.')
    parser.add_argument('--ground-station-coords',
                        help='Manual ground-station coordinates as "x,y,z;x,y,z".')
    parser.add_argument('--ground-station-ring-radius-scale', type=float,
                        help='Ring radius as a fraction of the map size.')
    parser.add_argument('--ground-station-cluster-radius', type=float,
                        help='Cluster radius for clustered ground-station layouts.')
    parser.add_argument('--ground-station-cluster-center',
                        help='Optional clustered-layout center as "x,y,z".')
    parser.add_argument('--output', help='Optional JSON output path')
    parser.add_argument('--csv-output', help='Optional flat CSV summary path for the same runs')
    parser.add_argument('--regression', action='store_true', help='Also run deterministic/randomized regression checks')
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()

    seeds = _parse_int_list(args.seeds, 2025)
    durations_us = _parse_int_list(args.durations_us, int(config.SIM_TIME))
    slot_durations_us = _parse_int_list(args.slot_durations_us, int(config.LEO_MAC_SLOT_DURATION)) \
        if args.slot_durations_us else None
    node_counts = _parse_int_list(args.node_counts, int(config.NUMBER_OF_DRONES)) if args.node_counts else None
    plane_counts = _parse_int_list(args.plane_counts, int(config.LEO_CONSTELLATION_NUM_PLANES)) if args.plane_counts else None

    base_overrides = {
        'SCENARIO_GEOMETRY_PRESET': str(args.geometry_preset),
    }
    if args.satellites_per_plane is not None:
        base_overrides['LEO_CONSTELLATION_SATS_PER_PLANE'] = int(args.satellites_per_plane)
    if args.orbit_radius is not None:
        base_overrides['LEO_ORBIT_RADIUS'] = float(args.orbit_radius)
    if args.altitude is not None:
        base_overrides['LEO_ORBIT_BASE_ALTITUDE'] = float(args.altitude)
    if args.inclination_deg is not None:
        base_overrides['LEO_INCLINATION_DEG'] = float(args.inclination_deg)
    if args.raan_spacing_deg is not None:
        base_overrides['LEO_CONSTELLATION_RAAN_SPACING_DEG'] = float(args.raan_spacing_deg)
    if args.intra_plane_phase_spacing_deg is not None:
        base_overrides['LEO_CONSTELLATION_INTRA_PLANE_PHASE_SPACING_DEG'] = float(args.intra_plane_phase_spacing_deg)
    if args.inter_plane_phase_offset_deg is not None:
        base_overrides['LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG'] = float(args.inter_plane_phase_offset_deg)
    if args.phase_mode is not None:
        base_overrides['LEO_CONSTELLATION_PHASE_MODE'] = str(args.phase_mode)
    if args.enable_ground_stations is not None:
        base_overrides['ENABLE_GROUND_STATIONS'] = bool(args.enable_ground_stations)
    if args.ground_station_count is not None:
        base_overrides['GROUND_STATION_COUNT'] = int(args.ground_station_count)
    if args.ground_station_layout is not None:
        base_overrides['GROUND_STATION_LAYOUT'] = str(args.ground_station_layout)
    if args.ground_station_coords:
        base_overrides['GROUND_STATION_COORDS'] = parse_coordinate_list(args.ground_station_coords)
    if args.ground_station_ring_radius_scale is not None:
        base_overrides['GROUND_STATION_RING_RADIUS_SCALE'] = float(args.ground_station_ring_radius_scale)
    if args.ground_station_cluster_radius is not None:
        base_overrides['GROUND_STATION_CLUSTER_RADIUS'] = float(args.ground_station_cluster_radius)
    if args.ground_station_cluster_center:
        parsed = parse_coordinate_list(args.ground_station_cluster_center)
        if len(parsed) != 1:
            raise SystemExit('Expected exactly one cluster-center coordinate triple.')
        base_overrides['GROUND_STATION_CLUSTER_CENTER'] = list(parsed[0])

    runs = run_matrix(
        seeds=seeds,
        durations_us=durations_us,
        mode=args.mode,
        slot_durations_us=slot_durations_us,
        node_counts=node_counts,
        plane_counts=plane_counts,
        base_overrides=base_overrides,
    )

    payload = {
        'runs': [
            {
                'seed': run['seed'],
                'config': run.get('config', {}),
                'summary': run['summary'],
            }
            for run in runs
        ],
    }

    if args.regression:
        regression_overrides = {
            'SIM_TIME': durations_us[0],
            'LEO_MAC_SLOT_DURATION': (slot_durations_us or [int(config.LEO_MAC_SLOT_DURATION)])[0],
        }
        if node_counts:
            regression_overrides['NUMBER_OF_DRONES'] = int(node_counts[0])
        if plane_counts:
            regression_overrides['LEO_CONSTELLATION_NUM_PLANES'] = int(plane_counts[0])
        regression_overrides.update(base_overrides)
        payload['regression'] = {
            'deterministic': deterministic_regression(regression_overrides),
            'randomized': randomized_regression(regression_overrides),
        }

    result_text = json.dumps(payload, indent=2)
    print(result_text)

    if args.output:
        output_dir = os.path.dirname(args.output)
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(result_text)

    if args.csv_output:
        _write_csv_summary(args.csv_output, payload)


if __name__ == '__main__':
    main()
