"""Convenience entrypoint for a single SatNetSim run.

For repeated experiments and regression checks, prefer:
    python -m experiments.run_experiments
"""

import argparse
import io
import json
import os
import time
from contextlib import redirect_stdout

import simpy

from experiments.harness import ConfigOverride, build_channel_states, collect_summary
from mobility.scenario_geometry import (
    build_geometry_overrides,
    describe_active_geometry,
    geometry_preset_names,
    parse_coordinate_list,
)
from simulator.simulator import Simulator
from utils import config


def build_parser():
    parser = argparse.ArgumentParser(description='Run a single SatNetSim simulation.')
    parser.add_argument('--seed', type=int, default=2025)
    parser.add_argument('--duration-us', type=int, default=int(config.SIM_TIME))
    parser.add_argument('--mode', choices=['deterministic', 'randomized'], default='randomized')
    parser.add_argument(
        '--satellite-count', '--node-count',
        dest='node_count',
        type=int,
        help='Explicit satellite count. Overrides preset-derived counts.'
    )
    parser.add_argument('--plane-count', type=int, help='Number of constellation planes.')
    parser.add_argument('--geometry-preset', choices=geometry_preset_names(), default=config.SCENARIO_GEOMETRY_PRESET)
    parser.add_argument('--satellites-per-plane', type=int, help='Explicit satellites per plane.')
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
    parser.add_argument('--slot-duration-us', type=int, default=int(config.LEO_MAC_SLOT_DURATION))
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
    parser.add_argument('--visualize', action='store_true', help='Enable the optional matplotlib visualizer.')
    parser.add_argument('--visualize-headless', action='store_true',
                        help='Save visualization outputs without opening an interactive viewer.')
    parser.add_argument('--visualize-output-dir', default='vis_results',
                        help='Directory for visualization outputs such as GIFs and snapshots.')
    parser.add_argument('--vis-frame-interval-us', type=int, default=20000)
    parser.add_argument('--output', help='Optional JSON output path')
    return parser


def _build_overrides(args):
    overrides = {
        'SIM_TIME': int(args.duration_us),
        'LEO_MAC_SLOT_DURATION': int(args.slot_duration_us),
        'SCENARIO_GEOMETRY_PRESET': str(args.geometry_preset),
        'ENABLE_STATIC_PLOT': False,
        'ENABLE_TIME_PROGRESS_PRINT': False,
        'ENABLE_AUTO_METRICS_PRINT': False,
    }

    if args.node_count is not None:
        overrides['NUMBER_OF_DRONES'] = int(args.node_count)
    if args.plane_count is not None:
        overrides['LEO_CONSTELLATION_NUM_PLANES'] = int(args.plane_count)
    if args.satellites_per_plane is not None:
        overrides['LEO_CONSTELLATION_SATS_PER_PLANE'] = int(args.satellites_per_plane)
    if args.orbit_radius is not None:
        overrides['LEO_ORBIT_RADIUS'] = float(args.orbit_radius)
    if args.altitude is not None:
        overrides['LEO_ORBIT_BASE_ALTITUDE'] = float(args.altitude)
    if args.inclination_deg is not None:
        overrides['LEO_INCLINATION_DEG'] = float(args.inclination_deg)
    if args.raan_spacing_deg is not None:
        overrides['LEO_CONSTELLATION_RAAN_SPACING_DEG'] = float(args.raan_spacing_deg)
    if args.intra_plane_phase_spacing_deg is not None:
        overrides['LEO_CONSTELLATION_INTRA_PLANE_PHASE_SPACING_DEG'] = float(args.intra_plane_phase_spacing_deg)
    if args.inter_plane_phase_offset_deg is not None:
        overrides['LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG'] = float(args.inter_plane_phase_offset_deg)
    if args.phase_mode is not None:
        overrides['LEO_CONSTELLATION_PHASE_MODE'] = str(args.phase_mode)
    if args.enable_ground_stations is not None:
        overrides['ENABLE_GROUND_STATIONS'] = bool(args.enable_ground_stations)
    if args.ground_station_count is not None:
        overrides['GROUND_STATION_COUNT'] = int(args.ground_station_count)
    if args.ground_station_layout is not None:
        overrides['GROUND_STATION_LAYOUT'] = str(args.ground_station_layout)
    if args.ground_station_coords:
        overrides['GROUND_STATION_COORDS'] = parse_coordinate_list(args.ground_station_coords)
    if args.ground_station_ring_radius_scale is not None:
        overrides['GROUND_STATION_RING_RADIUS_SCALE'] = float(args.ground_station_ring_radius_scale)
    if args.ground_station_cluster_radius is not None:
        overrides['GROUND_STATION_CLUSTER_RADIUS'] = float(args.ground_station_cluster_radius)
    if args.ground_station_cluster_center:
        parsed = parse_coordinate_list(args.ground_station_cluster_center)
        if len(parsed) != 1:
            raise SystemExit('Expected exactly one cluster-center coordinate triple.')
        overrides['GROUND_STATION_CLUSTER_CENTER'] = list(parsed[0])

    if args.mode == 'deterministic':
        overrides.update({
            'ENABLE_RANDOMNESS': False,
            'TRAFFIC_MODEL': 'deterministic',
        })
    else:
        overrides.update({
            'ENABLE_RANDOMNESS': True,
        })

    return overrides


def main():
    parser = build_parser()
    args = parser.parse_args()
    overrides = build_geometry_overrides(_build_overrides(args))

    with ConfigOverride(**overrides):
        env = simpy.Environment()
        node_count = int(config.NUMBER_OF_DRONES)
        channel_states = build_channel_states(env, node_count)
        with redirect_stdout(io.StringIO()):
            sim = Simulator(
                seed=args.seed,
                env=env,
                channel_states=channel_states,
                n_drones=node_count,
            )

        visualizer = None
        if args.visualize:
            try:
                from visualization.visualizer import SimulationVisualizer
            except ImportError as exc:
                raise SystemExit(
                    'Visualization requires the optional dependencies in requirements-optional.txt.'
                ) from exc

            visualizer = SimulationVisualizer(
                sim,
                output_dir=args.visualize_output_dir,
                vis_frame_interval=int(args.vis_frame_interval_us),
                enable_interactive=not args.visualize_headless,
            )
            visualizer.run_visualization()

        start = time.time()
        env.run(until=config.SIM_TIME)
        runtime_seconds = time.time() - start

        if visualizer is not None:
            visualizer.finalize()

        payload = {
            'config': {
                'seed': int(args.seed),
                'mode': args.mode,
                'sim_time_us': int(config.SIM_TIME),
                'satellite_count': node_count,
                'number_of_drones': node_count,
                'constellation_planes': int(config.LEO_CONSTELLATION_NUM_PLANES),
                'ground_stations_enabled': bool(config.ENABLE_GROUND_STATIONS),
                'slot_duration_us': int(config.LEO_MAC_SLOT_DURATION),
                **describe_active_geometry(node_count),
                'ground_station_count': int(len(sim.ground_stations)),
            },
            'summary': collect_summary(sim, runtime_seconds),
        }

    result_text = json.dumps(payload, indent=2)
    print(result_text)

    if args.output:
        output_dir = os.path.dirname(args.output)
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(result_text)


if __name__ == "__main__":
    main()
