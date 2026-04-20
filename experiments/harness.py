import itertools
import json
import math
import time
import traceback
from collections import defaultdict
from contextlib import redirect_stdout
from contextlib import ContextDecorator
from copy import deepcopy
import io

import simpy

from mobility.scenario_geometry import build_geometry_overrides, describe_active_geometry
from simulator.simulator import Simulator
from utils import config


ID_KEYS = [
    'GL_ID_DATA_PACKET',
    'GL_ID_HELLO_PACKET',
    'GL_ID_ACK_PACKET',
    'GL_ID_VF_PACKET',
    'GL_ID_GRAD_MESSAGE',
]
BASE_ID_VALUES = {key: getattr(config, key) for key in ID_KEYS}


def _reset_packet_ids():
    for key, value in BASE_ID_VALUES.items():
        setattr(config, key, value)


class ConfigOverride(ContextDecorator):
    """
    Apply a temporary config override for reproducible experiments.
    """

    def __init__(self, **overrides):
        self.overrides = overrides
        self.saved = {}
        self.saved_ids = {}
        self.saved_derived = {}

    def __enter__(self):
        self.saved = {key: getattr(config, key) for key in self.overrides}
        self.saved_ids = {key: getattr(config, key) for key in ID_KEYS}
        self.saved_derived = {
            'LEO_INITIAL_PHASE_STEP': config.LEO_INITIAL_PHASE_STEP,
        }

        for key, value in self.overrides.items():
            setattr(config, key, value)

        if 'NUMBER_OF_DRONES' in self.overrides:
            n_drones = int(self.overrides['NUMBER_OF_DRONES'])
            config.LEO_INITIAL_PHASE_STEP = 2 * math.pi / max(1, n_drones)

        _reset_packet_ids()
        return self

    def __exit__(self, exc_type, exc, tb):
        for key, value in self.saved.items():
            setattr(config, key, value)
        for key, value in self.saved_ids.items():
            setattr(config, key, value)
        for key, value in self.saved_derived.items():
            setattr(config, key, value)
        return False


def build_channel_states(env, n_drones):
    return {i: simpy.Resource(env, capacity=1) for i in range(n_drones)}


def _mean_or_zero(values):
    return (sum(values) / len(values)) if values else 0


def _hop_count_distribution(hop_values):
    distribution = defaultdict(int)
    for hop_value in hop_values:
        distribution[str(int(hop_value))] += 1
    return dict(sorted(distribution.items(), key=lambda item: int(item[0])))


def collect_summary(simulator, runtime_seconds):
    metrics = simulator.metrics
    generated = int(metrics.datapacket_generated_num)
    arrived = int(len(metrics.datapacket_arrived))
    pdr = (arrived / generated * 100.0) if generated else 0.0
    delivered_delays_us = list(metrics.deliver_time_dict.values())
    avg_delay_ms = (_mean_or_zero(delivered_delays_us) / 1e3) if delivered_delays_us else 0.0
    sim_time_seconds = float(config.SIM_TIME) / 1e6 if config.SIM_TIME else 0.0
    delivered_bits = int(sum(metrics.arrived_flow_type_bits.values()))
    average_packet_throughput_kbps = (_mean_or_zero(list(metrics.throughput_dict.values())) / 1e3) \
        if metrics.throughput_dict else 0.0
    total_throughput_kbps = (delivered_bits / sim_time_seconds / 1e3) if sim_time_seconds else 0.0
    hop_values = [int(value) for value in metrics.hop_cnt_dict.values()]
    ack_packet_tx_count = int(metrics.control_packet_type_counts.get('AckPacket', 0))
    flow_keys = sorted(set(metrics.generated_flow_type_counts) | set(metrics.arrived_flow_type_counts))
    flow_metrics = {}
    for flow_key in flow_keys:
        flow_generated = int(metrics.generated_flow_type_counts.get(flow_key, 0))
        flow_arrived = int(metrics.arrived_flow_type_counts.get(flow_key, 0))
        flow_delays = metrics.arrived_flow_type_delay_us.get(flow_key, [])
        flow_hops = [int(value) for value in metrics.arrived_flow_type_hop_counts.get(flow_key, [])]
        flow_delivered_bits = int(metrics.arrived_flow_type_bits.get(flow_key, 0))
        aggregate_throughput_kbps = round(
            (flow_delivered_bits / sim_time_seconds / 1e3) if sim_time_seconds else 0.0,
            6,
        )
        flow_metrics[flow_key] = {
            'generated_packets': flow_generated,
            'arrived_packets': flow_arrived,
            'generated_bits': int(metrics.generated_flow_type_bits.get(flow_key, 0)),
            'delivered_bits': flow_delivered_bits,
            'pdr_percent': round((flow_arrived / flow_generated * 100.0) if flow_generated else 0.0, 6),
            'average_delay_ms': round((_mean_or_zero(flow_delays) / 1e3) if flow_delays else 0.0, 6),
            'aggregate_throughput_kbps': aggregate_throughput_kbps,
            'total_throughput_kbps': aggregate_throughput_kbps,
            'average_packet_throughput_kbps': round(
                (_mean_or_zero(metrics.arrived_flow_type_throughput_bps.get(flow_key, [])) / 1e3),
                6,
            ) if metrics.arrived_flow_type_throughput_bps.get(flow_key) else 0.0,
            'average_hop_count': round(_mean_or_zero(flow_hops), 6) if flow_hops else 0.0,
            'min_hop_count': min(flow_hops) if flow_hops else 0,
            'max_hop_count': max(flow_hops) if flow_hops else 0,
        }

    hop_distribution = _hop_count_distribution(hop_values)
    routing_load_proxy = (metrics.control_packet_num / arrived) if arrived else 0.0

    return {
        'success': True,
        'runtime_seconds': round(runtime_seconds, 3),
        'generated_packets': generated,
        'arrived_packets': arrived,
        'pdr_percent': round(pdr, 6),
        'average_delay_ms': round(avg_delay_ms, 6),
        'total_throughput_kbps': round(total_throughput_kbps, 6),
        'average_packet_throughput_kbps': round(average_packet_throughput_kbps, 6),
        'delivered_data_bits': delivered_bits,
        'average_hop_count': round(_mean_or_zero(hop_values), 6),
        'min_hop_count': min(hop_values) if hop_values else 0,
        'max_hop_count': max(hop_values) if hop_values else 0,
        'hop_count_distribution': hop_distribution,
        'control_packet_tx_count': int(metrics.control_packet_num),
        'ack_packet_tx_count': ack_packet_tx_count,
        'data_packet_tx_count': int(metrics.data_packet_tx_count),
        'control_packet_breakdown': dict(metrics.control_packet_type_counts),
        'routing_load_proxy': round(routing_load_proxy, 6),
        'collision_count': int(metrics.collision_num),
        'average_mac_delay_ms': round(_mean_or_zero(metrics.mac_delay), 6),
        'average_topology_aware_neighbor_count': round(_mean_or_zero(metrics.avg_neighbor_count_time_series), 6),
        'average_isl_eligible_degree': round(_mean_or_zero(metrics.avg_isl_degree_time_series), 6),
        'average_gsl_visible_satellites': round(_mean_or_zero(metrics.avg_gsl_visibility_time_series), 6),
        'isolation_events': int(metrics.isolation_events),
        'isolated_nodes': sorted(int(node_id) for node_id in metrics.isolated_nodes),
        'generated_flow_types': dict(metrics.generated_flow_type_counts),
        'arrived_flow_types': dict(metrics.arrived_flow_type_counts),
        'flow_metrics': flow_metrics,
        'throughput_metrics': {
            'total_throughput_kbps': round(total_throughput_kbps, 6),
            'average_packet_throughput_kbps': round(average_packet_throughput_kbps, 6),
            'delivered_data_bits': delivered_bits,
        },
        'hop_count_metrics': {
            'average_hop_count': round(_mean_or_zero(hop_values), 6),
            'min_hop_count': min(hop_values) if hop_values else 0,
            'max_hop_count': max(hop_values) if hop_values else 0,
            'distribution': hop_distribution,
        },
        'overhead_metrics': {
            'control_packet_tx_count': int(metrics.control_packet_num),
            'ack_packet_tx_count': ack_packet_tx_count,
            'data_packet_tx_count': int(metrics.data_packet_tx_count),
            'control_packet_breakdown': dict(metrics.control_packet_type_counts),
            'routing_load_proxy': round(routing_load_proxy, 6),
        },
        'active_node_count': int(len(simulator.active_nodes)),
        'satellite_count': int(len(simulator.nodes)),
        'ground_station_count': int(len(simulator.ground_stations)),
    }


def collect_fingerprint(simulator):
    metrics = simulator.metrics
    return {
        'generated_packets': int(metrics.datapacket_generated_num),
        'arrived_ids': sorted(int(packet_id) for packet_id in metrics.datapacket_arrived),
        'deliveries': [[int(key), int(value)] for key, value in sorted(metrics.deliver_time_dict.items())],
        'hop_counts': [[int(key), int(value)] for key, value in sorted(metrics.hop_cnt_dict.items())],
        'collision_count': int(metrics.collision_num),
        'average_neighbor_series': [round(float(value), 9) for value in metrics.avg_neighbor_count_time_series],
        'generated_flow_types': dict(metrics.generated_flow_type_counts),
        'arrived_flow_types': dict(metrics.arrived_flow_type_counts),
    }


def run_single(seed, n_drones=None, overrides=None):
    overrides = build_geometry_overrides(deepcopy(overrides or {}))
    overrides.setdefault('FAST_DEBUG_MODE', True)
    overrides.setdefault('ENABLE_STATIC_PLOT', False)
    overrides.setdefault('ENABLE_TIME_PROGRESS_PRINT', False)
    overrides.setdefault('ENABLE_AUTO_METRICS_PRINT', False)

    if n_drones is None:
        n_drones = int(overrides.get('NUMBER_OF_DRONES', config.NUMBER_OF_DRONES))

    start = time.time()
    try:
        with ConfigOverride(**overrides):
            env = simpy.Environment()
            channel_states = build_channel_states(env, n_drones)
            with redirect_stdout(io.StringIO()):
                sim = Simulator(seed=seed, env=env, channel_states=channel_states, n_drones=n_drones)
                env.run(until=config.SIM_TIME)
            runtime_seconds = time.time() - start
            return {
                'seed': int(seed),
                'config': {
                    'sim_time_us': int(config.SIM_TIME),
                    'mode': 'deterministic' if not config.ENABLE_RANDOMNESS else 'randomized',
                    'slot_duration_us': int(config.LEO_MAC_SLOT_DURATION),
                    'satellite_count': int(n_drones),
                    'number_of_drones': int(n_drones),
                    'constellation_planes': int(config.LEO_CONSTELLATION_NUM_PLANES),
                    'ground_stations_enabled': bool(config.ENABLE_GROUND_STATIONS),
                    **describe_active_geometry(n_drones),
                    'ground_station_count': int(len(sim.ground_stations)),
                },
                'summary': collect_summary(sim, runtime_seconds),
                'fingerprint': collect_fingerprint(sim),
            }
    except Exception:
        runtime_seconds = time.time() - start
        return {
            'seed': int(seed),
            'summary': {
                'success': False,
                'runtime_seconds': round(runtime_seconds, 3),
                'error': traceback.format_exc(),
            },
        }


def run_matrix(seeds, durations_us, mode, slot_durations_us=None, node_counts=None, plane_counts=None, base_overrides=None):
    base_overrides = deepcopy(base_overrides or {})
    slot_durations_us = slot_durations_us or [config.LEO_MAC_SLOT_DURATION]
    node_counts = node_counts if node_counts is not None else [None]
    plane_counts = plane_counts if plane_counts is not None else [None]

    mode_overrides = {}
    if mode == 'deterministic':
        mode_overrides.update({
            'ENABLE_RANDOMNESS': False,
            'TRAFFIC_MODEL': 'deterministic',
        })
    else:
        mode_overrides.update({
            'ENABLE_RANDOMNESS': True,
        })

    runs = []
    for duration_us, slot_duration_us, node_count, plane_count, seed in itertools.product(
        durations_us, slot_durations_us, node_counts, plane_counts, seeds
    ):
        overrides = deepcopy(base_overrides)
        overrides.update(mode_overrides)
        overrides.update({
            'SIM_TIME': int(duration_us),
            'LEO_MAC_SLOT_DURATION': int(slot_duration_us),
        })
        if node_count is not None:
            overrides['NUMBER_OF_DRONES'] = int(node_count)
        if plane_count is not None:
            overrides['LEO_CONSTELLATION_NUM_PLANES'] = int(plane_count)
        runs.append(run_single(seed=seed, overrides=overrides))

    return runs


def deterministic_regression(base_overrides=None):
    overrides = deepcopy(base_overrides or {})
    overrides.update({
        'ENABLE_RANDOMNESS': False,
        'TRAFFIC_MODEL': 'deterministic',
    })
    run_a = run_single(seed=111, overrides=overrides)
    run_b = run_single(seed=111, overrides=overrides)
    run_c = run_single(seed=222, overrides=overrides)

    success = all(run['summary']['success'] for run in [run_a, run_b, run_c])
    return {
        'success': success,
        'same_seed_identical': success and run_a['fingerprint'] == run_b['fingerprint'],
        'different_seed_identical': success and run_a['fingerprint'] == run_c['fingerprint'],
        'reference_summary': run_a['summary'],
    }


def randomized_regression(base_overrides=None):
    overrides = deepcopy(base_overrides or {})
    overrides.update({
        'ENABLE_RANDOMNESS': True,
    })
    runs = [run_single(seed=seed, overrides=overrides) for seed in [101, 202, 303]]
    success = all(run['summary']['success'] for run in runs)
    unique_fingerprints = {
        json.dumps(run.get('fingerprint', {}), sort_keys=True) for run in runs if run['summary']['success']
    }
    pdr_values = [run['summary']['pdr_percent'] for run in runs if run['summary']['success']]

    return {
        'success': success,
        'meaningful_variability': len(unique_fingerprints) > 1,
        'pdr_range_percent': [min(pdr_values), max(pdr_values)] if pdr_values else [0, 0],
        'runs': [run['summary'] for run in runs],
    }
