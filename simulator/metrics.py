import numpy as np
from collections import defaultdict
from phy.large_scale_fading import is_link_eligible
from utils import config


class Metrics:
    """
    Statistics collected for the active SatNetSim baseline.

    Exported summary fields intentionally distinguish between:
    - packet delivery ratio (delivered / generated data packets)
    - end-to-end delay of delivered data packets
    - aggregate delivered packet rate over simulation time (`total_throughput_kbps`)
    - mean delivered-packet rate (`average_packet_throughput_kbps`)
    - hop count of delivered data packets
    - control-overhead proxy (`control_packet_tx_count / arrived_packets`)

    In the current LEO baseline, the control-overhead proxy is dominated by
    ACK transmissions rather than a rich routing control plane. It is therefore
    useful as a lightweight overhead indicator, but not as a full routing-load
    metric in the DSDV-style sense.
    """

    def __init__(self, simulator):
        self.simulator = simulator

        self.control_packet_num = 0

        self.datapacket_generated = set()  # all data packets generated
        self.datapacket_arrived = set()  # all data packets that arrives the destination
        self.datapacket_generated_num = 0
        self.generated_flow_type_counts = defaultdict(int)
        self.arrived_flow_type_counts = defaultdict(int)
        self.generated_flow_type_bits = defaultdict(int)
        self.arrived_flow_type_bits = defaultdict(int)
        self.arrived_flow_type_delay_us = defaultdict(list)
        self.arrived_flow_type_throughput_bps = defaultdict(list)
        self.arrived_flow_type_hop_counts = defaultdict(list)

        self.delivery_time = []
        self.deliver_time_dict = defaultdict()

        self.throughput = []
        self.throughput_dict = defaultdict()

        self.hop_cnt = []
        self.hop_cnt_dict = defaultdict()

        self.mac_delay = []

        self.collision_num = 0
        self.data_packet_tx_count = 0
        self.control_packet_type_counts = defaultdict(int)

        # lightweight connectivity diagnostics
        self.connectivity_interval = config.CONNECTIVITY_SAMPLING_INTERVAL
        self.avg_neighbor_count_time_series = []
        self.avg_isl_degree_time_series = []
        self.avg_gsl_visibility_time_series = []
        self.sample_node_ids = [node.identifier for node in self.simulator.nodes[:min(3, self.simulator.n_drones)]]
        self.sample_neighbor_history = defaultdict(list)
        self.sample_ground_station_ids = [
            gs.identifier for gs in self.simulator.ground_stations[:min(3, len(self.simulator.ground_stations))]
        ]
        self.sample_ground_station_visibility_history = defaultdict(list)
        self.isolation_events = 0
        self.isolated_nodes = set()

        if config.CONNECTIVITY_DIAGNOSTICS_ENABLE:
            self.simulator.env.process(self.track_connectivity())

    def _compute_neighbor_counts(self):
        """Compute topology-aware ISL/GSL connectivity diagnostics."""
        active_counts = {}
        isl_counts = {}
        gsl_visibility_counts = {}

        for node in self.simulator.active_nodes:
            cnt = 0
            for other in self.simulator.active_nodes:
                if other.identifier == node.identifier:
                    continue
                if is_link_eligible(node, other):
                    cnt += 1
            active_counts[node.identifier] = cnt

        for satellite in self.simulator.nodes:
            cnt = 0
            for other in self.simulator.nodes:
                if other.identifier == satellite.identifier:
                    continue
                if is_link_eligible(satellite, other):
                    cnt += 1
            isl_counts[satellite.identifier] = cnt

        for gs in self.simulator.ground_stations:
            cnt = 0
            for sat in self.simulator.nodes:
                if is_link_eligible(gs, sat):
                    cnt += 1
            gsl_visibility_counts[gs.identifier] = cnt

        return active_counts, isl_counts, gsl_visibility_counts

    def track_connectivity(self):
        """Periodically collect lightweight topology diagnostics."""
        while True:
            neighbor_counts, isl_counts, gsl_visibility_counts = self._compute_neighbor_counts()
            if neighbor_counts:
                self.avg_neighbor_count_time_series.append(np.mean(list(neighbor_counts.values())))
                self.avg_isl_degree_time_series.append(np.mean(list(isl_counts.values())) if isl_counts else 0)
                self.avg_gsl_visibility_time_series.append(
                    np.mean(list(gsl_visibility_counts.values())) if gsl_visibility_counts else 0
                )

                for node_id in self.sample_node_ids:
                    self.sample_neighbor_history[node_id].append(neighbor_counts.get(node_id, 0))

                for gs_id in self.sample_ground_station_ids:
                    self.sample_ground_station_visibility_history[gs_id].append(gsl_visibility_counts.get(gs_id, 0))

                isolated_now = [node_id for node_id, c in neighbor_counts.items() if c == 0]
                if isolated_now:
                    self.isolation_events += 1
                    self.isolated_nodes.update(isolated_now)

            yield self.simulator.env.timeout(self.connectivity_interval)

    def calculate_metrics(self, received_packet):
        """Calculate the corresponding metrics when the destination receives a data packet successfully"""
        latency = self.simulator.env.now - received_packet.creation_time  # in us
        flow_key = f'{received_packet.src_drone.node_type}->{received_packet.dst_drone.node_type}'
        per_packet_throughput_bps = received_packet.packet_length / (latency / 1e6)

        self.deliver_time_dict[received_packet.packet_id] = latency
        self.throughput_dict[received_packet.packet_id] = per_packet_throughput_bps
        self.hop_cnt_dict[received_packet.packet_id] = received_packet.get_current_ttl()
        self.datapacket_arrived.add(received_packet.packet_id)
        self.arrived_flow_type_counts[flow_key] += 1
        self.arrived_flow_type_bits[flow_key] += int(received_packet.packet_length)
        self.arrived_flow_type_delay_us[flow_key].append(latency)
        self.arrived_flow_type_throughput_bps[flow_key].append(per_packet_throughput_bps)
        self.arrived_flow_type_hop_counts[flow_key].append(received_packet.get_current_ttl())

    def record_generated_data_packet(self, flow_key, packet_length):
        self.datapacket_generated_num += 1
        self.generated_flow_type_counts[flow_key] += 1
        self.generated_flow_type_bits[flow_key] += int(packet_length)

    def record_phy_transmission(self, packet):
        packet_type = packet.__class__.__name__
        if packet_type == 'DataPacket':
            self.data_packet_tx_count += 1
            return

        self.control_packet_num += 1
        self.control_packet_type_counts[packet_type] += 1

    def print_metrics(self):
        # calculate the average end-to-end delay
        e2e_delay = (np.mean(list(self.deliver_time_dict.values())) / 1e3) if self.deliver_time_dict else 0

        # calculate the packet delivery ratio
        pdr = (len(self.datapacket_arrived) / self.datapacket_generated_num * 100) if self.datapacket_generated_num else 0

        # calculate the mean delivered-packet throughput
        average_packet_throughput = (np.mean(list(self.throughput_dict.values())) / 1e3) if self.throughput_dict else 0

        sim_time_seconds = float(config.SIM_TIME) / 1e6 if config.SIM_TIME else 0.0
        delivered_bits = int(sum(self.arrived_flow_type_bits.values()))
        total_throughput = (delivered_bits / sim_time_seconds / 1e3) if sim_time_seconds else 0.0

        # calculate the hop count
        hop_cnt = np.mean(list(self.hop_cnt_dict.values())) if self.hop_cnt_dict else 0

        # calculate the control-overhead proxy
        rl = self.control_packet_num / len(self.datapacket_arrived) if self.datapacket_arrived else 0

        # channel access delay
        average_mac_delay = np.mean(self.mac_delay) if self.mac_delay else 0

        print('Totally send: ', self.datapacket_generated_num, ' data packets')
        print('Packet delivery ratio is: ', pdr, '%')
        print('Average end-to-end delay is: ', e2e_delay, 'ms')
        print('Total control packet count is: ', self.control_packet_num)
        print('Control-overhead proxy is: ', rl)
        print('Aggregate delivered-packet rate is: ', total_throughput, 'Kbps')
        print('Average delivered-packet throughput is: ', average_packet_throughput, 'Kbps')
        print('Average hop count is: ', hop_cnt)
        print('Collision num is: ', self.collision_num)
        print('Average mac delay is: ', average_mac_delay, 'ms')
        print('Generated flow types are: ', dict(self.generated_flow_type_counts))
        print('Arrived flow types are: ', dict(self.arrived_flow_type_counts))

        avg_neighbors = np.mean(self.avg_neighbor_count_time_series) if self.avg_neighbor_count_time_series else 0
        avg_isl_degree = np.mean(self.avg_isl_degree_time_series) if self.avg_isl_degree_time_series else 0
        avg_gsl_visibility = np.mean(self.avg_gsl_visibility_time_series) if self.avg_gsl_visibility_time_series else 0
        print('Average topology-aware eligible neighbor count per active node is: ', avg_neighbors)
        print('Average ISL eligible degree per satellite is: ', avg_isl_degree)
        print('Average visible satellites per ground station is: ', avg_gsl_visibility)

        for node_id in self.sample_node_ids:
            hist = self.sample_neighbor_history[node_id]
            min_neighbor = min(hist) if hist else 0
            max_neighbor = max(hist) if hist else 0
            print(f'Sample node {node_id} neighbor count min/max is: {min_neighbor}/{max_neighbor}')

        for gs_id in self.sample_ground_station_ids:
            hist = self.sample_ground_station_visibility_history[gs_id]
            min_visible = min(hist) if hist else 0
            max_visible = max(hist) if hist else 0
            print(f'Ground station {gs_id} visible satellite count min/max is: {min_visible}/{max_visible}')

        print('Isolation events is: ', self.isolation_events)
        print('Nodes ever isolated are: ', sorted(list(self.isolated_nodes)))
