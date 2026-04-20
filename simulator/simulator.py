import simpy
import random
from phy.channel import Channel
from entities.satellite_node import SatelliteNode
from entities.ground_station import GroundStation
from mobility.scenario_geometry import describe_active_geometry
from phy.large_scale_fading import is_link_eligible
from simulator.metrics import Metrics
from mobility import start_coords
from mobility.leo_constellation_layout import get_constellation_slot
from utils import config


class Simulator:
    """
    SatNetSim simulation environment.

    Attributes:
        env: simpy environment
        total_simulation_time: total simulation horizon, in microseconds
        n_drones: compatibility name for the active satellite count
        channel_states: a dictionary, used to describe the channel usage
        channel: wireless channel
        metrics: Metrics class, used to record the network performance
        drones: backward-compatible alias for the satellite-node list
    """

    def __init__(self,
                 seed,
                 env,
                 channel_states,
                 n_drones,
                 total_simulation_time=config.SIM_TIME):

        self.env = env
        self.seed = seed
        self.total_simulation_time = total_simulation_time  # total simulation time (us)

        self.n_drones = n_drones  # compatibility name for the active satellite count
        self.channel_states = channel_states
        self.channel = Channel(self.env)
        self.metrics = None
        self.geometry_summary = describe_active_geometry(n_drones)

        if str(config.SCENARIO_MODE).upper() == 'LEO':
            start_position = start_coords.get_leo_constellation_start_point_3d(n_drones)
        else:
            position_seed = seed if config.ENABLE_RANDOMNESS else 0
            start_position = start_coords.get_random_start_point_3d(position_seed, n_nodes=n_drones)
        # start_position = start_coords.get_customized_start_point_3d()

        gs_positions = start_coords.get_ground_station_positions() if config.ENABLE_GROUND_STATIONS else []
        total_active_nodes = n_drones + len(gs_positions)
        self.n_active_nodes = total_active_nodes
        for node_id in range(total_active_nodes):
            if node_id not in self.channel_states:
                self.channel_states[node_id] = simpy.Resource(self.env, capacity=1)

        self.nodes = []
        self.drones = self.nodes  # backward-compatible alias for existing modules
        self.ground_stations = []
        self.active_nodes = []
        self.node_lookup = {}
        print('Seed is: ', self.seed)
        for i in range(n_drones):
            if config.HETEROGENEOUS:
                if config.ENABLE_RANDOMNESS:
                    speed = random.randint(5, 60)
                else:
                    speed = 10
            else:
                speed = 10

            print('Node: ', i, ' initial location is at: ', start_position[i], ' speed is: ', speed)
            node = SatelliteNode(env=env,
                                 node_id=i,
                                 coords=start_position[i],
                                 speed=speed,
                                 inbox=self.channel.create_inbox_for_receiver(i),
                                 simulator=self)
            plane_index, sat_index, num_planes, sats_per_plane = get_constellation_slot(i, n_drones)
            node.plane_index = plane_index
            node.sat_index_in_plane = sat_index
            node.num_planes = num_planes
            node.sats_per_plane = sats_per_plane

            self.nodes.append(node)
            self._register_active_node(node)

        for i, coords in enumerate(gs_positions):
            gs_node_id = self.n_drones + i
            gs = GroundStation(gs_id=f'GS-{i}',
                               coords=coords,
                               env=env,
                               node_id=gs_node_id,
                               inbox=self.channel.create_inbox_for_receiver(gs_node_id),
                               simulator=self)
            self.ground_stations.append(gs)
            self._register_active_node(gs)
            print('Ground station: ', gs.display_identifier, ' initial location is at: ', tuple(gs.coords))

        self.geometry_summary = describe_active_geometry(n_drones)
        self.geometry_summary['ground_station_count'] = len(self.ground_stations)

        self.max_ttl = max(config.MAX_TTL, self.n_active_nodes + 1)
        self.packet_endpoints = [
            node for node in self.active_nodes if getattr(node, 'accepts_data_packets', True)
        ]
        self.metrics = Metrics(self)  # use to record the network performance

        if self.ground_stations:
            self.env.process(self.track_ground_station_visibility())

        if config.ENABLE_STATIC_PLOT and not config.FAST_DEBUG_MODE:
            from visualization.static_drawing import scatter_plot
            scatter_plot(self)

        if config.ENABLE_AUTO_METRICS_PRINT:
            self.env.process(self.show_performance())
        if config.ENABLE_TIME_PROGRESS_PRINT and not config.FAST_DEBUG_MODE:
            self.env.process(self.show_time())

    def show_time(self):
        while True:
            print('At time: ', self.env.now / 1e6, ' s.')

            # the simulation process is displayed every 0.5s
            yield self.env.timeout(0.5*1e6)

    def show_performance(self):
        yield self.env.timeout(self.total_simulation_time - 1)

        if config.ENABLE_STATIC_PLOT and not config.FAST_DEBUG_MODE:
            from visualization.static_drawing import scatter_plot
            scatter_plot(self)

        self.metrics.print_metrics()

    def track_ground_station_visibility(self):
        while True:
            for gs in self.ground_stations:
                visible = []
                for sat in self.nodes:
                    if is_link_eligible(gs, sat):
                        visible.append(sat.identifier)
                gs.visible_satellite_ids = visible

            yield self.env.timeout(config.GSL_VISIBILITY_UPDATE_INTERVAL)

    def _register_active_node(self, node):
        self.active_nodes.append(node)
        self.node_lookup[node.identifier] = node

    def get_node(self, node_id):
        return self.node_lookup[node_id]

    def get_traffic_destination_candidates(self, source_node):
        candidates = []
        for node in self.packet_endpoints:
            if node.identifier == source_node.identifier:
                continue
            if source_node.node_type == 'ground_station' and node.node_type == 'ground_station':
                continue
            if not config.TRAFFIC_INCLUDE_GROUND_STATIONS and node.node_type == 'ground_station':
                continue
            candidates.append(node)
        return candidates

    def get_routing_candidates(self, source_node, destination_node):
        candidates = []
        for node in self.active_nodes:
            if node.identifier == source_node.identifier:
                continue
            if node.identifier != destination_node.identifier and not getattr(node, 'can_forward', True):
                continue
            candidates.append(node)
        return candidates
