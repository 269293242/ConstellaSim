import random
from utils import config
from mobility.scenario_geometry import get_constellation_position, get_ground_station_positions


def get_random_start_point_3d(sim_seed, n_nodes=None):
    if n_nodes is None:
        n_nodes = config.NUMBER_OF_DRONES
    start_positions = []
    for i in range(n_nodes):
        random.seed(sim_seed + i)
        position_x = random.uniform(1, config.MAP_LENGTH - 1)
        position_y = random.uniform(1, config.MAP_WIDTH - 1)
        position_z = random.uniform(1, config.MAP_HEIGHT - 1)

        start_positions.append(tuple([position_x, position_y, position_z]))

    return start_positions


def get_leo_constellation_start_point_3d(n_nodes):
    """
    Phase-6 initialization: place nodes on a simple multi-plane constellation at t=0.
    """
    return [tuple(get_constellation_position(node_id, n_nodes, t_seconds=0.0)) for node_id in range(n_nodes)]

def get_customized_start_point_3d():
    start_positions = []
    for i in range(config.NUMBER_OF_DRONES):
        input_str = input('Please input the coordinates of a node, e.g., 10, 20, 1')
        position_x, position_y, position_z = map(float, input_str.split(','))

        start_positions.append(tuple([position_x, position_y, position_z]))

    return start_positions

