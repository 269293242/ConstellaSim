import math
from simulator.log import logger
from phy.channel import channels_overlap
from utils import config
from utils.util_function import euclidean_distance_3d, euclidean_distance_2d


def is_link_eligible(receiver, transmitter):
    """
    Baseline phase-8 link eligibility with explicit ISL/GSL distinction.
    """
    if str(config.SCENARIO_MODE).upper() == 'LEO':
        receiver_type = getattr(receiver, 'node_type', 'satellite')
        transmitter_type = getattr(transmitter, 'node_type', 'satellite')

        if receiver_type == 'satellite' and transmitter_type == 'satellite':
            return is_isl_eligible(receiver, transmitter)

        if receiver_type != transmitter_type:
            if receiver_type == 'ground_station':
                return is_gsl_eligible(receiver, transmitter)
            return is_gsl_eligible(transmitter, receiver)

        return False
    return True


def _ring_distance(i, j, ring_size):
    direct = abs(i - j)
    return min(direct, ring_size - direct)


def is_isl_eligible(receiver_sat, transmitter_sat):
    if euclidean_distance_3d(receiver_sat.coords, transmitter_sat.coords) > config.LEO_MAX_LINK_DISTANCE:
        return False

    rx_plane = getattr(receiver_sat, 'plane_index', None)
    tx_plane = getattr(transmitter_sat, 'plane_index', None)
    rx_sat_idx = getattr(receiver_sat, 'sat_index_in_plane', None)
    tx_sat_idx = getattr(transmitter_sat, 'sat_index_in_plane', None)
    num_planes = getattr(receiver_sat, 'num_planes', None)
    sats_per_plane = getattr(receiver_sat, 'sats_per_plane', None)

    # fallback: if topology metadata is missing, keep distance-only baseline
    if None in (rx_plane, tx_plane, rx_sat_idx, tx_sat_idx, num_planes, sats_per_plane):
        return True

    # same-plane ring neighbors
    if config.ISL_ENABLE_SAME_PLANE and rx_plane == tx_plane:
        if _ring_distance(rx_sat_idx, tx_sat_idx, sats_per_plane) <= config.ISL_SAME_PLANE_MAX_HOP:
            return True

    # adjacent-plane neighbors with bounded in-plane index offset
    if config.ISL_ENABLE_ADJACENT_PLANE:
        plane_delta = _ring_distance(rx_plane, tx_plane, num_planes)
        if plane_delta == 1:
            if _ring_distance(rx_sat_idx, tx_sat_idx, sats_per_plane) <= config.ISL_ADJACENT_PLANE_MAX_SAT_OFFSET:
                return True

    return False


def is_gsl_eligible(ground_station, satellite):
    distance = euclidean_distance_3d(ground_station.coords, satellite.coords)
    if distance > config.GSL_MAX_LINK_DISTANCE:
        return False

    dz = satellite.coords[2] - ground_station.coords[2]
    if distance <= 0 or dz <= 0:
        return False

    elevation_deg = math.degrees(math.asin(max(-1.0, min(1.0, dz / distance))))
    return elevation_deg >= config.GSL_MIN_ELEVATION_DEG


def link_type(receiver, transmitter):
    receiver_type = getattr(receiver, 'node_type', 'satellite')
    transmitter_type = getattr(transmitter, 'node_type', 'satellite')
    if receiver_type == 'satellite' and transmitter_type == 'satellite':
        return 'ISL'
    if receiver_type != transmitter_type:
        return 'GSL'
    return 'UNKNOWN'


def propagation_delay_us(receiver, transmitter):
    distance = euclidean_distance_3d(receiver.coords, transmitter.coords)
    base_delay = distance / config.LIGHT_SPEED * 1e6
    if link_type(receiver, transmitter) == 'GSL':
        return base_delay + config.GSL_EXTRA_PROPAGATION_DELAY_US
    return base_delay


def link_snr_threshold(receiver, transmitter):
    if link_type(receiver, transmitter) == 'GSL':
        return config.GSL_SNR_THRESHOLD
    return config.ISL_SNR_THRESHOLD


def sinr_calculator(my_drone, main_drones_list, all_transmitting_drones_list):
    """
    Calculate signal-to-interference-plus-noise ratio.

    Parameters:
        my_drone: compatibility name for the receiver node
        main_drones_list: list of transmitters that want to send to the receiver
        all_transmitting_drones_list: list of all nodes currently transmitting

    Returns:
        List of SINR values for each candidate transmitter
    """

    simulator = my_drone.simulator
    transmit_power = config.TRANSMITTING_POWER
    noise_power = config.NOISE_POWER

    sinr_list = []  # record the sinr of all transmitter
    receiver = my_drone

    for pair in main_drones_list:  # each pair includes the main drone id and the channel id
        main_drone_id = pair[0]  # drone id of main transmitter
        channel_id = pair[1]  # channel id of main transmitter
        transmitter = simulator.get_node(main_drone_id)

        if not is_link_eligible(receiver, transmitter):
            sinr_list.append(float('-inf'))
            continue

        interference_list = [x[0] for x in all_transmitting_drones_list]
        channel_list = [x[1] for x in all_transmitting_drones_list]

        main_link_path_loss = general_path_loss(receiver, transmitter)
        receive_power = transmit_power * main_link_path_loss
        interference_power = 0

        real_interference_nodes = []

        for i in range(0, len(interference_list)):
            if interference_list[i] != main_drone_id:  # possible interference
                if channels_overlap(channel_id, channel_list[i]):
                    interference = simulator.get_node(interference_list[i])
                    if is_link_eligible(receiver, interference):
                        real_interference_nodes.append(interference_list[i])

                        interference_link_path_loss = general_path_loss(receiver, interference)
                        interference_power += transmit_power * interference_link_path_loss
                else:
                    # it means that two sub-channel is non-overlapping
                    pass

        sinr = 10 * math.log10(receive_power / (noise_power + interference_power))

        if real_interference_nodes:
            logger.info('At time: %s (us) ---- Packets collision: Main node is: %s, interference node is: %s, ',
                        simulator.env.now, main_drone_id, real_interference_nodes)

            simulator.metrics.collision_num += 1
        else:
            pass

        logger.info('At time: %s (us) ---- The SINR of main link between node (Tx) %s and node (Rx) %s is: %s',
                    simulator.env.now, main_drone_id, receiver.identifier, sinr)

        sinr_list.append(sinr)

    return sinr_list


def general_path_loss(receiver, transmitter):
    """
    General path loss model of line-of-sight channels without system loss.

    Parameters:
        receiver: receiving node
        transmitter: transmitting node

    Returns:
        path loss
    """

    c = config.LIGHT_SPEED
    fc = config.CARRIER_FREQUENCY
    distance = euclidean_distance_3d(receiver.coords, transmitter.coords)
    if distance == 0:
        return 1

    ltype = link_type(receiver, transmitter)
    if ltype == 'ISL':
        alpha = config.ISL_PATH_LOSS_EXPONENT
        return (c / (4 * math.pi * fc * distance)) ** alpha

    if ltype == 'GSL':
        alpha = config.GSL_PATH_LOSS_EXPONENT
        fspl = (c / (4 * math.pi * fc * distance)) ** alpha
        extra_linear = 10 ** (config.GSL_ADDITIONAL_LOSS_DB / 10)
        system_gain_linear = 10 ** (config.GSL_SYSTEM_GAIN_DB / 10)

        # simple elevation-dependent attenuation
        elevation_penalty_linear = 1.0
        if config.GSL_ELEVATION_LOSS_ENABLE:
            dz = transmitter.coords[2] - receiver.coords[2]
            if getattr(receiver, 'node_type', 'satellite') == 'satellite':
                dz = receiver.coords[2] - transmitter.coords[2]
            elevation_deg = math.degrees(math.asin(max(-1.0, min(1.0, dz / distance))))
            elevation_penalty_linear = 1 + max(0.0, (30.0 - elevation_deg) / 30.0)

        return (fspl * system_gain_linear) / (extra_linear * elevation_penalty_linear)

    # fallback
    alpha = config.PATH_LOSS_EXPONENT
    return (c / (4 * math.pi * fc * distance)) ** alpha

def probabilistic_los_path_loss(receiver, transmitter):
    """
    Probabilistic line-of-sight path loss helper retained for optional experiments.

    Parameters:
        receiver: receiving node
        transmitter: transmitting node

    Returns:
        path loss
    """

    c = config.LIGHT_SPEED
    fc = config.CARRIER_FREQUENCY
    alpha = 2  # path loss exponent
    eta_los = 0.1
    eta_nlos = 21
    a = 4.88
    b = 0.429

    distance = euclidean_distance_3d(receiver.coords, transmitter.coords)
    horizontal_dist = euclidean_distance_2d(receiver, transmitter)
    vertical_dist = max(receiver.coords[2], transmitter.coords[2])

    elevation_angle = math.atan(horizontal_dist / vertical_dist) * 180 / math.pi

    los_prob = 1 / (1 + a * math.exp(-b * (elevation_angle - a)))
    nlos_prob = 1 - los_prob

    if distance != 0:
        path_loss_los = ((c / (4 * math.pi * fc * distance)) ** alpha) * (10 ** (eta_los / 10))
        path_loss_nlos = ((c / (4 * math.pi * fc * distance)) ** alpha) * (10 ** (eta_nlos / 10))
    else:
        path_loss_los = 1
        path_loss_nlos = 1

    path_loss = los_prob * path_loss_los + nlos_prob * path_loss_nlos
    return path_loss


def maximum_communication_range():
    if str(config.SCENARIO_MODE).upper() == 'LEO':
        return config.LEO_MAX_LINK_DISTANCE

    c = config.LIGHT_SPEED
    fc = config.CARRIER_FREQUENCY
    alpha = config.PATH_LOSS_EXPONENT  # path loss exponent
    transmit_power_db = 10 * math.log10(config.TRANSMITTING_POWER)
    noise_power_db = 10 * math.log10(config.NOISE_POWER)
    snr_threshold_db = config.SNR_THRESHOLD

    path_loss_db = transmit_power_db - noise_power_db - snr_threshold_db

    max_comm_range = (c * (10 ** (path_loss_db / (alpha * 10)))) / (4 * math.pi * fc)

    return max_comm_range
