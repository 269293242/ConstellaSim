"""Configuration for the current SatNetSim baseline.

The active runtime is LEO-only and satellite-focused. A few long-lived
compatibility identifiers remain in this module, but the supported platform is
the SatNetSim stack documented in README.md.
"""

import logging
import math
from utils.ieee_802_11 import IeeeStandard

IEEE_802_11 = IeeeStandard().b_802_11

# --------------------- simulation parameters --------------------- #
MAP_LENGTH = 600  # m, length of the map
MAP_WIDTH = 600  # m, width of the map
MAP_HEIGHT = 100  # m, height of the map
SIM_TIME = 30 * 1e6  # us, total simulation time
NUMBER_OF_DRONES = 10  # compatibility name for the active satellite count
GRID_RESOLUTION = 20  # grid the map for path planning
STATIC_CASE = 0  # whether to simulate a static network
HETEROGENEOUS = 0  # heterogeneous network support (in terms of speed)
LOGGING_LEVEL = logging.INFO  # whether to print the detail information during simulation

# ---------------------- scenario parameters ---------------------- #
SCENARIO_MODE = 'LEO'  # SatNetSim phase-1: LEO-only baseline
SCENARIO_GEOMETRY_PRESET = 'default'  # reusable geometry preset name; CLI can override this per run

# LEO baseline parameters
# NOTE: these are intentionally simplified and are not intended to be physically accurate orbital dynamics.
LEO_DISABLE_ACK = True
LEO_POSITION_UPDATE_INTERVAL = 1 * 1e5  # us, update satellite position every 0.1s
LEO_ORBIT_RADIUS = 100  # m, simplified circular orbit radius in the local simulation frame
LEO_ORBIT_BASE_ALTITUDE = 80  # m, baseline z-height in local frame
LEO_ANGULAR_VELOCITY = 0.01  # rad/s, simplified angular speed
LEO_INCLINATION_DEG = 53.0  # degree
LEO_INITIAL_PHASE_STEP = 2 * math.pi / NUMBER_OF_DRONES  # per-node phase offset
LEO_MAX_LINK_DISTANCE = 260  # m, baseline inter-satellite communication eligibility radius
LEO_ENABLE_PROPAGATION_DELAY = True  # add simple distance/c based delay on unicast links
LEO_MAC_SLOT_DURATION = 6 * 1e3  # us, slotted MAC slot size
LEO_MAC_GUARD_TIME = 10  # us, fixed guard time at slot start
LEO_CONSTELLATION_NUM_PLANES = 2  # phase-6: number of orbital planes in the simple constellation layout
LEO_CONSTELLATION_AUTO_LAYOUT = True  # keep compatibility with the simple baseline auto-layout behavior
LEO_CONSTELLATION_SATS_PER_PLANE = 0  # 0 means derive from active node count; positive values make the layout explicit
LEO_CONSTELLATION_RAAN_SPACING_DEG = 0.0  # 0 means evenly spread planes over 360 degrees
LEO_CONSTELLATION_INTRA_PLANE_PHASE_SPACING_DEG = 0.0  # 0 means evenly spread satellites around each plane
LEO_CONSTELLATION_INTER_PLANE_PHASE_OFFSET_DEG = 0.0  # extra phase offset applied across planes
LEO_CONSTELLATION_PHASE_MODE = 'linear'  # 'aligned', 'linear', or 'alternating'

# phase-7: baseline ground station support
ENABLE_GROUND_STATIONS = False
GROUND_STATION_COUNT = 2
GROUND_STATION_LAYOUT = 'ring'  # options: 'ring', 'manual', 'corner', 'clustered', 'center-plus-edge'
GROUND_STATION_COORDS = []  # used when GROUND_STATION_LAYOUT='manual'; format: [(x, y, z), ...]
GROUND_STATION_ALTITUDE = 0
GROUND_STATION_RING_RADIUS_SCALE = 0.45
GROUND_STATION_RING_START_ANGLE_DEG = 0.0
GROUND_STATION_EDGE_MARGIN = 40.0
GROUND_STATION_CLUSTER_RADIUS = 60.0
GROUND_STATION_CLUSTER_CENTER = []  # optional override for clustered layouts; format: [x, y, z]
GSL_VISIBILITY_UPDATE_INTERVAL = 1 * 1e5  # us
GROUND_STATIONS_GENERATE_TRAFFIC = True
GROUND_STATIONS_ACCEPT_TRAFFIC = True
GROUND_STATIONS_CAN_FORWARD = False  # keep GS as baseline endpoints instead of generic relays
TRAFFIC_INCLUDE_GROUND_STATIONS = True

# phase-8: baseline link-rule distinctions
ISL_ENABLE_SAME_PLANE = True
ISL_ENABLE_ADJACENT_PLANE = True
ISL_SAME_PLANE_MAX_HOP = 1  # ring-neighbor distance in the same plane
ISL_ADJACENT_PLANE_MAX_SAT_OFFSET = 1  # in-plane index distance allowed across adjacent planes
GSL_MAX_LINK_DISTANCE = 450  # m, baseline satellite-ground link limit
GSL_MIN_ELEVATION_DEG = 5.0

# phase-9: baseline channel model split for ISL vs GSL
ISL_PATH_LOSS_EXPONENT = 2.0
GSL_PATH_LOSS_EXPONENT = 2.2
GSL_ADDITIONAL_LOSS_DB = 2.0  # lumped atmospheric/system penalty for GSL
GSL_SYSTEM_GAIN_DB = 15.0  # simple lumped gain for baseline ground terminal viability
GSL_ELEVATION_LOSS_ENABLE = True
GSL_EXTRA_PROPAGATION_DELAY_US = 1.0  # simple fixed overhead term for GSL
ISL_SNR_THRESHOLD = 6.0
GSL_SNR_THRESHOLD = 7.0

# ---------------- experiment controls (randomness/speed) ---------------- #
ENABLE_RANDOMNESS = True  # keep current stochastic baseline behavior by default

# traffic generation controls
TRAFFIC_MODEL = 'poisson'  # options: 'deterministic', 'poisson', 'uniform'
TRAFFIC_DETERMINISTIC_INTERVAL = 2 * 1e5  # us
TRAFFIC_POISSON_RATE = 5  # packets/s
TRAFFIC_UNIFORM_MIN = 5 * 1e5  # us
TRAFFIC_UNIFORM_MAX = 5.05 * 1e5  # us

# routing randomness controls
ROUTING_RANDOM_TIEBREAK = True
ROUTING_TIE_EPSILON = 1.0  # m

# optional lightweight PHY randomness controls
PHY_RANDOM_LOSS_ENABLE = False
PHY_RANDOM_LOSS_PROB = 0.0

# speed controls
FAST_DEBUG_MODE = False
ENABLE_STATIC_PLOT = False
ENABLE_TIME_PROGRESS_PRINT = False
ENABLE_AUTO_METRICS_PRINT = True
CONNECTIVITY_DIAGNOSTICS_ENABLE = True
CONNECTIVITY_SAMPLING_INTERVAL = 1 * 1e5  # us
RECEIVE_CHECK_INTERVAL = 5  # us
PACKET_FEED_INTERVAL = 10  # us

MAX_QUEUE_SIZE = 200  # maximum size of a node transmit queue

# ----------------------- radio parameters ----------------------- #
TRANSMITTING_POWER = 0.1  # in Watt
LIGHT_SPEED = 3 * 1e8  # light speed (m/s)
CARRIER_FREQUENCY = IEEE_802_11['carrier_frequency']  # carrier frequency (Hz)
NOISE_POWER = 4 * 1e-11  # noise power (Watt)
RADIO_SWITCHING_TIME = 100  # us, the switching time of the transceiver mode
SNR_THRESHOLD = IEEE_802_11['snr_threshold']

# ---------------------- packet parameters ----------------------- #
VARIABLE_PAYLOAD_LENGTH = 0  # whether to consider random payload length of data packet
AVERAGE_PAYLOAD_LENGTH = 1024 * 8  # in bit, 1024 bytes
MAXIMUM_PAYLOAD_VARIATION = 1600  # in bit
MAX_TTL = NUMBER_OF_DRONES + 1  # maximum time-to-live value
PACKET_LIFETIME = 10 * 1e6  # 10s
IP_HEADER_LENGTH = 20 * 8  # header length in network layer, 20 byte
MAC_HEADER_LENGTH = 14 * 8  # header length in mac layer, 14 byte

# ---------------------- physical layer -------------------------- #
PATH_LOSS_EXPONENT = 2  # for large-scale fading
PLCP_PREAMBLE = 128 + 16  # including synchronization and SFD (start frame delimiter)
PLCP_HEADER = 8 + 8 + 16 + 16  # including signal, service, length and HEC (header error check)
PHY_HEADER_LENGTH = PLCP_PREAMBLE + PLCP_HEADER  # header length in physical layer, PLCP preamble + PLCP header

ACK_HEADER_LENGTH = 16 * 8  # header length of ACK packet, 16 byte
ACK_PACKET_LENGTH = ACK_HEADER_LENGTH + 14 * 8  # bit

HELLO_PACKET_PAYLOAD_LENGTH = 256  # bit
HELLO_PACKET_LENGTH = IP_HEADER_LENGTH + MAC_HEADER_LENGTH + PHY_HEADER_LENGTH + HELLO_PACKET_PAYLOAD_LENGTH

# define the range of "id" of different types of packets
"""
|--------------|--------------|--------------|--------------|--------------|
0            10000          20000          30000          40000    
|   data pkt   |   hello pkt  |    ack pkt   |    vf pkt    |   grad msg   |
"""
GL_ID_DATA_PACKET = 0
GL_ID_HELLO_PACKET = 10000
GL_ID_ACK_PACKET = 20000
GL_ID_VF_PACKET = 30000
GL_ID_GRAD_MESSAGE = 40000

# ------------------ physical layer parameters ------------------- #
BIT_RATE = IEEE_802_11['bit_rate']
BIT_TRANSMISSION_TIME = 1/BIT_RATE * 1e6
BANDWIDTH = IEEE_802_11['bandwidth']
SENSING_RANGE = 750  # in meter, defines the area where a sending node can disturb a transmission from a third node

# --------------------- mac layer parameters --------------------- #
SLOT_DURATION = IEEE_802_11['slot_duration']
SIFS_DURATION = IEEE_802_11['SIFS']
DIFS_DURATION = SIFS_DURATION + (2 * SLOT_DURATION)
CW_MIN = 31  # initial contention window size
ACK_TIMEOUT = ACK_PACKET_LENGTH / BIT_RATE * 1e6 + SIFS_DURATION + 50  # maximum waiting time for ACK, in us
MAX_RETRANSMISSION_ATTEMPT = 5
