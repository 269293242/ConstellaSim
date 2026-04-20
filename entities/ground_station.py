from entities.drone import Drone
from mobility.static_3d import Static3D
from utils import config


class GroundStation(Drone):
    """
    Baseline active ground station.

    In active mode it reuses the current routing/MAC/PHY pipeline while staying:
    - fixed in position
    - endpoint-oriented by default (not a generic relay)
    - lightweight enough to preserve the existing LEO baseline behavior
    """

    def __init__(self, gs_id, coords, env=None, node_id=None, inbox=None, simulator=None):
        # Keep a lightweight compatibility mode for old structural-only call sites.
        if env is None or node_id is None or inbox is None or simulator is None:
            self.identifier = gs_id
            self.display_identifier = gs_id
            self.coords = list(coords)
            self.node_type = 'ground_station'
            self.visible_satellite_ids = []
            self.can_generate_data = False
            self.accepts_data_packets = True
            self.can_forward = False
            return

        super().__init__(env=env,
                         node_id=node_id,
                         coords=coords,
                         speed=0,
                         inbox=inbox,
                         simulator=simulator,
                         node_type='ground_station',
                         display_identifier=gs_id,
                         can_generate_data=config.GROUND_STATIONS_GENERATE_TRAFFIC,
                         accepts_data_packets=config.GROUND_STATIONS_ACCEPT_TRAFFIC,
                         can_forward=config.GROUND_STATIONS_CAN_FORWARD,
                         mobility_model_cls=Static3D)
        self.visible_satellite_ids = []
