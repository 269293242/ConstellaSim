from utils import config
from mobility.scenario_geometry import get_constellation_position, get_constellation_slot


class LeoCircular3D:
    """
    Phase-1 simplified LEO mobility model.

    This model intentionally keeps complexity low:
    - circular trajectory in a local simulation frame
    - fixed inclination
    - per-node initial phase offset
    - constant angular velocity
    """

    def __init__(self, drone):
        self.model_identifier = 'LeoCircular3D'
        self.my_drone = drone
        self.position_update_interval = config.LEO_POSITION_UPDATE_INTERVAL
        self.angular_velocity = config.LEO_ANGULAR_VELOCITY
        self.plane_index, self.sat_index_in_plane, self.num_planes, self.sats_per_plane = get_constellation_slot(
            self.my_drone.identifier, self.my_drone.simulator.n_drones
        )

        self.my_drone.simulator.env.process(self.mobility_update(self.my_drone))

    def _position_at_time(self, t_seconds):
        return get_constellation_position(self.my_drone.identifier, self.my_drone.simulator.n_drones, t_seconds)

    def mobility_update(self, drone):
        while True:
            if config.STATIC_CASE == 0:
                t_now = drone.simulator.env.now / 1e6
                t_next = (drone.simulator.env.now + self.position_update_interval) / 1e6

                current_position = self._position_at_time(t_now)
                next_position = self._position_at_time(t_next)

                drone.coords = current_position
                dt = self.position_update_interval / 1e6
                drone.velocity = [
                    (next_position[0] - current_position[0]) / dt,
                    (next_position[1] - current_position[1]) / dt,
                    (next_position[2] - current_position[2]) / dt,
                ]

            yield drone.simulator.env.timeout(self.position_update_interval)
