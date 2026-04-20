from utils import config
from phy.large_scale_fading import propagation_delay_us


class Phy:
    """
    Physical-layer send path for SatNetSim nodes.

    Attributes:
        mac: installed MAC instance
        env: simulation environment created by simpy
        my_drone: compatibility name for the owning node
    """

    def __init__(self, mac):
        self.mac = mac
        self.env = mac.env
        self.my_drone = mac.my_drone

    def unicast(self, packet, next_hop_id):
        """
        Unicast packet through the wireless channel

        Parameters:
            packet: the data packet or ACK packet that needs to be transmitted
            next_hop_id: the identifier of the next-hop node
        """

        # energy consumption
        energy_consumption = (packet.packet_length / config.BIT_RATE) * config.TRANSMITTING_POWER
        self.my_drone.residual_energy -= energy_consumption

        propagation_delay = 0
        if str(config.SCENARIO_MODE).upper() == 'LEO' and config.LEO_ENABLE_PROPAGATION_DELAY:
            next_hop_drone = self.my_drone.simulator.get_node(next_hop_id)
            propagation_delay = propagation_delay_us(self.my_drone, next_hop_drone)

        # transmit through the channel
        message = [packet, self.env.now + propagation_delay, self.my_drone.identifier, 0, packet.channel_id]

        self.my_drone.simulator.metrics.record_phy_transmission(packet)
        self.my_drone.simulator.channel.unicast_put(message, next_hop_id)

    def broadcast(self, packet):
        """
        Broadcast packet through the wireless channel

        Parameters:
        packet: tha packet (hello packet, etc.) that needs to be broadcast
        """

        # energy consumption
        energy_consumption = (packet.packet_length / config.BIT_RATE) * config.TRANSMITTING_POWER
        self.my_drone.residual_energy -= energy_consumption

        # transmit through the channel
        message = [packet, self.env.now, self.my_drone.identifier, 0, packet.channel_id]

        self.my_drone.simulator.metrics.record_phy_transmission(packet)
        self.my_drone.simulator.channel.broadcast_put(message)

    def multicast(self, packet, dst_id_list):
        """
        Multicast packet through the wireless channel

        Parameters:
            packet: tha packet that needs to be multicasted
            dst_id_list: list of ids for multicast destinations
        """

        # a transmission delay should be considered
        yield self.env.timeout(packet.packet_length / config.BIT_RATE * 1e6)

        # energy consumption
        energy_consumption = (packet.packet_length / config.BIT_RATE) * config.TRANSMITTING_POWER
        self.my_drone.residual_energy -= energy_consumption

        # transmit through the channel
        message = [packet, self.env.now, self.my_drone.identifier, packet.channel_id]

        self.my_drone.simulator.metrics.record_phy_transmission(packet)
        self.my_drone.simulator.channel.multicast_put(message, dst_id_list)
