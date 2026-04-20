import simpy
from simulator.log import logger
from phy.phy import Phy
from utils import config


class LeoSlottedMac:
    """
    Simple LEO-only slotted MAC baseline.

    Design goals:
    - deterministic transmission opportunities
    - no carrier sensing
    - no random backoff
    - reuse current queue/routing/PHY pipeline
    """

    def __init__(self, drone):
        self.my_drone = drone
        self.simulator = drone.simulator
        self.env = drone.env
        self.phy = Phy(self)
        self.channel_states = self.simulator.channel_states
        self.enable_ack = not config.LEO_DISABLE_ACK

        self.wait_ack_process_dict = dict()
        self.wait_ack_process_finish = dict()
        self.wait_ack_process_count = 0
        self.wait_ack_process = None

        self.slot_duration = config.LEO_MAC_SLOT_DURATION
        self.guard_time = config.LEO_MAC_GUARD_TIME
        self.slots_per_frame = max(1, self.simulator.n_active_nodes)
        self.my_slot = self.my_drone.identifier % self.slots_per_frame

    def _time_to_next_slot_start(self):
        """
        Return waiting time until the next start boundary of this node's assigned slot.
        """
        current_slot = int(self.env.now // self.slot_duration)
        current_slot_in_frame = current_slot % self.slots_per_frame
        slots_to_wait = (self.my_slot - current_slot_in_frame) % self.slots_per_frame
        slot_start_time = (current_slot + slots_to_wait) * self.slot_duration

        # if we are already inside our slot but not at the boundary, use next frame's slot
        if slot_start_time < self.env.now:
            slot_start_time += self.slots_per_frame * self.slot_duration

        return max(0, slot_start_time - self.env.now)

    def _required_tx_time(self, pkd):
        tx_time = pkd.packet_length / config.BIT_RATE * 1e6
        propagation_time = 0
        if config.LEO_ENABLE_PROPAGATION_DELAY:
            propagation_time = config.LEO_MAX_LINK_DISTANCE / config.LIGHT_SPEED * 1e6

        ack_time = 0
        if self.enable_ack and pkd.transmission_mode == 0:
            ack_time = config.SIFS_DURATION + config.ACK_PACKET_LENGTH / config.BIT_RATE * 1e6

        return self.guard_time + tx_time + propagation_time + ack_time

    def mac_send(self, pkd):
        transmission_attempt = pkd.number_retransmission_attempt[self.my_drone.identifier]
        logger.info('At time: %s (us) ---- Node: %s waits for slot to send packet: %s (attempt: %s)',
                    self.env.now, self.my_drone.identifier, pkd.packet_id, transmission_attempt)

        required_time = self._required_tx_time(pkd)

        if self.slot_duration < required_time:
            logger.warning('Slot duration (%s us) is smaller than required tx window (%s us); transmission may overlap slots.',
                           self.slot_duration, required_time)

        time_to_slot = self._time_to_next_slot_start()
        if time_to_slot > 0:
            yield self.env.timeout(time_to_slot)

        if self.guard_time > 0:
            yield self.env.timeout(self.guard_time)

        if pkd.number_retransmission_attempt[self.my_drone.identifier] == 1:
            pkd.first_attempt_time = self.env.now

        key = ''.join(['mac_send', str(self.my_drone.identifier), '_', str(pkd.packet_id)])
        self.my_drone.mac_process_finish[key] = 1

        with self.channel_states[self.my_drone.identifier].request() as req:
            yield req
            pkd.transmitting_start_time = self.env.now

            if pkd.transmission_mode == 0:
                next_hop_id = pkd.next_hop_id
                pkd.increase_ttl()
                self.phy.unicast(pkd, next_hop_id)
                yield self.env.timeout(pkd.packet_length / config.BIT_RATE * 1e6)

                if self.enable_ack:
                    key2 = ''.join(['wait_ack', str(self.my_drone.identifier), '_', str(pkd.packet_id)])
                    self.wait_ack_process = self.env.process(self.wait_ack(pkd))
                    self.wait_ack_process_dict[key2] = self.wait_ack_process
                    self.wait_ack_process_finish[key2] = 0
                    yield self.env.timeout(config.SIFS_DURATION + config.ACK_PACKET_LENGTH / config.BIT_RATE * 1e6)

            elif pkd.transmission_mode == 1:
                pkd.increase_ttl()
                self.phy.broadcast(pkd)
                yield self.env.timeout(pkd.packet_length / config.BIT_RATE * 1e6)

    def wait_ack(self, pkd):
        try:
            yield self.env.timeout(config.ACK_TIMEOUT)
            self.my_drone.routing_protocol.penalize(pkd)

            logger.info('At time: %s (us) ---- ACK timeout of packet: %s',
                        self.env.now, pkd.packet_id)

            if pkd.number_retransmission_attempt[self.my_drone.identifier] < config.MAX_RETRANSMISSION_ATTEMPT:
                yield self.env.process(self.my_drone.packet_coming(pkd))
            else:
                self.simulator.metrics.mac_delay.append((self.simulator.env.now - pkd.first_attempt_time) / 1e3)
                key2 = ''.join(['wait_ack', str(self.my_drone.identifier), '_', str(pkd.packet_id)])
                self.my_drone.mac_protocol.wait_ack_process_finish[key2] = 1

                logger.info('At time: %s (us) ---- Packet: %s is dropped!',
                            self.env.now, pkd.packet_id)

        except simpy.Interrupt:
            logger.info('At time: %s (us) ---- Node: %s receives ACK for data packet: %s',
                        self.env.now, self.my_drone.identifier, pkd.packet_id)
