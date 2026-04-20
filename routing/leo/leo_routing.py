import copy
import random
from simulator.log import logger
from entities.packet import DataPacket, AckPacket
from utils import config
from utils.util_function import euclidean_distance_3d
from phy.large_scale_fading import is_link_eligible


class LeoRouting:
    """
    Simple LEO baseline forwarding:
    - candidate next hops are current link-eligible neighbors
    - choose the neighbor that minimizes distance to destination
    - no hello/expiry control-plane logic
    """

    def __init__(self, simulator, my_drone):
        self.simulator = simulator
        self.my_drone = my_drone
        self.check_interval = 0.2 * 1e6
        self.rng_routing = random.Random(self.my_drone.identifier + self.simulator.seed + 111)
        self.simulator.env.process(self.check_waiting_list())

    def next_hop_selection(self, packet):
        has_route = True
        enquire = False

        dst_drone = packet.dst_drone
        best_next_hop_id = self._best_next_hop(dst_drone)
        if best_next_hop_id == self.my_drone.identifier:
            has_route = False
        else:
            packet.next_hop_id = best_next_hop_id

        return has_route, packet, enquire

    def _best_next_hop(self, dst_drone):
        my_dist_to_dst = euclidean_distance_3d(self.my_drone.coords, dst_drone.coords)
        best_dist = my_dist_to_dst
        best_ids = [self.my_drone.identifier]

        for candidate in self.simulator.get_routing_candidates(self.my_drone, dst_drone):
            if not is_link_eligible(candidate, self.my_drone):
                continue

            candidate_dist_to_dst = euclidean_distance_3d(candidate.coords, dst_drone.coords)
            if candidate_dist_to_dst < best_dist:
                best_dist = candidate_dist_to_dst
                best_ids = [candidate.identifier]
            elif abs(candidate_dist_to_dst - best_dist) <= config.ROUTING_TIE_EPSILON:
                best_ids.append(candidate.identifier)

        if len(best_ids) == 1 or not (config.ENABLE_RANDOMNESS and config.ROUTING_RANDOM_TIEBREAK):
            return best_ids[0]

        return self.rng_routing.choice(best_ids)

    def packet_reception(self, packet, src_drone_id):
        if isinstance(packet, DataPacket):
            packet_copy = copy.copy(packet)

            if packet_copy.dst_drone.identifier == self.my_drone.identifier:
                if packet_copy.packet_id not in self.simulator.metrics.datapacket_arrived:
                    self.simulator.metrics.calculate_metrics(packet_copy)
                    logger.info('At time: %s (us) ---- Data packet: %s is received by destination Node: %s',
                                self.simulator.env.now, packet_copy.packet_id, self.my_drone.identifier)

                config.GL_ID_ACK_PACKET += 1
                src_drone = self.simulator.get_node(src_drone_id)
                ack_packet = AckPacket(src_drone=self.my_drone,
                                       dst_drone=src_drone,
                                       ack_packet_id=config.GL_ID_ACK_PACKET,
                                       ack_packet_length=config.ACK_PACKET_LENGTH,
                                       ack_packet=packet_copy,
                                       simulator=self.simulator,
                                       channel_id=packet_copy.channel_id)

                yield self.simulator.env.timeout(config.SIFS_DURATION)

                if not self.my_drone.sleep:
                    ack_packet.increase_ttl()
                    self.my_drone.mac_protocol.phy.unicast(ack_packet, src_drone_id)
                    yield self.simulator.env.timeout(ack_packet.packet_length / config.BIT_RATE * 1e6)
            else:
                if not self.my_drone.can_forward:
                    return

                if self.my_drone.transmitting_queue.qsize() < self.my_drone.max_queue_size:
                    self.my_drone.transmitting_queue.put(packet_copy)

                    config.GL_ID_ACK_PACKET += 1
                    src_drone = self.simulator.get_node(src_drone_id)
                    ack_packet = AckPacket(src_drone=self.my_drone,
                                           dst_drone=src_drone,
                                           ack_packet_id=config.GL_ID_ACK_PACKET,
                                           ack_packet_length=config.ACK_PACKET_LENGTH,
                                           ack_packet=packet_copy,
                                           simulator=self.simulator,
                                           channel_id=packet_copy.channel_id)

                    yield self.simulator.env.timeout(config.SIFS_DURATION)

                    if not self.my_drone.sleep:
                        ack_packet.increase_ttl()
                        self.my_drone.mac_protocol.phy.unicast(ack_packet, src_drone_id)
                        yield self.simulator.env.timeout(ack_packet.packet_length / config.BIT_RATE * 1e6)

        elif isinstance(packet, AckPacket):
            data_packet_acked = packet.ack_packet
            self.simulator.metrics.mac_delay.append((self.simulator.env.now - data_packet_acked.first_attempt_time) / 1e3)
            self.my_drone.remove_from_queue(data_packet_acked)

            key2 = ''.join(['wait_ack', str(self.my_drone.identifier), '_', str(data_packet_acked.packet_id)])
            if key2 in self.my_drone.mac_protocol.wait_ack_process_finish:
                if self.my_drone.mac_protocol.wait_ack_process_finish[key2] == 0:
                    if not self.my_drone.mac_protocol.wait_ack_process_dict[key2].triggered:
                        self.my_drone.mac_protocol.wait_ack_process_finish[key2] = 1
                        self.my_drone.mac_protocol.wait_ack_process_dict[key2].interrupt()

    def check_waiting_list(self):
        while True:
            if not self.my_drone.sleep:
                yield self.simulator.env.timeout(self.check_interval)
                for waiting_pkd in list(self.my_drone.waiting_list):
                    if self.simulator.env.now > waiting_pkd.creation_time + waiting_pkd.deadline:
                        self.my_drone.waiting_list.remove(waiting_pkd)
                    else:
                        has_route, _, _ = self.next_hop_selection(waiting_pkd)
                        if has_route:
                            self.my_drone.transmitting_queue.put(waiting_pkd)
                            self.my_drone.waiting_list.remove(waiting_pkd)
            else:
                break

    def penalize(self, packet):
        pass
