import simpy
import numpy as np
import random
import math
import queue
from simulator.log import logger
from entities.packet import DataPacket
from routing.leo.leo_routing import LeoRouting
from mac.leo_slotted_mac import LeoSlottedMac
from mobility.leo_circular_3d import LeoCircular3D
from mobility.static_3d import Static3D
from utils import config
from utils.util_function import has_intersection
from phy.channel import select_baseline_channel
from phy.large_scale_fading import sinr_calculator, link_snr_threshold


class Drone:
    """
    Compatibility base class for active SatNetSim nodes.

    `Drone` is a retained internal name, but this class now underpins both
    `SatelliteNode` and `GroundStation`. It owns the shared queueing,
    packet-generation, MAC, PHY, and receive-side behavior used by the current
    satellite-focused runtime.
    """

    def __init__(self,
                 env,
                 node_id,
                 coords,
                 speed,
                 inbox,
                 simulator,
                 node_type='satellite',
                 display_identifier=None,
                 can_generate_data=True,
                 accepts_data_packets=True,
                 can_forward=True,
                 mobility_model_cls=None):
        self.simulator = simulator
        self.env = env
        self.identifier = node_id
        self.display_identifier = display_identifier if display_identifier is not None else node_id
        self.node_type = node_type
        self.can_generate_data = can_generate_data
        self.accepts_data_packets = accepts_data_packets
        self.can_forward = can_forward
        self.coords = coords
        self.start_coords = coords

        self.rng_drone = random.Random(self.identifier + self.simulator.seed)
        self.deterministic_packet_counter = 0

        self.direction = self.rng_drone.uniform(0, 2 * np.pi)
        self.pitch = self.rng_drone.uniform(-0.05, 0.05)
        self.speed = speed  # constant speed throughout the simulation
        self.velocity = [self.speed * math.cos(self.direction) * math.cos(self.pitch),
                         self.speed * math.sin(self.direction) * math.cos(self.pitch),
                         self.speed * math.sin(self.pitch)]

        self.direction_mean = self.direction
        self.pitch_mean = self.pitch
        self.velocity_mean = self.speed

        self.inbox = inbox

        self.buffer = simpy.Resource(env, capacity=1)
        self.max_queue_size = config.MAX_QUEUE_SIZE
        self.transmitting_queue = queue.Queue()  # queue in the real sense
        self.waiting_list = []

        self.mac_protocol = LeoSlottedMac(self)
        self.mac_process_dict = dict()
        self.mac_process_finish = dict()
        self.mac_process_count = 0
        self.enable_blocking = 1  # enable "stop-and-wait" protocol

        self.routing_protocol = LeoRouting(self.simulator, self)

        if mobility_model_cls is None:
            mobility_model_cls = LeoCircular3D if self.node_type == 'satellite' else Static3D
        self.mobility_model = mobility_model_cls(self)

        # The current SatNetSim baseline does not model node energy depletion.
        self.energy_model = None
        self.residual_energy = float('inf')
        self.sleep = False

        if self.can_generate_data:
            self.env.process(self.generate_data_packet())
        self.env.process(self.feed_packet())
        self.env.process(self.receive())

    def generate_data_packet(self, traffic_pattern=None):
        """
        Generate one data packet for this active node.

        Only after the current packet has been launched can the next packet be
        started. Newly generated packets are first placed into the transmit
        queue and are then picked up by `feed_packet()`.

        Parameters:
            traffic_pattern: characterize the time interval between generating data packets
        """

        while True:
            if not self.sleep:
                selected_traffic = traffic_pattern if traffic_pattern is not None else config.TRAFFIC_MODEL
                selected_traffic = str(selected_traffic).lower()

                if not config.ENABLE_RANDOMNESS or selected_traffic == 'deterministic':
                    yield self.env.timeout(config.TRAFFIC_DETERMINISTIC_INTERVAL)
                elif selected_traffic == 'uniform':
                    yield self.env.timeout(self.rng_drone.randint(int(config.TRAFFIC_UNIFORM_MIN),
                                                                  int(config.TRAFFIC_UNIFORM_MAX)))
                else:  # default Poisson
                    rate = config.TRAFFIC_POISSON_RATE
                    yield self.env.timeout(round(self.rng_drone.expovariate(rate) * 1e6))

                candidate_nodes = self.simulator.get_traffic_destination_candidates(self)
                if not candidate_nodes:
                    continue

                config.GL_ID_DATA_PACKET += 1  # data packet id

                if config.ENABLE_RANDOMNESS:
                    destination = self.rng_drone.choice(candidate_nodes)
                else:
                    dst_index = self.deterministic_packet_counter % len(candidate_nodes)
                    destination = candidate_nodes[dst_index]
                    self.deterministic_packet_counter += 1

                # data packet length
                if config.VARIABLE_PAYLOAD_LENGTH and config.ENABLE_RANDOMNESS:
                    fluctuation = self.rng_drone.randint(-config.MAXIMUM_PAYLOAD_VARIATION, config.MAXIMUM_PAYLOAD_VARIATION)
                    payload_length = config.AVERAGE_PAYLOAD_LENGTH + fluctuation
                else:
                    payload_length = config.AVERAGE_PAYLOAD_LENGTH  # in bit, 1024 bytes

                data_packet_length = (config.IP_HEADER_LENGTH + config.MAC_HEADER_LENGTH +
                                      config.PHY_HEADER_LENGTH + payload_length)

                # channel assignment
                channel_id = select_baseline_channel(self.rng_drone)

                pkd = DataPacket(self,
                                 dst_drone=destination,
                                 creation_time=self.env.now,
                                 data_packet_id=config.GL_ID_DATA_PACKET,
                                 data_packet_length=data_packet_length,
                                 simulator=self.simulator,
                                 channel_id=channel_id)
                pkd.transmission_mode = 0  # the default transmission mode of data packet is "unicast" (0)

                flow_key = f'{self.node_type}->{destination.node_type}'
                self.simulator.metrics.record_generated_data_packet(flow_key, data_packet_length)

                logger.info('At time: %s (us) ++++ Node: %s generates a data packet (id: %s, dst: %s)',
                            self.env.now, self.identifier, pkd.packet_id, destination.identifier)

                pkd.waiting_start_time = self.env.now

                if self.transmitting_queue.qsize() < self.max_queue_size:
                    self.transmitting_queue.put(pkd)
                else:
                    # the drone has no more room for new packets
                    pass
            else:  # cannot generate packets if "my_drone" is in sleep state
                break

    def blocking(self):
        """
        The process of waiting for an ACK will block subsequent incoming data packets to simulate the
        "head-of-line blocking problem"
        """

        if self.enable_blocking:
            if not self.mac_protocol.wait_ack_process_finish:
                flag = False  # there is currently no waiting process for ACK
            else:
                # get the latest process status
                final_indicator = list(self.mac_protocol.wait_ack_process_finish.items())[-1]

                if final_indicator[1] == 0:
                    flag = True  # indicates that the drone is still waiting
                else:
                    flag = False  # there is currently no waiting process for ACK
        else:
            flag = False

        return flag

    def feed_packet(self):
        """
        It should be noted that this function is designed for those packets which need to compete for wireless channel

        Firstly, all packets received or generated will be put into the "transmitting_queue", every very short
        time, the node will read the packet in the head of the "transmitting_queue". Then the node will check
        if the packet is expired (exceed its maximum lifetime in the network), check the type of packet:
        1) data packet: check if the data packet exceeds its maximum re-transmission attempts. If the above inspection
           passes, routing protocol is executed to determine the next hop node. If next hop is found, then this data
           packet is ready to transmit, otherwise, it will be put into the "waiting_queue".
        2) control packet: no need to determine next hop, so it will directly start waiting for buffer
        """

        while True:
            if not self.sleep:  # if drone still has enough energy to relay packets
                yield self.env.timeout(config.PACKET_FEED_INTERVAL)  # for speed up the simulation

                if not self.blocking():
                    if not self.transmitting_queue.empty():
                        packet = self.transmitting_queue.get()  # get the packet at the head of the queue

                        if self.env.now < packet.creation_time + packet.deadline:  # this packet has not expired
                            if isinstance(packet, DataPacket):
                                if packet.number_retransmission_attempt[self.identifier] < config.MAX_RETRANSMISSION_ATTEMPT:
                                    # it should be noted that "final_packet" may be the data packet itself or a control
                                    # packet, depending on whether the routing protocol can find an appropriate next hop
                                    has_route, final_packet, enquire = self.routing_protocol.next_hop_selection(packet)

                                    if has_route:
                                        logger.info('At time: %s (us) ---- Node: %s obtains next hop %s for data'
                                                    ' packet (id: %s)',
                                                    self.env.now, self.identifier, packet.next_hop_id, packet.packet_id)

                                        # in this case, the "final_packet" is actually the data packet
                                        yield self.env.process(self.packet_coming(final_packet))
                                    else:
                                        self.waiting_list.append(packet)
                                        self.remove_from_queue(packet)

                                        if enquire:
                                            # in this case, the "final_packet" is actually the control packet
                                            yield self.env.process(self.packet_coming(final_packet))

                            else:  # control packet but not ack
                                yield self.env.process(self.packet_coming(packet))
                        else:
                            pass  # means dropping this data packet for expiration
            else:  # this drone runs out of energy
                break  # it is important to break the while loop

    def packet_coming(self, pkd):
        """
        When the node has a packet ready to transmit, yield it.

        The requirement of "ready" is:
            1) this packet is a control packet, or
            2) the valid next hop of this data packet is obtained

        Parameter:
            pkd: packet that waits to enter the node buffer
        """

        if not self.sleep:
            arrival_time = self.env.now
            logger.info('At time: %s (us) ---- Packet: %s starts waiting for node %s buffer resource',
                        arrival_time, pkd.packet_id, self.identifier)

            with self.buffer.request() as request:
                yield request  # wait to enter to buffer

                logger.info('At time: %s (us) ---- Packet: %s has been added to the buffer of node %s, '
                            'waiting time is: %s',
                            self.env.now, pkd.packet_id, self.identifier, self.env.now - arrival_time)

                pkd.number_retransmission_attempt[self.identifier] += 1

                if pkd.number_retransmission_attempt[self.identifier] == 1:
                    pkd.time_transmitted_at_last_hop = self.env.now

                logger.info('At time: %s (us) ---- Re-transmission attempts of packet %s at node %s is: %s',
                            self.env.now, pkd.packet_id, self.identifier,
                            pkd.number_retransmission_attempt[self.identifier])

                # every time the drone initiates a data packet transmission, "mac_process_count" will be increased by 1
                self.mac_process_count += 1

                key=''.join(['mac_send', str(self.identifier), '_', str(pkd.packet_id)])

                mac_process = self.env.process(self.mac_protocol.mac_send(pkd))
                self.mac_process_dict[key] = mac_process
                self.mac_process_finish[key] = 0

                yield mac_process
        else:
            pass

    def remove_from_queue(self, data_pkd):
        """
        After receiving the ACK packet, remove the acknowledged data packet from the transmit queue.

        Parameter:
            data_pkd: the acked data packet
        """
        temp_queue = queue.Queue()

        while not self.transmitting_queue.empty():
            pkd_entry = self.transmitting_queue.get()
            if pkd_entry != data_pkd:
                temp_queue.put(pkd_entry)

        while not temp_queue.empty():
            self.transmitting_queue.put(temp_queue.get())

    def receive(self):
        """
        Core receiving function of the active node.
        1. the node checks its "inbox" to see if there is incoming packet every 5 units (in us) from the time it is
           instantiated to the end of the simulation
        2. update the "inbox" by deleting the inconsequential data packet
        3. then the node will detect if it receives a (or multiple) complete data packet(s)
        4. SINR calculation
        """

        while True:
            if not self.sleep:
                # delete packets that have been processed and do not interfere with
                # the transmission and reception of all current packets
                self.update_inbox()

                flag, all_drones_send_to_me, time_span, potential_packet = self.trigger()

                if flag:
                    # find the transmitters of all packets currently transmitted on the channel
                    transmitting_node_list = []
                    for node in self.simulator.active_nodes:
                        for item in node.inbox:
                            packet = item[0]
                            insertion_time = item[1]
                            transmitter = item[2]
                            channel_used = item[4]
                            transmitting_time = packet.packet_length / config.BIT_RATE * 1e6
                            interval = [insertion_time, insertion_time + transmitting_time]

                            for interval2 in time_span:
                                if has_intersection(interval, interval2):
                                    transmitting_node_list.append([transmitter, channel_used])

                    # remove duplicates
                    transmitting_node_list = [list(x) for x in {tuple(i) for i in transmitting_node_list}]

                    sinr_list = sinr_calculator(self, all_drones_send_to_me, transmitting_node_list)

                    # receive the packet of the transmitting node corresponding to the maximum SINR
                    max_sinr = max(sinr_list)
                    if max_sinr >= config.SNR_THRESHOLD:
                        which_one = sinr_list.index(max_sinr)
                        sender = all_drones_send_to_me[which_one][0]
                        sender_node = self.simulator.get_node(sender)
                        required_threshold = link_snr_threshold(self, sender_node)

                        if max_sinr < required_threshold:
                            continue

                        pkd = potential_packet[which_one]

                        if pkd.get_current_ttl() < self.simulator.max_ttl:
                            logger.info('At time: %s (us) ---- Packet %s from node %s is received by node %s, sinr is: %s',
                                        self.env.now, pkd.packet_id, sender, self.identifier, max_sinr)

                            if config.PHY_RANDOM_LOSS_ENABLE and config.ENABLE_RANDOMNESS:
                                if self.rng_drone.random() < config.PHY_RANDOM_LOSS_PROB:
                                    continue

                            yield self.env.process(self.routing_protocol.packet_reception(pkd, sender))
                        else:
                            logger.info('At time: %s (us) ---- Packet %s is dropped due to exceeding max TTL',
                                        self.env.now, pkd.packet_id)
                    else:  # sinr is lower than threshold
                        pass

                yield self.env.timeout(config.RECEIVE_CHECK_INTERVAL)
            else:
                break

    def update_inbox(self):
        """
        Clear the packets that have been processed.
                                           ↓ (current time step)
                              |==========|←- (current incoming packet p1)
                       |==========|←- (packet p2 that has been processed, but also can affect p1, so reserve it)
        |==========|←- (packet p3 that has been processed, no impact on p1, can be deleted)
        --------------------------------------------------------> time
        """

        if config.VARIABLE_PAYLOAD_LENGTH:
            max_transmission_time = ((config.AVERAGE_PAYLOAD_LENGTH + config.MAXIMUM_PAYLOAD_VARIATION)
                                     / config.BIT_RATE) * 1e6  # for a single data packet
        else:
            max_transmission_time = (config.AVERAGE_PAYLOAD_LENGTH / config.BIT_RATE) * 1e6  # for a single data packet

        for item in self.inbox:
            insertion_time = item[1]  # the moment that this packet begins to be sent to the channel
            received = item[3]  # used to indicate if this packet has been processed (1: processed, 0: unprocessed)
            if insertion_time + 2 * max_transmission_time < self.env.now:  # no impact on the current packet
                if received:
                    self.inbox.remove(item)

    def trigger(self):
        """
        Detect whether the node has received a complete data packet.

        Returns:
            flag: bool variable, "1" means a complete data packet has been received by this node and vice versa
            all_drones_send_to_me: a nested list, whose element is a list including sender id and the channel id
            time_span: a nested list, whose element is a list including the time when the packet is transmitted and the
                time when the packet reached
            potential_packet: a list, including all the instances of the received complete data packet
        """

        flag = 0  # used to indicate if I receive a complete packet
        all_drones_send_to_me = []
        time_span = []
        potential_packet = []

        for item in self.inbox:
            packet = item[0]  # not sure yet whether it has been completely transmitted
            insertion_time = item[1]  # transmission start time
            transmitter = item[2]
            processed = item[3]  # indicate if this packet has been processed
            channel_used = item[4]  # indicate the sub-channel that used to transmit this packet

            transmitting_time = packet.packet_length / config.BIT_RATE * 1e6  # expected transmission time

            if not processed:  # this packet has not been processed yet
                if self.env.now >= insertion_time + transmitting_time:  # it has been transmitted completely
                    flag = 1
                    all_drones_send_to_me.append([transmitter, channel_used])
                    time_span.append([insertion_time, insertion_time + transmitting_time])
                    potential_packet.append(packet)
                    item[3] = 1
                else:
                    pass
            else:
                pass

        return flag, all_drones_send_to_me, time_span, potential_packet
