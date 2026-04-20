import logging
import copy
import random
from collections import defaultdict

from utils import config


BASELINE_CHANNEL_IDS = (1, 6, 11)


class Channel:
    """
    Wireless channel used by SatNetSim participant inboxes.

    Format of pipes:
    {node 0: [ [message 1], [message 2], ...],
     node 1: [ [message 1], [message 3], ...],
     ...
     node N: [ [message m], [message n], ...]}

    Attributes:
        env: simulation environment created by simpy
        pipes: inbox storage for all active participants, format is shown above
    """

    def __init__(self, env):
        self.env = env
        self.pipes = defaultdict(list)

    def broadcast_put(self, value):
        """
        Broadcast support
        :param value: packet that needs to broadcast
        :return: none
        """

        if not self.pipes:
            logging.error('No inboxes available!')

        # the sender "puts" packets to all inboxes in pipes separately
        for key in self.pipes.keys():
            value_copy = copy.copy(value)  # must be a copy of "value"
            self.pipes[key].append(value_copy)

    def unicast_put(self, value, dst_id):
        """
        Unicast support
        :param value: packet that needs to unicast
        :param dst_id: next hop id for transmitting this packet
        :return: none
        """

        if dst_id not in self.pipes.keys():
            logging.error('There is no inbox for dst_id')

        self.pipes[dst_id].append(value)

    def multicast_put(self, value, dst_id_list):
        """
        Multicast support
        :param value: packet that needs to multicast
        :param dst_id_list: next hop list
        :return: none
        """

        for dst_id in dst_id_list:
            if dst_id not in self.pipes.keys():
                logging.error('There is no inbox for dst_id')
            else:
                value_copy = copy.copy(value)  # must be a copy of "value"
                self.pipes[dst_id].append(value_copy)

    def create_inbox_for_receiver(self, identifier):
        # each receiver needs a list as its inbox
        pipe = []
        self.pipes[identifier] = pipe
        return pipe


def select_baseline_channel(rng=None):
    """
    Select a baseline channel for the active SatNetSim data plane.

    Deterministic runs always use the first non-overlapping channel. Randomized
    runs sample from the small baseline channel set used by the current
    simulator.
    """

    if not config.ENABLE_RANDOMNESS:
        return BASELINE_CHANNEL_IDS[0]

    generator = rng if rng is not None else random
    return generator.choice(BASELINE_CHANNEL_IDS)


def channels_overlap(channel_a, channel_b):
    """
    Return whether two baseline channels are close enough to interfere.
    """

    return abs(channel_a - channel_b) < 5
