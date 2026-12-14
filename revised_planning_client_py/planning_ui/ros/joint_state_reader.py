"""The latest joint states, read when asked for.

A UR publishes 500 messages a second. A spun subscription makes rclpy rebuild its wait set for
every one, which kept the executor thread about 80 % busy and delayed service replies. This
subscription belongs to a node of its own that is never spun: ``take`` empties its queue.
"""

from typing import Dict, List

import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

# Deep enough that every publisher is in it when a robot's joints come from several: 0.2 s of a UR's
# 500 messages a second, read at least every 0.1 s.
DEPTH = 100


class JointStateReader:
    def __init__(self, node_name: str, topic: str = '/joint_states'):
        # Without the global arguments: the launch file's node name must not apply to this node.
        self._node = rclpy.create_node(f'{node_name}_joint_states', use_global_arguments=False,
                                       start_parameter_services=False)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._subscription = self._node.create_subscription(JointState, topic, lambda _message: None, qos)

    def take_messages(self) -> List[JointState]:
        """The messages queued since the last call, oldest first (at most ``DEPTH``)."""
        messages = []
        handle = self._subscription.handle
        with handle:  # its __enter__ returns nothing
            for _ in range(DEPTH):
                taken = handle.take_message(JointState, False)
                if taken is None:
                    break
                messages.append(taken[0])
        return messages

    def take(self) -> Dict[str, float]:
        """Joint -> position from the messages queued since the last call; {} if none."""
        values: Dict[str, float] = {}
        for message in self.take_messages():
            values.update(zip(message.name, message.position))
        return values
