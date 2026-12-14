"""Publishes a trajectory_msgs/JointTrajectory on a topic the user chooses.

The publisher is made when the topic is set, not when sending, so that DDS has found the
subscribers by then. It is volatile: a receiver that starts later does not get an old
trajectory. All ROS calls run on the executor thread (``run``); the UI reads ``state``.
"""

from dataclasses import dataclass
from typing import Callable, Iterable, Sequence

from builtin_interfaces.msg import Duration as DurationMsg
from rclpy.duration import Duration
from rclpy.exceptions import InvalidTopicNameException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.validate_full_topic_name import validate_full_topic_name
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MESSAGE_TYPE = 'trajectory_msgs/msg/JointTrajectory'
STATE_PERIOD = 0.3  # s between looks at the subscribers of the topic
ACK_TIMEOUT = 0.5   # s to wait for the subscribers to acknowledge a sent trajectory


def trajectory_message(joint_names: Sequence[str], positions: Sequence[Sequence[float]],
                       velocities: Sequence[Sequence[float]], times: Sequence[float],
                       accelerations: Sequence[Sequence[float]] = ()) -> JointTrajectory:
    message = JointTrajectory(joint_names=list(joint_names))
    for position, velocity, seconds in zip(positions, velocities, times):
        nanoseconds = int(round(seconds * 1e9))
        message.points.append(JointTrajectoryPoint(
            positions=[float(v) for v in position], velocities=[float(v) for v in velocity],
            time_from_start=DurationMsg(sec=nanoseconds // 10 ** 9, nanosec=nanoseconds % 10 ** 9)))
    for point, acceleration in zip(message.points, accelerations):
        point.accelerations = [float(v) for v in acceleration]
    return message


@dataclass(frozen=True)
class TopicState:
    topic: str = ''       # the full name; '' when none is set
    problem: str = 'no topic is chosen'  # why nothing can be sent to it, or ''
    subscribers: int = 0  # matched ones: same type, compatible QoS


def full_name(text: str) -> str:
    """What the user typed as a topic name from the root; '' stays ''."""
    name = text.strip()
    return name if not name or name.startswith('/') else '/' + name


def name_problem(topic: str, reserved: Iterable[str] = ()) -> str:
    if not topic:
        return 'no topic is chosen'
    try:
        validate_full_topic_name(topic)
    except InvalidTopicNameException as error:
        return f"'{topic}' is not a topic name: {str(error).splitlines()[0]}"
    if topic in {full_name(name) for name in reserved}:
        return f"'{topic}' is used by this UI for another message"
    return ''


class TrajectorySender:
    def __init__(self, node, run=None, reserved: Iterable[str] = ()):
        self._node = node
        self._run = run or (lambda function: function())
        self._reserved = tuple(reserved)
        self._publisher = None
        self._topic = ''
        self.requested = ''  # the topic last asked for; ``state`` follows
        self.state = TopicState()
        self.topics: tuple = ()  # every topic of the graph; those of the message type first
        node.create_timer(STATE_PERIOD, self._look)

    def set_topic(self, text: str) -> None:
        topic = full_name(text)
        if topic == self.requested:
            return
        self.requested = topic
        self._run(lambda: self._apply(topic))

    def _apply(self, topic: str) -> None:
        if self._publisher is not None:
            self._node.destroy_publisher(self._publisher)
            self._publisher = None
        self._topic = topic
        problem = name_problem(topic, self._reserved)
        if not problem:
            problem = self._type_problem(topic)  # before there is a publisher of our own
        if not problem:
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            try:
                self._publisher = self._node.create_publisher(JointTrajectory, topic, qos)
            except Exception as error:  # noqa: BLE001  say why, keep the node spinning
                problem = f"no publisher on '{topic}': {error}"
        self.state = TopicState(topic, problem, self._subscribers() if not problem else 0)

    def _type_problem(self, topic: str) -> str:
        others = sorted({kind for name, kinds in self._node.get_topic_names_and_types() if name == topic
                         for kind in kinds if kind != MESSAGE_TYPE})
        return f"'{topic}' already has the type {', '.join(others)}" if others else ''

    def _subscribers(self) -> int:
        return self._publisher.get_subscription_count()

    def _look(self) -> None:
        found = self._node.get_topic_names_and_types()
        self.topics = tuple(name for _, name in sorted((MESSAGE_TYPE not in kinds, name) for name, kinds in found))
        topic = self._topic
        problem = name_problem(topic, self._reserved) or self._type_problem(topic)
        if self._publisher is None:
            if not problem:
                self._apply(topic)  # what stood in the way is gone: try again
            return
        self.state = TopicState(topic, problem, 0 if problem else self._subscribers())

    def send(self, topic: str, message: JointTrajectory, done: Callable[[str, str], None]) -> None:
        """Publish ``message`` once on ``topic``. ``done(outcome, text)``: 'sent', 'unconfirmed'
        (published, but not acknowledged by all) or 'refused' (nothing was published)."""
        self._run(lambda: self._send(topic, message, done))

    def _send(self, topic: str, message: JointTrajectory, done) -> None:
        if topic != self._topic or self._publisher is None:
            done('refused', self.state.problem or 'the chosen topic changed: nothing was published')
            return
        self._look()
        if self.state.problem:
            done('refused', self.state.problem)
            return
        count = self.state.subscribers
        if not count:
            done('refused', f"no subscriber on '{topic}'")
            return
        try:
            self._publisher.publish(message)
        except Exception as error:  # noqa: BLE001
            done('refused', f'publishing failed: {error}')
            return
        try:
            acknowledged = self._publisher.wait_for_all_acked(Duration(seconds=ACK_TIMEOUT))
        except Exception:  # noqa: BLE001  it is published; only the answer is missing
            acknowledged = False
        receivers = f'{count} subscriber{"s" if count != 1 else ""}'
        if acknowledged:
            done('sent', f"delivered to {receivers} on '{topic}'")
        else:
            done('unconfirmed', f"published on '{topic}' ({receivers}), but delivery is not confirmed: "
                                'check the receiver before sending again')
