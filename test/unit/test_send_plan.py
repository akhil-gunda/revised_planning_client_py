"""Sending a reviewed plan to a topic: the rules, the message and the publisher."""
import math
import time
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from revised_planning_client_py.planning_ui import sending
from revised_planning_client_py.planning_ui.ros.trajectory_sender import (
    TrajectorySender, full_name, name_problem, trajectory_message)
from revised_planning_client_py.planning_web.send_panel import NO_TOPIC, topic_options


def record(current=True, scene='scene', playable=True, initial=()):
    result = SimpleNamespace(joint_names=('a', 'b'), points=[(0.0, 0.0), (1.0, 1.0)], initial_state=initial)
    return SimpleNamespace(playable=playable, current=current,
                           view=SimpleNamespace(result=result, scene=scene, limits={}))


@pytest.mark.parametrize('plan, stamp, expected', [
    (None, 'scene', 'no plan'),
    (record(playable=False), 'scene', 'no plan'),
    (record(scene=None), 'scene', 'not known'),
    (record(), None, 'cannot be read'),
    (record(), 'other', 'plan again'),
])
def test_a_plan_that_may_not_be_sent(plan, stamp, expected):
    assert expected in sending.blocker(plan, stamp)


def test_a_plan_of_the_scene_now_may_be_sent():
    assert sending.blocker(record(), 'scene') == ''


def test_no_warning_with_the_arm_at_the_start():
    assert sending.warnings(record(), {'a': 0.0, 'b': 0.0}) == []


@pytest.mark.parametrize('plan, joints, ages, expected', [
    (record(current=False), {'a': 0.0, 'b': 0.0}, {}, 'changed since this plan'),
    (record(), {'a': 0.0, 'b': math.radians(2)}, {}, 'not where this plan starts'),
    (record(), {'a': 0.0}, {}, "no value for 'b'"),
    (record(), {'a': 0.0, 'b': 0.0}, {'b': 5.0}, "no joint state for 'b'"),
    (record(initial=(('gripper', 0.0),)), {'a': 0.0, 'b': 0.0, 'gripper': 0.5}, {}, "'gripper'"),
])
def test_what_is_warned_about(plan, joints, ages, expected):
    assert any(expected in warning for warning in sending.warnings(plan, joints, ages))


def test_the_message_carries_the_plan():
    message = trajectory_message(['a'], [(0.0,), (1.0,)], [(0.0,), (0.5,)], [0.0, 1.25], [(0.1,), (0.2,)])

    assert list(message.joint_names) == ['a']
    assert [list(p.positions) for p in message.points] == [[0.0], [1.0]]
    assert [list(p.velocities) for p in message.points] == [[0.0], [0.5]]
    assert [list(p.accelerations) for p in message.points] == [[0.1], [0.2]]
    assert (message.points[1].time_from_start.sec, message.points[1].time_from_start.nanosec) == (1, 250000000)
    assert list(message.points[0].effort) == []
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (0, 0)


def test_the_message_without_accelerations():
    message = trajectory_message(['a'], [(0.0,)], [(0.0,)], [0.0])

    assert list(message.points[0].accelerations) == []


def test_topic_names():
    assert full_name(' robot/trajectory ') == '/robot/trajectory'
    assert full_name('  ') == ''
    assert name_problem('/robot/trajectory') == ''
    assert 'not a topic name' in name_problem('/robot//x')
    assert 'not a topic name' in name_problem('/with space')
    assert 'used by this UI' in name_problem('/workbench', reserved=['workbench'])


def test_the_chosen_topic_stays_in_the_list():
    assert topic_options(['/a', '/b'], '/b') == (NO_TOPIC, '/a', '/b')
    assert topic_options(['/a'], '/gone') == (NO_TOPIC, '/gone', '/a')
    assert topic_options([], NO_TOPIC) == (NO_TOPIC,)


@pytest.fixture
def graph():
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('send_test', context=context)
    other = rclpy.create_node('send_test_receiver', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(other)

    def spin_until(condition, timeout=10.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        assert condition()

    yield node, other, spin_until
    executor.shutdown()
    node.destroy_node()
    other.destroy_node()
    rclpy.shutdown(context=context)


def send(sender, topic, message=None):
    outcomes = []
    sender.send(topic, message or JointTrajectory(joint_names=['a']), lambda *o: outcomes.append(o))
    return outcomes[0]


def test_sends_once_to_the_named_topic(graph):
    node, other, spin_until = graph
    received = []
    other.create_subscription(JointTrajectory, '/send_test/first', received.append, 1)
    sender = TrajectorySender(node)
    sender.set_topic('send_test/first')
    spin_until(lambda: sender.state.subscribers == 1)

    outcome, text = send(sender, '/send_test/first')

    assert outcome == 'sent', text
    spin_until(lambda: received)
    assert list(received[0].joint_names) == ['a']


def test_a_later_subscriber_gets_no_old_trajectory(graph):
    node, other, spin_until = graph
    first, late = [], []
    other.create_subscription(JointTrajectory, '/send_test/late', first.append, 1)
    sender = TrajectorySender(node)
    sender.set_topic('/send_test/late')
    spin_until(lambda: sender.state.subscribers == 1)
    send(sender, '/send_test/late')

    other.create_subscription(JointTrajectory, '/send_test/late', late.append, 1)
    spin_until(lambda: sender.state.subscribers == 2)

    spin_until(lambda: first)
    assert late == []


def test_nothing_is_sent_without_a_subscriber(graph):
    node, _, _ = graph
    sender = TrajectorySender(node)
    sender.set_topic('/send_test/nobody')

    assert send(sender, '/send_test/nobody') == ('refused', "no subscriber on '/send_test/nobody'")


def test_a_subscriber_that_wants_old_messages_does_not_match(graph):
    node, other, spin_until = graph
    other.create_subscription(JointTrajectory, '/send_test/latched', lambda _m: None,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    sender = TrajectorySender(node)
    sender.set_topic('/send_test/latched')
    spin_until(lambda: node.count_subscribers('/send_test/latched') == 1)

    assert send(sender, '/send_test/latched')[0] == 'refused'


def test_nothing_is_sent_to_the_topic_that_was_replaced(graph):
    node, _, _ = graph
    sender = TrajectorySender(node)
    sender.set_topic('/send_test/old')
    sender.set_topic('/send_test/new')

    assert send(sender, '/send_test/old')[0] == 'refused'
    assert sender.state.topic == '/send_test/new'


def test_a_topic_of_another_type_is_refused_until_it_is_free(graph):
    node, other, spin_until = graph
    publisher = other.create_publisher(String, '/send_test/typed', 1)
    spin_until(lambda: node.count_publishers('/send_test/typed') == 1)
    sender = TrajectorySender(node)
    sender.set_topic('/send_test/typed')
    assert 'already has the type' in sender.state.problem

    other.destroy_publisher(publisher)

    spin_until(lambda: sender.state.problem == '')


def test_all_topics_are_listed_with_trajectory_topics_first(graph):
    node, other, spin_until = graph
    other.create_publisher(String, '/send_test/a_text', 1)
    other.create_subscription(JointTrajectory, '/send_test/z_trajectory', lambda _m: None, 1)
    sender = TrajectorySender(node)

    spin_until(lambda: {'/send_test/a_text', '/send_test/z_trajectory'} <= set(sender.topics))

    assert sender.topics.index('/send_test/z_trajectory') < sender.topics.index('/send_test/a_text')


def test_start_distance_names_the_worst_joint_and_refuses_nan():
    distance, joint = sending.start_distance([0.0, 1.0], ('a', 'b'), {'a': 0.001, 'b': 1.02})

    assert (round(distance, 3), joint) == (0.02, 'b')
    assert sending.start_distance([0.0, 1.0], ('a', 'b'), {'a': math.nan, 'b': 1.0})[0] is None


def test_a_moved_gripper_is_seen():
    planned = {'a': 0.0, 'grip': 0.01, 'unpublished': 3.0}

    assert sending.moved_other_joints(planned, ('a', 'b'), {'a': 9.0, 'grip': 0.0105}, 0.01, ('grip',)) is None
    assert "'grip'" in sending.moved_other_joints(planned, ('a', 'b'), {'grip': 0.015}, 0.01, ('grip',))
    assert sending.moved_other_joints(planned, ('a', 'b'), {'grip': math.nan}, 0.01) is not None
