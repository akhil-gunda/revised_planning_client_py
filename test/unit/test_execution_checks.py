import math

import pytest

from revised_planning_client_py import execution_checks as checks
from revised_planning_client_py.execution_checks import Controller

JOINTS = ('a', 'b')
JTC = 'joint_trajectory_controller/JointTrajectoryController'
SCALED = 'ur_controllers/ScaledJointTrajectoryController'


def _controller(name, kind=JTC, state='active', joints=JOINTS):
    interfaces = tuple(f'{j}/position' for j in joints)
    return Controller(name, kind, state, interfaces if state == 'active' else (), interfaces)


def test_the_active_controller_is_chosen_not_an_inactive_one():
    chosen, why = checks.select_controller(
        [_controller('idle', state='inactive'), _controller('scaled', SCALED),
         Controller('broadcaster', 'x/Broadcaster', 'active', ())], JOINTS)

    assert (chosen.name, why) == ('scaled', '')


@pytest.mark.parametrize('controllers, reason', [
    ([_controller('idle', state='inactive')], 'no active trajectory controller commands these joints (idle'),
    ([_controller('pass', 'ur_controllers/PassthroughTrajectoryController')], 'is not supported'),
    ([_controller('one'), _controller('two')], 'several active controllers'),
    ([_controller('wide', joints=('a', 'b', 'c'))], 'commands other joints'),
    ([_controller('half', joints=('a',))], 'commands other joints'),
    ([], 'no active trajectory controller'),
])
def test_no_controller_is_chosen_when_unclear_and_the_reason_is_given(controllers, reason):
    chosen, why = checks.select_controller(controllers, JOINTS)

    assert chosen is None
    assert reason in why


def test_only_a_robot_driven_by_mock_hardware_counts_as_mock():
    assert checks.is_mock(['mock_components/GenericSystem'])
    assert not checks.is_mock([])
    assert not checks.is_mock(['mock_components/GenericSystem', 'ur_robot_driver/URPositionHardwareInterface'])
    assert checks.hardware_plugins(
        [('arm/Plugin', ['a/position']), ('gripper/Plugin', ['g/position'])], JOINTS) == ['arm/Plugin']


@pytest.mark.parametrize('status, reason', [
    ((None, 7, 1), 'robot_program_running has not been received'),
    ((True, None, 1), 'robot_mode has not been received'),
    ((True, 7, None), 'safety_mode has not been received'),
    ((False, 7, 1), 'External Control program is not running'),
    ((True, 5, 1), 'robot mode is IDLE'),
    ((True, 7, 3), 'safety mode is PROTECTIVE_STOP'),
])
def test_a_real_ur_needs_every_status(status, reason):
    assert reason in checks.ur_problem(*status)


def test_a_running_ur_in_normal_or_reduced_mode_may_move():
    assert checks.ur_problem(True, 7, 1) is None
    assert checks.ur_problem(True, 7, 2) is None


def _monitor(positions_at, velocity=0.0):
    monitor = checks.JointMonitor(window=0.25)
    for step in range(30):
        now = step * 0.02
        monitor.add(now, ['a'], [positions_at(now)], [velocity])
    return monitor, now


def test_a_standing_robot_is_still_and_fresh():
    monitor, now = _monitor(lambda t: 1.0)

    assert monitor.still(['a'], 0.01) is None
    assert monitor.fresh(now + 0.1, ['a'], 0.5) is None
    assert 'old' in monitor.fresh(now + 1.0, ['a'], 0.5)
    assert 'no joint state' in monitor.fresh(now, ['b'], 0.5)


def test_motion_is_seen_in_positions_even_when_the_velocity_says_zero():
    monitor, _ = _monitor(lambda t: 0.1 * t, velocity=0.0)

    assert 'moving' in monitor.still(['a'], 0.01)


def test_too_little_history_is_not_taken_as_still():
    monitor = checks.JointMonitor(window=0.25)
    monitor.add(0.0, ['a'], [1.0])

    assert 'not enough' in monitor.still(['a'], 0.01)


def test_start_distance_names_the_worst_joint_and_refuses_nan():
    distance, joint = checks.start_distance([0.0, 1.0], JOINTS, {'a': 0.001, 'b': 1.02})

    assert (round(distance, 3), joint) == (0.02, 'b')
    assert checks.start_distance([0.0, 1.0], JOINTS, {'a': math.nan, 'b': 1.0})[0] is None


def test_a_moved_gripper_is_seen():
    planned = {'a': 0.0, 'grip': 0.01, 'unpublished': 3.0}

    assert checks.moved_other_joints(planned, JOINTS, {'a': 9.0, 'grip': 0.0105}, 0.01, ('grip',)) is None
    assert "'grip'" in checks.moved_other_joints(planned, JOINTS, {'grip': 0.015}, 0.01, ('grip',))
    assert checks.moved_other_joints(planned, JOINTS, {'grip': math.nan}, 0.01) is not None


@pytest.mark.parametrize('positions, velocities, reason', [
    ([[0.0, 0.0], [1.0, math.nan]], [[0.0, 0.0], [0.0, 0.0]], 'not a number'),
    ([[0.0, 0.0], [1.0, 1.0]], [[], []], 'has 0 velocity values'),
    ([[0.0, 0.0], [1.0, 1.0]], [[0.5, 0.0], [0.0, 0.0]], 'does not start at rest'),
])
def test_incomplete_or_moving_starts_are_refused(positions, velocities, reason):
    assert reason in checks.check_motion(positions, velocities, 2, 0.01)


def test_after_a_gap_the_robot_has_to_be_seen_standing_again():
    monitor, now = _monitor(lambda t: 0.0)
    # A long gap, then two samples of a move: the old samples must not make it look slow.
    monitor.add(10.0, ['a'], [0.0])
    monitor.add(10.02, ['a'], [0.05])

    assert 'not enough' in monitor.still(['a'], 0.01)


def test_a_value_that_is_not_a_number_restarts_the_history():
    monitor, now = _monitor(lambda t: 0.0)
    monitor.add(now + 0.02, ['a'], [math.nan])

    assert monitor.still(['a'], 0.01) is not None
