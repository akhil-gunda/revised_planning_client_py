from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import pytest
from rclpy.impl.rcutils_logger import RcutilsLogger

from revised_planning_client_py.planning_ui.ros.executor_client import outcome_of
from revised_planning_client_py.trajectory_executor import (
    CANCELED, FAILED, SUCCEEDED, TrajectoryExecutor, classify)

OK = FollowJointTrajectory.Result.SUCCESSFUL


def test_succeeded_goal_is_reported_as_executed():
    assert classify(GoalStatus.STATUS_SUCCEEDED, OK, '') == (SUCCEEDED, 'trajectory executed')


def test_cancelled_goal_is_not_reported_as_executed():
    # The controller leaves error_code at 0 (SUCCESSFUL) when a goal is cancelled.
    outcome, message = classify(GoalStatus.STATUS_CANCELED, OK, '')

    assert outcome == CANCELED
    assert 'cancelled' in message


@pytest.mark.parametrize(
    'status, error_code',
    [
        (GoalStatus.STATUS_ABORTED, OK),
        (GoalStatus.STATUS_ABORTED, FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED),
        (GoalStatus.STATUS_SUCCEEDED, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED),
    ],
)
def test_failed_goal_is_reported_as_failed(status, error_code):
    outcome, message = classify(status, error_code, 'why')

    assert outcome == FAILED
    assert f'error_code {error_code}: why' in message


def test_ending_motions_with_every_outcome_in_turn_does_not_raise():
    # A real rclpy logger: it refuses two severities from one line, which once ended the node.
    done = []
    logger = RcutilsLogger(name='executor_test')
    node = SimpleNamespace(get_logger=lambda: logger, _publish_status=lambda: None)
    node._log_outcome = lambda *a: TrajectoryExecutor._log_outcome(node, *a)
    for outcome in (SUCCEEDED, CANCELED, FAILED, SUCCEEDED):
        motion = SimpleNamespace(reported=False, on_done=lambda *result: done.append(result[0]))
        TrajectoryExecutor._finish(node, motion, outcome, 0, 'why')

    assert done == [SUCCEEDED, CANCELED, FAILED, SUCCEEDED]
    assert node._motion is None


@pytest.mark.parametrize('status, error, expected', [
    (GoalStatus.STATUS_ABORTED, 'refused: no', ('refused', 'no')),
    (GoalStatus.STATUS_ABORTED, 'unknown: lost it', ('unknown', 'lost it')),
    (GoalStatus.STATUS_ABORTED, 'tolerance violated', ('failed', 'tolerance violated')),
    (GoalStatus.STATUS_CANCELED, 'cancelled', ('canceled', 'cancelled')),
    (GoalStatus.STATUS_SUCCEEDED, '', ('succeeded', 'succeeded')),
])
def test_the_ui_tells_a_refusal_from_a_failure_and_an_unknown_state(status, error, expected):
    assert outcome_of(status, error) == expected


def test_a_lost_motion_stays_claimed_and_the_client_is_told_once():
    done = []
    logger = RcutilsLogger(name='executor_lost_test')
    node = SimpleNamespace(get_logger=lambda: logger, _publish_status=lambda: None,
                           _send_cancel=lambda motion: None, _last_result='')
    node._log_outcome = lambda *a: TrajectoryExecutor._log_outcome(node, *a)
    motion = SimpleNamespace(lost='', lost_at=0.0, reported=False,
                             on_done=lambda *result: done.append(result))
    node._motion = motion

    TrajectoryExecutor._lose(node, motion, 'lost the controller')
    TrajectoryExecutor._lose(node, motion, 'lost it again')

    assert node._motion is motion  # no other motion can start
    assert len(done) == 1 and done[0][2].startswith('unknown: lost the controller')
    TrajectoryExecutor._finish(node, motion, CANCELED, 0, 'cancelled')  # the controller answers later
    assert node._motion is None and len(done) == 1
