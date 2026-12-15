"""The trajectory executor as the UI sees it: its status, and the action that runs a trajectory.

The executor decides about the robot. Execution is ros2_control, not Tesseract: the executor
sends the planned trajectory to the active trajectory controller.
"""

import time
from typing import Callable, Dict, NamedTuple, Optional, Sequence

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from revised_planning_client_py.execution_checks import REFUSED, UNKNOWN

STATUS_MAX_AGE = 2.5  # s: an executor that has not reported for this long is taken as gone

# (outcome, message). succeeded, canceled; refused: nothing was sent to the controller;
# failed: the motion ended badly; unknown: the robot may still be moving.
Done = Callable[[str, str], None]


class ExecutorState(NamedTuple):
    level: int                    # DiagnosticStatus OK: ready; WARN: executing; ERROR: cannot
    message: str
    values: Dict[str, str]

    @property
    def ready(self) -> bool:
        return self.level == DiagnosticStatus.OK[0]

    @property
    def executing(self) -> bool:
        return self.values.get('executing') == 'true'

    @property
    def start_tolerance(self) -> float:
        return float(self.values.get('start_tolerance') or 0.0)

    @property
    def joint_names(self) -> tuple:
        return tuple(n for n in self.values.get('joint_names', '').split(',') if n)


def trajectory_message(joint_names: Sequence[str], positions: Sequence[Sequence[float]],
                       velocities: Sequence[Sequence[float]], times: Sequence[float],
                       accelerations: Sequence[Sequence[float]] = ()) -> JointTrajectory:
    message = JointTrajectory(joint_names=list(joint_names))
    for position, velocity, seconds in zip(positions, velocities, times):
        nanoseconds = int(round(seconds * 1e9))
        message.points.append(JointTrajectoryPoint(
            positions=[float(v) for v in position], velocities=[float(v) for v in velocity],
            time_from_start=Duration(sec=nanoseconds // 10 ** 9, nanosec=nanoseconds % 10 ** 9)))
    for point, acceleration in zip(message.points, accelerations):
        point.accelerations = [float(v) for v in acceleration]
    return message


def outcome_of(status: int, error_string: str):
    """(outcome, message) of a finished goal of the executor's action."""
    for prefix, outcome in ((REFUSED, 'refused'), (UNKNOWN, 'unknown')):
        if error_string.startswith(prefix):
            return outcome, error_string[len(prefix):]
    outcome = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
               GoalStatus.STATUS_CANCELED: 'canceled'}.get(status, 'failed')
    return outcome, error_string or outcome


class _Goal:
    """One request: what it learns stays with it, so an old reply cannot touch a newer one."""

    def __init__(self):
        self.handle = None
        self.cancel_wanted = False


class ExecutorClient:
    def __init__(self, node, name: str = 'trajectory_executor', run=None):
        self.name = name
        self._run = run or (lambda function: function())
        self._latest = None  # (ExecutorState, when)
        self._goal = _Goal()
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(DiagnosticStatus, f'/{name}/status', self._status, latched)
        self._action = ActionClient(node, FollowJointTrajectory, f'/{name}/follow_joint_trajectory')
        self._cancel_service = node.create_client(Trigger, f'/{name}/cancel')

    def _status(self, message: DiagnosticStatus) -> None:
        state = ExecutorState(message.level[0], message.message, {v.key: v.value for v in message.values})
        self._latest = (state, time.monotonic())

    def state(self) -> Optional[ExecutorState]:
        """None when the executor is not running (or no longer heard)."""
        latest = self._latest
        if latest is None or time.monotonic() - latest[1] > STATUS_MAX_AGE:
            return None
        return latest[0]

    def execute(self, trajectory: JointTrajectory, done: Done) -> None:
        if not self._action.server_is_ready():
            done('refused', f"the action of '{self.name}' is not available")
            return
        mine = self._goal = _Goal()

        def accepted(future):
            if future.exception() is not None:
                done('unknown', f'sending the goal failed: {future.exception()}')
                return
            if not future.result().accepted:
                done('refused', 'the executor did not accept the goal')
                return
            mine.handle = future.result()
            mine.handle.get_result_async().add_done_callback(finished)
            if mine.cancel_wanted:
                mine.handle.cancel_goal_async()

        def finished(future):
            mine.handle = None
            if future.exception() is not None:
                done('unknown', f'no result from the executor: {future.exception()}')
                return
            wrapped = future.result()
            done(*outcome_of(wrapped.status, wrapped.result.error_string))

        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        self._run(lambda: self._action.send_goal_async(goal).add_done_callback(accepted))

    def cancel_goal(self) -> None:
        """Cancels the goal this client sent (also before it is accepted)."""
        mine = self._goal
        mine.cancel_wanted = True
        if mine.handle is not None:
            self._run(lambda: mine.handle is not None and mine.handle.cancel_goal_async())

    def cancel_motion(self, reply: Callable[[bool, str], None]) -> None:
        """Cancels whatever motion the executor has, also one this client did not start."""
        if not self._cancel_service.service_is_ready():
            reply(False, f"the cancel service of '{self.name}' is not available")
            return

        def answered(future):
            if future.exception() is not None:
                reply(False, str(future.exception()))
                return
            reply(future.result().success, future.result().message)
        self._run(lambda: self._cancel_service.call_async(Trigger.Request()).add_done_callback(answered))
