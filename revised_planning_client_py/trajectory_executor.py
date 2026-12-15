"""Runs a planned trajectory on the robot's active trajectory controller, one motion at a time.

Two ways to ask for a motion, with the same checks:

* action ``~/follow_joint_trajectory`` (control_msgs/FollowJointTrajectory): run the trajectory
  in the goal (the planning web UI). A refused or failed goal is aborted with the reason in
  ``error_string``. Cancelling the goal cancels the controller's.
* services ``~/execute`` and ``~/cancel``: run the latest plan published for the Workbench.

A refused goal's ``error_string`` starts with ``refused: `` (nothing was sent to the controller),
and with ``unknown: `` when the executor lost track of a motion: the robot may still be moving. The
motion then stays claimed (no other can start, ``~/cancel`` keeps cancelling it) until the
controller answers. Stopping this node cancels its motion first.

Nothing moves unless the node was started with ``allow_execution``. The controller is the active
one that commands the executor's joints, asked from controller_manager; controllers are never
switched. ``~/status`` (diagnostic_msgs/DiagnosticStatus) says whether a motion could start and
why not. The checks only know the robot: whether the planning scene is still the one of a plan is
for the client to check.
"""

import math
import signal
import time
from typing import Callable, List, Optional, Tuple

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from tesseract_msgs.msg import Trajectory
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from revised_planning_client_py import execution_checks, trajectory_checks
from revised_planning_client_py.execution_checks import REFUSED, UNKNOWN
from revised_planning_client_py.planning_ui.ros.joint_state_reader import JointStateReader

try:
    from ur_dashboard_msgs.msg import RobotMode, SafetyMode
except ImportError:  # without it a real UR cannot be checked, so it is not moved
    RobotMode = SafetyMode = None

JOINT_READ_PERIOD = 0.02      # s between readings of the joint states
STATUS_PERIOD = 0.5           # s between status messages and looks at controller_manager
CONTROLLER_MAX_AGE = 2.5      # s: older answers of controller_manager are not trusted
REQUEST_TIMEOUT = 2.0         # s after which a controller_manager request is made again
STILL_WINDOW = 0.25           # s over which the robot has to stand still
LOST_CONTROLLER_AFTER = 5.0   # s without the controller's action server: the motion is unknown
CANCEL_RETRY = 2.0            # s between cancel requests for a motion whose state is unknown
GOAL_GONE_AFTER = 2.0         # s to wait for a result after the controller said it has no such goal
NEVER_ACCEPTED_AFTER = 10.0   # s after losing a controller that never accepted the goal
SHUTDOWN_CANCEL = 3.0         # s to wait for the controller to stop before this node ends
RESULT_DELIVERY = 0.5         # s after that to send the client its result

SUCCEEDED, CANCELED, FAILED = 'succeeded', 'canceled', 'failed'
UR_IO_CONTROLLER = 'ur_controllers/GPIOController'  # publishes robot_program_running and the modes


def classify(status: int, error_code: int, error_string: str) -> Tuple[str, str]:
    """The outcome of a controller goal and a message."""
    # A cancelled goal still carries error_code 0 (SUCCESSFUL), so the goal status decides first.
    if status == GoalStatus.STATUS_CANCELED:
        return CANCELED, 'execution cancelled before the end of the trajectory'
    if status == GoalStatus.STATUS_SUCCEEDED and error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        return SUCCEEDED, 'trajectory executed'
    return FAILED, (f'execution ended with goal status {status}, error_code {error_code}: '
                    f'{error_string or "no message"}')


class _Motion:
    """The one motion in progress."""

    def __init__(self, client, controller: str, owner, on_done: Callable[[str, int, str], None]):
        self.client = client
        self.controller = controller
        self.owner = owner              # goal id of our action, None for the ~/execute service
        self.on_done = on_done          # (outcome, error_code, message)
        self.goal_handle = None         # the controller's, once accepted
        self.cancel_requested = False
        self.cancel_sent_at = -math.inf
        self.gone_since: Optional[float] = None    # the controller has no such goal any more
        self.unreachable_since: Optional[float] = None
        self.server_ids: Tuple[str, ...] = ()      # of the controller's action server when sent
        self.lost = ''                  # why its state is unknown; it stays claimed until known
        self.lost_at = 0.0
        self.reported = False           # on_done has been called


class TrajectoryExecutor(Node):
    """Nothing moves until a motion is asked for, so a plan can be inspected first."""

    def __init__(self) -> None:
        super().__init__('trajectory_executor')

        trajectory_topic = self.declare_parameter(
            'trajectory_topic', '/tesseract_joint_trajectory_workbench'
        ).value
        # The robot. The defaults are the UR5e of simple_ur_cell; set both for another arm.
        controller_action = str(self.declare_parameter(
            'controller_action', '/ur_arm_controller/follow_joint_trajectory').value)
        self._joints = list(self.declare_parameter('joint_names', [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']).value)
        if not controller_action or not self._joints:
            raise ValueError('controller_action and joint_names must not be empty')
        self._environment_name = str(self.declare_parameter('environment_name', '').value)
        self._allow = bool(self.declare_parameter('allow_execution', False).value)
        # The largest difference per joint (rad or m) between the robot and a trajectory's start.
        # The trajectory controller has no such check of its own (MoveIt's default is 0.01).
        self._start_tolerance = float(self.declare_parameter('start_tolerance', 0.01).value)
        self._still_velocity = float(self.declare_parameter('still_velocity', 0.01).value)
        self._joint_state_max_age = float(self.declare_parameter('joint_state_max_age', 0.5).value)
        for name, value in (('start_tolerance', self._start_tolerance),
                            ('still_velocity', self._still_velocity),
                            ('joint_state_max_age', self._joint_state_max_age)):
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f'{name} must be a positive number, got {value}')
        self._goal_time_tolerance = float(self.declare_parameter('goal_time_tolerance', 1.0).value)
        self._clear_after_success = bool(self.declare_parameter('clear_after_success', True).value)
        manager = str(self.declare_parameter('controller_manager', '/controller_manager').value)

        self._stored: Optional[Trajectory] = None
        self._motion: Optional[_Motion] = None
        self._last_result = ''
        self._controllers: List[execution_checks.Controller] = []
        self._controllers_at = -math.inf
        self._hardware: List[Tuple[str, Tuple[str, ...]]] = []
        self._hardware_at = -math.inf
        self._asked = {}  # service client -> (future, when)
        self._clients_by_controller = {}
        self._program_running: Optional[bool] = None
        self._robot_mode: Optional[int] = None
        self._safety_mode: Optional[int] = None
        self._speed_scaling: Optional[float] = None
        self._monitor = execution_checks.JointMonitor(STILL_WINDOW)
        self._joint_reader = JointStateReader(self.get_name())
        # A motion awaits the controller inside the action callback: other callbacks must go on.
        self._group = ReentrantCallbackGroup()

        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Trajectory, trajectory_topic, self._trajectory_callback, latched)
        self._subscribe_ur_status(latched)
        self._list_controllers = self.create_client(
            ListControllers, f'{manager}/list_controllers', callback_group=self._group)
        self._list_hardware = self.create_client(
            ListHardwareComponents, f'{manager}/list_hardware_components', callback_group=self._group)
        self._status_publisher = self.create_publisher(DiagnosticStatus, '~/status', latched)
        self._action_server = ActionServer(
            self, FollowJointTrajectory, '~/follow_joint_trajectory',
            execute_callback=self._action_execute, cancel_callback=self._action_cancel,
            callback_group=self._group)
        self.create_service(Trigger, '~/execute', self._execute_callback, callback_group=self._group)
        self.create_service(Trigger, '~/cancel', self._cancel_callback, callback_group=self._group)
        self.create_timer(JOINT_READ_PERIOD, self._read_joints, callback_group=self._group)
        self.create_timer(STATUS_PERIOD, self._tick, callback_group=self._group)
        if self._allow:
            self.get_logger().warn('Execution is ENABLED: this node moves the robot when asked.')
        else:
            self.get_logger().info('Execution is disabled (allow_execution is false).')
        self.get_logger().info(f'Start tolerance {self._start_tolerance} rad per joint.')

    # ------------------------------------------------------------------
    # What the robot does
    # ------------------------------------------------------------------

    def _subscribe_ur_status(self, latched: QoSProfile) -> None:
        io = '/io_and_status_controller'
        self.create_subscription(
            Bool, f'{io}/robot_program_running',
            lambda m: setattr(self, '_program_running', m.data), latched)
        self.create_subscription(
            Float64, '/speed_scaling_state_broadcaster/speed_scaling',
            lambda m: setattr(self, '_speed_scaling', m.data), latched)
        if RobotMode is not None:
            self.create_subscription(
                RobotMode, f'{io}/robot_mode', lambda m: setattr(self, '_robot_mode', m.mode), latched)
            self.create_subscription(
                SafetyMode, f'{io}/safety_mode', lambda m: setattr(self, '_safety_mode', m.mode), latched)

    def _read_joints(self) -> None:
        now = time.monotonic()
        for message in self._joint_reader.take_messages():
            self._monitor.add(now, message.name, message.position, message.velocity)

    def _ask(self, client, done) -> None:
        pending = self._asked.get(client)
        if pending is not None and not pending[0].done():
            if time.monotonic() - pending[1] < REQUEST_TIMEOUT:
                return
            client.remove_pending_request(pending[0])
        if not client.service_is_ready():
            return
        future = client.call_async(client.srv_type.Request())
        self._asked[client] = (future, time.monotonic())
        future.add_done_callback(done)

    def _controllers_reply(self, future) -> None:
        if future.exception() is not None or future.result() is None:
            return
        self._controllers = [
            execution_checks.Controller(c.name, c.type, c.state, tuple(c.claimed_interfaces),
                                        tuple(c.required_command_interfaces))
            for c in future.result().controller]
        self._controllers_at = time.monotonic()

    def _hardware_reply(self, future) -> None:
        if future.exception() is not None or future.result() is None:
            return
        self._hardware = [(c.plugin_name, tuple(i.name for i in c.command_interfaces))
                          for c in future.result().component]
        self._hardware_at = time.monotonic()

    def _action_client(self, controller: str):
        if controller not in self._clients_by_controller:
            self._clients_by_controller[controller] = ActionClient(
                self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory',
                callback_group=self._group)
        return self._clients_by_controller[controller]

    def _plugins(self) -> List[str]:
        return execution_checks.hardware_plugins(self._hardware, self._joints)

    def _selected_controller(self):
        if time.monotonic() - self._controllers_at > CONTROLLER_MAX_AGE:
            return None, 'controller_manager does not answer'
        return execution_checks.select_controller(self._controllers, self._joints)

    def _ur_problem(self, controller_type: str, plugins) -> Optional[str]:
        """For a UR that is not the mock: why its status does not allow it to move."""
        if not execution_checks.is_ur(controller_type, plugins) or execution_checks.is_mock(plugins):
            return None
        if not any(c.type == UR_IO_CONTROLLER and c.state == 'active' for c in self._controllers):
            return 'UR: io_and_status_controller is not active, so the robot status cannot be trusted'
        return execution_checks.ur_problem(self._program_running, self._robot_mode, self._safety_mode)

    def _forget_ur_status(self) -> None:
        """A latched value outlives its publisher: without one it says nothing about the robot."""
        io = '/io_and_status_controller'
        for topic, attribute in ((f'{io}/robot_program_running', '_program_running'),
                                 (f'{io}/robot_mode', '_robot_mode'), (f'{io}/safety_mode', '_safety_mode')):
            if self.count_publishers(topic) == 0:
                setattr(self, attribute, None)

    def _readiness(self) -> Tuple[Optional[str], Optional[str]]:
        """(controller name, None) when a motion could start from here, else (.., why not)."""
        controller, why = self._selected_controller()
        name = controller.name if controller else None
        if not self._allow:
            return name, ('execution is disabled: start the executor with allow_execution '
                          '(ALLOW_EXECUTION=1)')
        if controller is None:
            return None, why
        if time.monotonic() - self._hardware_at > CONTROLLER_MAX_AGE:
            return name, 'controller_manager does not report the hardware'
        plugins = self._plugins()
        if not plugins:
            return name, 'no hardware component drives these joints'
        if not self._action_client(name).server_is_ready():
            return name, f'the action server of {name} is not available'
        now = time.monotonic()
        why = (self._monitor.fresh(now, self._joints, self._joint_state_max_age)
               or self._ur_problem(controller.type, plugins))
        if why is None:
            why = self._monitor.still(self._joints, self._still_velocity)
        return name, why

    def _start_problem(self, joint_names, positions, velocities, times
                       ) -> Tuple[Optional[str], Optional[str]]:
        """(controller, None) when this trajectory may start now, else (None, why not)."""
        if self._motion is not None:
            return None, 'a trajectory is already executing'
        error = (trajectory_checks.check_joint_names(joint_names, self._joints)
                 or trajectory_checks.check_times(times)
                 or execution_checks.check_motion(positions, velocities, len(joint_names),
                                                  self._still_velocity))
        if error:
            return None, error
        self._read_joints()
        controller, error = self._readiness()
        if error:
            return None, error
        error = trajectory_checks.check_start(
            positions[0], joint_names, self._monitor.positions, self._start_tolerance)
        return (None, error) if error else (controller, None)

    # ------------------------------------------------------------------
    # The motion
    # ------------------------------------------------------------------

    def _start(self, controller: str, trajectory: JointTrajectory, owner,
               on_done: Callable[[str, int, str], None], on_feedback=None) -> None:
        client = self._action_client(controller)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        goal.goal_time_tolerance = _duration_msg(self._goal_time_tolerance)
        # Claimed at once, so that a second request is refused while this one is in flight.
        motion = self._motion = _Motion(client, controller, owner, on_done)
        motion.server_ids = self._server_ids(controller)
        self.get_logger().info(
            f'Sending {len(trajectory.points)} states, '
            f'{_seconds(trajectory.points[-1].time_from_start):.2f} s, to {controller}')

        def feedback(message):
            self._feedback_callback(message)
            if on_feedback is not None and self._motion is motion and not motion.reported:
                on_feedback(message.feedback)

        try:
            future = client.send_goal_async(goal, feedback_callback=feedback)
        except Exception as error:  # noqa: BLE001
            self._finish(motion, FAILED, FollowJointTrajectory.Result.INVALID_GOAL, f'{REFUSED}{error}')
            return
        future.add_done_callback(lambda f: self._goal_response_callback(motion, f))
        self._publish_status()

    def _server_ids(self, controller: str) -> Tuple[str, ...]:
        """Which action server the controller has: new after the controller was restarted."""
        topic = f'/{controller}/follow_joint_trajectory/_action/status'
        return tuple(sorted(bytes(p.endpoint_gid).hex() for p in self.get_publishers_info_by_topic(topic)))

    def _goal_response_callback(self, motion: _Motion, future) -> None:
        accepted = future.exception() is None and future.result().accepted
        if self._motion is not motion:
            if accepted:  # nobody follows this goal any more: it must not run
                future.result().cancel_goal_async()
            return
        if not accepted:
            self._finish(motion, FAILED, FollowJointTrajectory.Result.INVALID_GOAL,
                         f'{REFUSED}the controller rejected the trajectory')
            return
        motion.goal_handle = future.result()
        self.get_logger().info('Controller accepted the trajectory')
        motion.goal_handle.get_result_async().add_done_callback(
            lambda f: self._result_callback(motion, f))
        if motion.cancel_requested or motion.lost:  # asked before the controller had accepted
            self._send_cancel(motion)

    def _feedback_callback(self, feedback_message) -> None:
        error = feedback_message.feedback.error.positions
        if error:
            self.get_logger().info(
                f'Max joint error {max(abs(e) for e in error):.4f} rad',
                throttle_duration_sec=1.0,
            )

    def _result_callback(self, motion: _Motion, future) -> None:
        if self._motion is not motion:
            return
        if future.exception() is not None:
            self._lose(motion, f'no result from the controller: {future.exception()}')
            return
        result = future.result()
        code = result.result.error_code
        outcome, message = classify(result.status, code, result.result.error_string)
        self._finish(motion, outcome, code, message)

    def _finish(self, motion: _Motion, outcome: str, code: int, message: str) -> None:
        """The motion is over: another may start."""
        self._motion = None
        self._last_result = f'{outcome}: {message}'
        self._log_outcome(outcome, message[0].upper() + message[1:])
        if not motion.reported:
            motion.reported = True
            motion.on_done(outcome, code, message)
        self._publish_status()

    def _lose(self, motion: _Motion, why: str) -> None:
        """The state of the motion is unknown. It stays claimed, and is cancelled."""
        if motion.lost:
            return
        motion.lost = why
        motion.lost_at = time.monotonic()
        self._last_result = f'unknown: {why}'
        self.get_logger().error(f'{why}: the robot may still be moving')
        self._send_cancel(motion)
        if not motion.reported:
            motion.reported = True
            motion.on_done(FAILED, FollowJointTrajectory.Result.INVALID_GOAL,
                           f'{UNKNOWN}{why}: the robot may still be moving')
        self._publish_status()

    def _log_outcome(self, outcome: str, text: str) -> None:
        # One line per severity: rclpy raises when one call site logs at two severities.
        if outcome == SUCCEEDED:
            self.get_logger().info(text)
        elif outcome == CANCELED:
            self.get_logger().warn(text)
        else:
            self.get_logger().error(text)

    def _send_cancel(self, motion: _Motion) -> None:
        if motion.goal_handle is None:
            return  # sent when the goal is accepted
        motion.cancel_sent_at = time.monotonic()
        motion.goal_handle.cancel_goal_async().add_done_callback(
            lambda f: self._cancel_response(motion, f))

    def _cancel_response(self, motion: _Motion, future) -> None:
        if self._motion is not motion or future.exception() is not None:
            return
        response = future.result()
        if response.return_code in (CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID,
                                    CancelGoal.Response.ERROR_GOAL_TERMINATED):
            if motion.gone_since is None:
                motion.gone_since = time.monotonic()
        elif not response.goals_canceling:
            self.get_logger().error('The controller refused to cancel the motion')

    def _cancel(self) -> bool:
        motion = self._motion
        if motion is None:
            return False
        motion.cancel_requested = True
        self._send_cancel(motion)
        return True

    def stop_for_shutdown(self) -> bool:
        """Cancels a motion before the node ends. True while one is still claimed."""
        if self._motion is not None and not self._motion.cancel_requested:
            self.get_logger().warn('Shutting down: cancelling the motion')
            self._cancel()
        return self._motion is not None

    # ------------------------------------------------------------------
    # Action ~/follow_joint_trajectory
    # ------------------------------------------------------------------

    async def _action_execute(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()
        names = list(trajectory.joint_names)
        positions = [list(p.positions) for p in trajectory.points]
        velocities = [list(p.velocities) for p in trajectory.points]
        times = [_seconds(p.time_from_start) for p in trajectory.points]
        controller, error = self._start_problem(names, positions, velocities, times)
        if error is None and goal_handle.is_cancel_requested:
            error = 'cancelled before it started'
        if error:
            self.get_logger().warn(f'Refused a trajectory: {error}')
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = REFUSED + error
            goal_handle.abort()
            return result
        finished = Future()
        self._start(controller, self._ordered(names, positions, velocities, trajectory.points),
                    bytes(goal_handle.goal_id.uuid),
                    lambda *outcome: finished.set_result(outcome),
                    lambda feedback: goal_handle.publish_feedback(feedback))
        outcome, code, message = await finished
        result.error_code = code
        result.error_string = message
        if outcome == SUCCEEDED:
            goal_handle.succeed()
        elif outcome == CANCELED and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _action_cancel(self, goal_handle):
        if self._motion is not None and self._motion.owner == bytes(goal_handle.goal_id.uuid):
            self._cancel()
        return CancelResponse.ACCEPT

    # ------------------------------------------------------------------
    # The stored plan and the services
    # ------------------------------------------------------------------

    def _trajectory_callback(self, message: Trajectory) -> None:
        self._stored = message
        error = self._stored_problem(message)
        if error:
            self.get_logger().warn(f'Stored trajectory is not executable: {error}')
            return
        states = message.joint_trajectories[0].states
        self.get_logger().info(
            f'Stored trajectory ({len(states)} waypoints, '
            f'{_seconds(states[-1].time_from_start):.2f} s). Call ~/execute to run it.')

    @staticmethod
    def _stored_problem(trajectory: Trajectory) -> Optional[str]:
        """What is wrong with the shape of a published trajectory, whatever the robot does."""
        if len(trajectory.joint_trajectories) != 1:
            return f'expected exactly one joint trajectory, got {len(trajectory.joint_trajectories)}'
        if not trajectory.joint_trajectories[0].states:
            return 'trajectory has no waypoints'
        return None

    def _execute_callback(self, request, response):
        if self._motion is not None:
            return _fail(response, 'a trajectory is already executing')
        if self._stored is None:
            return _fail(response, 'no trajectory has been received')
        error = self._stored_problem(self._stored)
        if error:
            return _fail(response, error)
        states = self._stored.joint_trajectories[0].states
        names = list(states[0].joint_names)
        if any(list(state.joint_names) != names for state in states):
            return _fail(response, 'the joint names differ between states')
        positions = [list(state.position) for state in states]
        velocities = [list(state.velocity) for state in states]
        controller, error = self._start_problem(
            names, positions, velocities, [_seconds(s.time_from_start) for s in states])
        if error:
            return _fail(response, error)
        stored = self._stored

        def done(outcome, _code, _message):
            if outcome == SUCCEEDED and self._clear_after_success and self._stored is stored:
                self._stored = None

        self._start(controller, self._ordered(names, positions, velocities, states), None, done)
        return _ok(response, f'trajectory sent to {controller}')

    def _cancel_callback(self, request, response):
        if not self._cancel():
            return _fail(response, 'no trajectory is executing')
        return _ok(response, 'cancel requested')

    def _ordered(self, names, positions, velocities, points) -> JointTrajectory:
        """The controller's message: positions and velocities in the executor's joint order."""
        positions = trajectory_checks.reorder(names, positions, self._joints)
        velocities = trajectory_checks.reorder(names, velocities, self._joints)
        message = JointTrajectory()
        message.joint_names = list(self._joints)
        for index, source in enumerate(points):
            point = JointTrajectoryPoint()
            point.positions = positions[index]
            point.velocities = velocities[index]
            point.time_from_start = source.time_from_start
            message.points.append(point)
        return message

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------

    def _tick(self) -> None:
        self._ask(self._list_controllers, self._controllers_reply)
        self._ask(self._list_hardware, self._hardware_reply)
        self._forget_ur_status()
        controller, _ = self._selected_controller()
        if controller is not None:
            self._action_client(controller.name)  # connected before it is needed
        self._watch_motion()
        self._publish_status()

    def _watch_motion(self) -> None:
        motion = self._motion
        if motion is None:
            return
        now = time.monotonic()
        if motion.gone_since is not None and now - motion.gone_since > GOAL_GONE_AFTER:
            self._finish(motion, FAILED, FollowJointTrajectory.Result.INVALID_GOAL,
                         f'{UNKNOWN}{motion.controller} no longer has this goal')
            return
        if not motion.client.server_is_ready():
            if motion.unreachable_since is None:
                motion.unreachable_since = now
            elif now - motion.unreachable_since > LOST_CONTROLLER_AFTER:
                self._lose(motion, f'lost the controller {motion.controller}')
            return
        motion.unreachable_since = None
        server_ids = self._server_ids(motion.controller)
        if motion.server_ids and server_ids and server_ids != motion.server_ids:
            self._lose(motion, f'the controller {motion.controller} was restarted')
            motion.server_ids = server_ids
        elif not motion.server_ids:
            motion.server_ids = server_ids
        if motion.lost:
            if motion.goal_handle is None:
                if now - motion.lost_at > NEVER_ACCEPTED_AFTER:
                    self._finish(motion, FAILED, FollowJointTrajectory.Result.INVALID_GOAL,
                                 f'{UNKNOWN}{motion.controller} never accepted the goal')
            elif now - motion.cancel_sent_at > CANCEL_RETRY:
                self._send_cancel(motion)
            return
        # A protective stop or a stopped program must not resume this motion later.
        selected = next((c for c in self._controllers if c.name == motion.controller), None)
        problem = self._ur_problem(selected.type if selected else '', self._plugins())
        if problem and not motion.cancel_requested:
            self.get_logger().error(f'Cancelling the motion: {problem}')
            self._cancel()

    def _publish_status(self) -> None:
        name, why = self._readiness()
        selected, _ = self._selected_controller()
        plugins = self._plugins()
        status = DiagnosticStatus(name=self.get_name(), hardware_id=', '.join(plugins))
        if self._motion is not None and self._motion.lost:
            name = self._motion.controller
            status.level = DiagnosticStatus.ERROR
            status.message = (f'motion state unknown: {self._motion.lost}. The robot may still be moving: '
                              'check it, cancel, and restart the executor if this stays')
        elif self._motion is not None:
            name = self._motion.controller
            status.level = DiagnosticStatus.WARN
            status.message = (f'cancel requested from {name}' if self._motion.cancel_requested
                              else f'executing on {name}')
        elif why is None:
            status.level = DiagnosticStatus.OK
            status.message = f'ready: {name}'
        else:
            status.level = DiagnosticStatus.ERROR
            status.message = why
        values = {
            'allow_execution': _text(self._allow),
            'executing': _text(self._motion is not None),
            'controller': name or '',
            'controller_type': selected.type if selected else '',
            'hardware_plugins': ', '.join(plugins),
            'mock': _text(execution_checks.is_mock(plugins)),
            'environment_name': self._environment_name,
            'joint_names': ','.join(self._joints),
            'start_tolerance': repr(self._start_tolerance),
            'speed_scaling': '' if self._speed_scaling is None else f'{self._speed_scaling:.0f}',
            'robot_program_running': _text(self._program_running),
            'robot_mode': execution_checks.UR_ROBOT_MODES.get(self._robot_mode, ''),
            'safety_mode': execution_checks.UR_SAFETY_MODES.get(self._safety_mode, ''),
            'last_result': self._last_result,
        }
        status.values = [KeyValue(key=key, value=value) for key, value in values.items()]
        self._status_publisher.publish(status)


def _text(value: Optional[bool]) -> str:
    return '' if value is None else ('true' if value else 'false')


def _seconds(duration: DurationMsg) -> float:
    return duration.sec + duration.nanosec * 1e-9


def _duration_msg(seconds: float) -> DurationMsg:
    whole = int(seconds)
    return DurationMsg(sec=whole, nanosec=int((seconds - whole) * 1e9))


def _ok(response, message: str):
    response.success = True
    response.message = message
    return response


def _fail(response, message: str):
    response.success = False
    response.message = message
    return response


def main(args=None) -> int:
    # Own signal handling: rclpy's would end ROS before a running motion could be cancelled.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.append(True))
    node = executor = None
    try:
        node = TrajectoryExecutor()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        # Also after an error in a callback: a motion does not end with this node.
        if node is not None and executor is not None and rclpy.ok() and node.stop_for_shutdown():
            end = time.monotonic() + SHUTDOWN_CANCEL
            delivered_at = None  # a little longer than the motion: the client gets its result
            while time.monotonic() < end:
                if not node.stop_for_shutdown():
                    delivered_at = delivered_at or time.monotonic() + RESULT_DELIVERY
                    if time.monotonic() > delivered_at:
                        break
                try:
                    executor.spin_once(timeout_sec=0.05)
                except Exception as error:  # noqa: BLE001
                    node.get_logger().error(f'While shutting down: {error}')
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
