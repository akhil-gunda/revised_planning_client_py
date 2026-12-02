"""Plan a program with the planning server and show the result in the Workbench.

The same requests as the command-line client: GetMotionPlan (typed), then the conversion service,
then the Workbench trajectory topic. Note: a running trajectory_executor subscribes to that topic too
and stores the plan.
"""

from dataclasses import dataclass
from datetime import datetime
from typing import Callable, Optional, Tuple

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tesseract_msgs.msg import Trajectory
from tesseract_planning_instruction_msgs.action import GetMotionPlan
from tesseract_planning_instruction_msgs.srv import TrajectoryConversionRosToTesseract

from revised_planning_client_py import task_report


@dataclass(frozen=True)
class PlanResult:
    successful: bool
    message: str
    joint_names: Tuple[str, ...] = ()
    points: Tuple[Tuple[float, ...], ...] = ()
    times: Tuple[float, ...] = ()
    task_times: str = ''
    shown_in_workbench: bool = False
    cancelled: bool = False
    dotgraph: str = ''            # the Task Composer graph of the run
    velocities: Tuple[Tuple[float, ...], ...] = ()      # per state, joint_names order
    accelerations: Tuple[Tuple[float, ...], ...] = ()
    initial_state: Tuple[Tuple[str, float], ...] = ()   # every joint as the server saw it


Done = Callable[[PlanResult], None]
Progress = Callable[[str], None]


class PlannerClient:
    def __init__(self, node, action_name='tesseract_get_structured_motion_plan',
                 conversion_service='/trajectory_conversion/ros_to_tesseract',
                 workbench_topic='/tesseract_joint_trajectory_workbench',
                 monitor_namespace='revised_planning_server', run=None):
        self._node = node
        self._run = run or (lambda function: function())
        self._action = ActionClient(node, GetMotionPlan, action_name)
        self._conversion = node.create_client(TrajectoryConversionRosToTesseract, conversion_service)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._workbench = node.create_publisher(Trajectory, workbench_topic, qos)
        self._monitor_namespace = monitor_namespace
        self._goal_handle = None
        self._cancel_requested = False
        self.action_name = action_name

    def ready(self) -> Optional[str]:
        """None when planning can start, else what is missing."""
        if not self._action.server_is_ready():
            return f"the planning action '{self.action_name}' is not available"
        return None

    @property
    def busy(self) -> bool:
        return self._goal_handle is not None

    def plan(self, program, profiles, pipeline: str, label: str, done: Done, progress: Progress) -> None:
        missing = self.ready()
        if missing:
            done(PlanResult(False, missing))
            return
        goal = GetMotionPlan.Goal()
        goal.request.task_name = pipeline
        goal.request.executor_name = 'TaskflowExecutor'
        goal.request.program = program
        if profiles is not None:
            goal.request.profiles = profiles
        goal.request.dotgraph = True
        self._goal_handle = False  # claimed while the goal is being sent
        self._cancel_requested = False

        def feedback(message):
            progress(f'planning: {message.feedback.current_stage}')

        def accepted(future):
            try:
                handle = future.result()
            except Exception as error:  # noqa: BLE001
                self._goal_handle = None
                done(PlanResult(False, f'sending the goal failed: {error}'))
                return
            if not handle.accepted:
                self._goal_handle = None
                done(PlanResult(False, 'the planning server rejected the goal'))
                return
            self._goal_handle = handle
            handle.get_result_async().add_done_callback(finished)
            if self._cancel_requested:  # cancel() came before the server accepted the goal
                handle.cancel_goal_async()

        def finished(future):
            self._goal_handle = None
            try:
                wrapped = future.result()
            except Exception as error:  # noqa: BLE001
                done(PlanResult(False, f'planning failed: {error}'))
                return
            if wrapped.status == GoalStatus.STATUS_CANCELED:
                done(PlanResult(False, 'planning cancelled', cancelled=True))
                return
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
                done(PlanResult(False, f'the planning action ended with status {wrapped.status}'))
                return
            response = wrapped.result.response
            tasks = task_report.parse_task_graph(response.dotgraph)
            times = task_report.format_times(tasks)
            if not response.successful:
                reason = task_report.failure_reason(tasks)
                done(PlanResult(False, (reason + '; ' if reason else '') + response.status_string, task_times=times,
                                dotgraph=response.dotgraph))
                return
            trajectory = response.trajectory
            result = PlanResult(
                True, f'planned: {len(trajectory.points)} states, '
                      f'{_seconds(trajectory.points[-1].time_from_start):.2f} s' if trajectory.points else 'planned',
                tuple(trajectory.joint_names),
                tuple(tuple(p.positions) for p in trajectory.points),
                tuple(_seconds(p.time_from_start) for p in trajectory.points),
                times, dotgraph=response.dotgraph,
                velocities=tuple(tuple(p.velocities) for p in trajectory.points),
                accelerations=tuple(tuple(p.accelerations) for p in trajectory.points),
                initial_state=tuple((j.first, j.second) for j in response.initial_state))
            self._show(response, label, result, done)

        self._run(lambda: self._action.send_goal_async(goal, feedback_callback=feedback).add_done_callback(accepted))

    def cancel(self) -> bool:
        if self._goal_handle is None:
            return False
        self._cancel_requested = True
        if self._goal_handle is False:
            return True  # sent as soon as the goal is accepted
        handle = self._goal_handle
        self._run(lambda: handle.cancel_goal_async())
        return True

    def _show(self, response, label: str, result: PlanResult, done: Done) -> None:
        """Convert and publish to the Workbench; the plan stands even if this part fails."""
        if not self._conversion.service_is_ready():
            done(_with(result, '; not shown: the trajectory conversion service is not available'))
            return
        trajectory = response.trajectory
        trajectory.header.stamp = self._node.get_clock().now().to_msg()
        request = TrajectoryConversionRosToTesseract.Request()
        request.trajectory = trajectory
        request.initial_state = list(response.initial_state)
        request.monitor_namespace = self._monitor_namespace
        request.description = f'{label} ({datetime.now():%H:%M:%S})'

        def converted(future):
            try:
                reply = future.result()
            except Exception as error:  # noqa: BLE001
                done(_with(result, f'; not shown: {error}'))
                return
            if not reply.successful:
                done(_with(result, f'; not shown: {reply.status_message}'))
                return
            for joint_trajectory in reply.trajectory.joint_trajectories:
                joint_trajectory.description = label
            self._workbench.publish(reply.trajectory)
            done(PlanResult(**{**result.__dict__, 'shown_in_workbench': True,
                               'message': result.message + '; shown in the Workbench'}))

        self._run(lambda: self._conversion.call_async(request).add_done_callback(converted))


def _with(result: PlanResult, text: str) -> PlanResult:
    return PlanResult(**{**result.__dict__, 'message': result.message + text})


def _seconds(duration) -> float:
    return duration.sec + duration.nanosec * 1e-9
