"""Plain-Python decisions of the trajectory executor: which controller may run a motion, and
whether the robot is in a state to start it. No ROS.

Every function that finds a reason not to move returns it as text; ``None`` means nothing against.
When a needed value is missing, the answer is a reason, never ``None``.
"""

from collections import deque
import math
from typing import Deque, Dict, List, NamedTuple, Optional, Sequence, Tuple

# How the executor's action begins the error_string of a goal it never sent to the controller,
# and of a motion it lost track of.
REFUSED = 'refused: '
UNKNOWN = 'unknown: '
# Controllers whose FollowJointTrajectory action takes a trajectory with positions and velocities.
SUPPORTED_CONTROLLERS = (
    'joint_trajectory_controller/JointTrajectoryController',
    'ur_controllers/ScaledJointTrajectoryController',
)
MOTION_INTERFACES = ('position', 'velocity', 'acceleration', 'effort')
MOCK_PLUGINS = ('mock_components/', 'fake_components/')
# ur_dashboard_msgs constants: RobotMode.RUNNING; SafetyMode.NORMAL, REDUCED.
UR_ROBOT_RUNNING = 7
UR_SAFE_MODES = (1, 2)
UR_ROBOT_MODES = {-1: 'NO_CONTROLLER', 0: 'DISCONNECTED', 1: 'CONFIRM_SAFETY', 2: 'BOOTING', 3: 'POWER_OFF',
                  4: 'POWER_ON', 5: 'IDLE', 6: 'BACKDRIVE', 7: 'RUNNING', 8: 'UPDATING_FIRMWARE'}
UR_SAFETY_MODES = {1: 'NORMAL', 2: 'REDUCED', 3: 'PROTECTIVE_STOP', 4: 'RECOVERY', 5: 'SAFEGUARD_STOP',
                   6: 'SYSTEM_EMERGENCY_STOP', 7: 'ROBOT_EMERGENCY_STOP', 8: 'VIOLATION', 9: 'FAULT',
                   10: 'VALIDATE_JOINT_ID', 11: 'UNDEFINED_SAFETY_MODE',
                   12: 'AUTOMATIC_MODE_SAFEGUARD_STOP', 13: 'SYSTEM_THREE_POSITION_ENABLING_STOP'}
PRISMATIC_TOLERANCE = 0.001  # m: another joint (a gripper) may have moved this far since planning


class Controller(NamedTuple):
    name: str
    type: str
    state: str
    claimed_interfaces: Tuple[str, ...]
    required_command_interfaces: Tuple[str, ...] = ()


def _joints_of(interfaces: Sequence[str]) -> set:
    """The joints among interface names like 'elbow_joint/position'."""
    out = set()
    for interface in interfaces:
        joint, _, kind = interface.rpartition('/')
        if joint and kind in MOTION_INTERFACES:
            out.add(joint)
    return out


def select_controller(controllers: Sequence[Controller], joints: Sequence[str]
                      ) -> Tuple[Optional[Controller], str]:
    """The one active, supported controller that commands exactly ``joints``, or None and why."""
    wanted = set(joints)
    active = [c for c in controllers if c.state == 'active']
    matching = [c for c in active
                if c.type in SUPPORTED_CONTROLLERS and _joints_of(c.claimed_interfaces) == wanted]
    if len(matching) == 1:
        return matching[0], ''
    if matching:
        return None, ('several active controllers command these joints: '
                      + ', '.join(sorted(c.name for c in matching)))
    for controller in active:
        claimed = _joints_of(controller.claimed_interfaces)
        if claimed & wanted:
            if controller.type not in SUPPORTED_CONTROLLERS:
                return None, f'the active controller {controller.name} ({controller.type}) is not supported'
            return None, (f'the active controller {controller.name} commands other joints than the '
                          "robot file's")
    idle = sorted(c.name for c in controllers
                  if c.type in SUPPORTED_CONTROLLERS and _joints_of(c.required_command_interfaces) == wanted)
    detail = f' ({", ".join(idle)}: not active)' if idle else ''
    return None, f'no active trajectory controller commands these joints{detail}'


def hardware_plugins(components: Sequence[Tuple[str, Sequence[str]]], joints: Sequence[str]) -> List[str]:
    """The plugin names of the components (plugin, command interfaces) that drive any of ``joints``."""
    wanted = set(joints)
    return sorted({plugin for plugin, interfaces in components if _joints_of(interfaces) & wanted})


def is_mock(plugins: Sequence[str]) -> bool:
    """True only when every plugin driving the joints is ros2_control's mock. Anything else is
    treated as a robot that may be real (a simulator too)."""
    return bool(plugins) and all(p.startswith(MOCK_PLUGINS) for p in plugins)


def is_ur(controller_type: str, plugins: Sequence[str]) -> bool:
    return controller_type.startswith('ur_controllers/') or any(p.startswith('ur_robot_driver/') for p in plugins)


def ur_problem(program_running: Optional[bool], robot_mode: Optional[int],
               safety_mode: Optional[int]) -> Optional[str]:
    """For a UR that is not the mock: its status topics must all say that it can move."""
    if program_running is None:
        return 'UR: robot_program_running has not been received'
    if robot_mode is None:
        return 'UR: robot_mode has not been received (needs ur_dashboard_msgs)'
    if safety_mode is None:
        return 'UR: safety_mode has not been received (needs ur_dashboard_msgs)'
    if not program_running:
        return 'UR: the External Control program is not running on the robot'
    if robot_mode != UR_ROBOT_RUNNING:
        return f'UR: robot mode is {UR_ROBOT_MODES.get(robot_mode, robot_mode)}, not RUNNING'
    if safety_mode not in UR_SAFE_MODES:
        return f'UR: safety mode is {UR_SAFETY_MODES.get(safety_mode, safety_mode)}'
    return None


class JointMonitor:
    """The latest value of every joint, when it arrived, and a short history to see motion."""

    def __init__(self, window: float):
        self.window = window
        self.positions: Dict[str, float] = {}
        self.velocities: Dict[str, float] = {}
        self._stamps: Dict[str, float] = {}
        self._history: Dict[str, Deque[Tuple[float, float]]] = {}

    def add(self, now: float, names: Sequence[str], positions: Sequence[float],
            velocities: Sequence[float] = ()) -> None:
        for index, name in enumerate(names):
            if index >= len(positions):
                break
            self.positions[name] = positions[index]
            self._stamps[name] = now
            if index < len(velocities):
                self.velocities[name] = velocities[index]
            else:
                self.velocities.pop(name, None)
            history = self._history.setdefault(name, deque())
            # What happened in a gap, or beside a value that is not a number, is not known.
            if history and now - history[-1][0] > self.window:
                history.clear()
            if not math.isfinite(positions[index]):
                history.clear()
                continue
            history.append((now, positions[index]))
            # Keep one sample older than the window, to measure over the whole window.
            while len(history) > 2 and now - history[1][0] >= self.window:
                history.popleft()

    def fresh(self, now: float, joints: Sequence[str], max_age: float) -> Optional[str]:
        for name in joints:
            if name not in self._stamps:
                return f"no joint state received for '{name}'"
            if now - self._stamps[name] > max_age:
                return f"the joint state of '{name}' is {now - self._stamps[name]:.1f} s old"
            if not math.isfinite(self.positions[name]):
                return f"the joint state of '{name}' is not a number"
        return None

    def still(self, joints: Sequence[str], limit: float) -> Optional[str]:
        """``limit`` in rad/s (m/s): for the reported velocity and the change of position."""
        for name in joints:
            history = self._history.get(name)
            if (not history or history[-1][0] - history[0][0] < self.window * 0.8
                    or len({stamp for stamp, _ in history}) < 3):
                return 'not enough joint states yet to see that the robot stands still'
            values = [value for _, value in history]
            moved = (max(values) - min(values)) / (history[-1][0] - history[0][0])
            velocity = self.velocities.get(name, 0.0)
            if moved > limit or (math.isfinite(velocity) and abs(velocity) > limit):
                return f"the robot is moving ('{name}')"
        return None


def start_distance(first_positions: Sequence[float], joint_names: Sequence[str],
                   current: Dict[str, float]) -> Tuple[Optional[float], str]:
    """The largest difference between the current joints and a trajectory's start, and the joint."""
    worst, name_of_worst = 0.0, ''
    for name, planned in zip(joint_names, first_positions):
        value = current.get(name)
        if value is None or not math.isfinite(value) or not math.isfinite(planned):
            return None, name
        if abs(value - planned) >= worst:
            worst, name_of_worst = abs(value - planned), name
    return worst, name_of_worst


def moved_other_joints(planned: Dict[str, float], trajectory_joints: Sequence[str],
                       current: Dict[str, float], tolerance: float,
                       prismatic: Sequence[str] = ()) -> Optional[str]:
    """Joints outside the trajectory (a gripper, another arm) that are no longer where the planner
    saw them. A joint nobody publishes is skipped: the planner used its initial value."""
    for name, value in planned.items():
        if name in trajectory_joints or name not in current:
            continue
        limit = min(tolerance, PRISMATIC_TOLERANCE) if name in prismatic else tolerance
        if not abs(current[name] - value) <= limit:  # also refuses NaN
            return (f"'{name}', which the plan does not move, was at {value:.4f} when planned and is "
                    f'at {current[name]:.4f} now')
    return None


def check_motion(positions: Sequence[Sequence[float]], velocities: Sequence[Sequence[float]],
                 joint_count: int, still_velocity: float) -> Optional[str]:
    """The values of a trajectory: complete, finite, and starting at rest."""
    for kind, rows in (('position', positions), ('velocity', velocities)):
        for number, row in enumerate(rows):
            if len(row) != joint_count:
                return f'state {number} has {len(row)} {kind} values for {joint_count} joints'
            if not all(math.isfinite(value) for value in row):
                return f'state {number} has a {kind} value that is not a number'
    if velocities and any(abs(value) > still_velocity for value in velocities[0]):
        return 'the trajectory does not start at rest'
    return None
