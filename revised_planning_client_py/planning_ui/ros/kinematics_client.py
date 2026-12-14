"""Asynchronous client of the kinematics service (tesseract_planning_kinematics).

Every call takes ``done(result, error)``; it runs on the ROS executor thread, so the UI layer posts
it to its own thread. Results are domain types (ik_choice.Solution, dataclasses below).
"""

from collections import deque
from dataclasses import dataclass, field
import threading
import time
from typing import Callable, Dict, Optional, Sequence, Tuple

from geometry_msgs.msg import Pose as PoseMsg
from tesseract_planning_kinematics_msgs.srv import (
    CheckTrajectory, ComputeFK, ComputeIK, GetKinematicsInfo, GetLinkVisuals, ResolveProfiles)

from revised_planning_client_py.planning_ui.ik_choice import Contact, Solution
from revised_planning_client_py.planning_ui.model import Pose

Done = Callable[[object, Optional[str]], None]
TIMEOUT = 4.0       # s to wait for a reply
ATTEMPTS = 3
CHECK_TIMEOUT = 60.0  # s for a trajectory check, which can take long with short segments; asked once
CHECK_PERIOD = 0.5  # s between looks for late replies
MAX_IN_FLIGHT = 8   # unanswered requests per service: its queue holds 10 and drops the rest


@dataclass(frozen=True)
class GroupInfo:
    name: str
    joint_names: Tuple[str, ...]
    lower_limits: Tuple[float, ...]
    upper_limits: Tuple[float, ...]
    base_link: str
    tip_links: Tuple[str, ...]
    active_links: Tuple[str, ...]
    ik_solvers: Tuple[str, ...]
    default_ik_solver: str
    named_states: Dict[str, Dict[str, float]] = field(default_factory=dict)

    @property
    def has_ik(self) -> bool:
        return bool(self.ik_solvers)


@dataclass(frozen=True)
class EnvironmentInfo:
    environment_id: str
    revision: int
    root_link: str
    groups: Tuple[GroupInfo, ...]

    def group(self, name: str) -> GroupInfo:
        for group in self.groups:
            if group.name == name:
                return group
        raise KeyError(name)


@dataclass(frozen=True)
class FKResult:
    tcp_pose: Pose
    link_names: Tuple[str, ...]
    link_poses: Tuple[Pose, ...]
    in_collision: bool
    contacts: Tuple[Contact, ...]


@dataclass(frozen=True)
class IKResult:
    ik_solver: str
    joint_names: Tuple[str, ...]
    solutions: Tuple[Solution, ...]
    closest_to_seed: int


@dataclass(frozen=True)
class Visual:
    link_name: str
    kind: int        # LinkVisual.MESH, BOX, CYLINDER, SPHERE
    origin: Pose
    mesh_path: str
    dimensions: Tuple[float, float, float]


def pose_from_msg(msg: PoseMsg) -> Pose:
    return Pose((msg.position.x, msg.position.y, msg.position.z),
                (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w))


def pose_to_msg(pose: Pose) -> PoseMsg:
    msg = PoseMsg()
    msg.position.x, msg.position.y, msg.position.z = (float(v) for v in pose.position)
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = (
        float(v) for v in pose.normalized().orientation)
    return msg


def _contacts(msgs) -> Tuple[Contact, ...]:
    return tuple(Contact(c.link_a, c.link_b, c.distance) for c in msgs)


class KinematicsClient:
    """``run(function)`` starts a request on the executor thread (rclpy clients are not safe to
    call from another thread: a reply can be lost).

    At most ``MAX_IN_FLIGHT`` requests per service wait for a reply, the rest wait here. A reply
    that has not come after ``TIMEOUT`` is asked for again (every query only reads), so ``done``
    is always called: with an error after ``ATTEMPTS`` tries."""

    def __init__(self, node, namespace: str = '/planning_kinematics', run=None):
        self._node = node
        self._run = run or (lambda function: function())
        self._info = node.create_client(GetKinematicsInfo, f'{namespace}/get_kinematics_info')
        self._fk = node.create_client(ComputeFK, f'{namespace}/compute_fk')
        self._ik = node.create_client(ComputeIK, f'{namespace}/compute_ik')
        self._visuals = node.create_client(GetLinkVisuals, f'{namespace}/get_link_visuals')
        self._profiles = node.create_client(ResolveProfiles, f'{namespace}/resolve_profiles')
        self._check = node.create_client(CheckTrajectory, f'{namespace}/check_trajectory')
        self.namespace = namespace
        self._waiting = {}  # future -> (deadline, client, request, convert, done, attempt)
        self._held = {}     # client -> requests not sent yet
        self._in_flight = {}  # client -> number of requests sent or being sent
        self._lock = threading.Lock()
        node.create_timer(CHECK_PERIOD, self._expire)

    def ready(self) -> bool:
        return self._info.service_is_ready()

    def _call(self, client, request, convert, done: Done, attempt: int = 1, timeout: Optional[float] = None,
              attempts: Optional[int] = None) -> None:
        timeout = TIMEOUT if timeout is None else timeout
        attempts = ATTEMPTS if attempts is None else attempts
        if not client.service_is_ready():
            done(None, f'the kinematics service {client.srv_name} is not available')
            return

        def finished(future):
            with self._lock:
                if self._waiting.pop(future, None) is None:
                    return  # given up: it was asked for again
            self._free(client)
            try:
                response = future.result()
            except Exception as error:  # noqa: BLE001
                done(None, str(error))
                return
            if not response.success:
                done(None, response.message or 'kinematics request failed')
                return
            try:
                done(convert(response), None)
            except Exception as error:  # noqa: BLE001
                done(None, f'bad kinematics response: {error}')

        def send():
            future = client.call_async(request)
            with self._lock:
                self._waiting[future] = (time.monotonic() + timeout, client, request, convert, done, attempt,
                                         timeout, attempts)
            future.add_done_callback(finished)

        with self._lock:
            if self._in_flight.get(client, 0) >= MAX_IN_FLIGHT:
                self._held.setdefault(client, deque()).append(send)
                return
            self._in_flight[client] = self._in_flight.get(client, 0) + 1
        self._run(send)

    def _free(self, client) -> None:
        """A request is over: its place goes to the next one held back."""
        with self._lock:
            held = self._held.get(client)
            if not held:
                self._in_flight[client] -= 1
                return
            send = held.popleft()
        self._run(send)

    def _expire(self) -> None:
        now = time.monotonic()
        with self._lock:
            late = [(future, entry) for future, entry in self._waiting.items() if now >= entry[0]]
            for future, _ in late:
                del self._waiting[future]
        for future, (_, client, request, convert, done, attempt, timeout, attempts) in late:
            client.remove_pending_request(future)
            self._free(client)
            if attempt < attempts:
                self._node.get_logger().warning(f'no reply from {client.srv_name}: asking again')
                self._call(client, request, convert, done, attempt + 1, timeout, attempts)
            else:
                done(None, f'no reply from {client.srv_name} after {attempts} tries')

    def info(self, done: Done) -> None:
        def convert(r):
            groups = []
            for g in r.groups:
                groups.append(GroupInfo(
                    g.name, tuple(g.joint_names), tuple(g.lower_limits), tuple(g.upper_limits),
                    g.base_link, tuple(g.tip_links), tuple(g.active_links), tuple(g.ik_solvers),
                    g.default_ik_solver,
                    {s.name: dict(zip(s.joint_names, s.positions)) for s in g.named_states}))
            return EnvironmentInfo(r.environment_id, r.revision, r.root_link, tuple(groups))
        self._call(self._info, GetKinematicsInfo.Request(), convert, done)

    def fk(self, group: str, joint_names: Sequence[str], positions: Sequence[float], done: Done,
           working_frame: str = '', tcp_frame: str = '', check_collision: bool = True,
           contact_distance: float = 0.05, link_poses: bool = False, all_links: bool = False) -> None:
        request = ComputeFK.Request(
            group=group, joint_names=list(joint_names), positions=[float(v) for v in positions],
            working_frame=working_frame, tcp_frame=tcp_frame, check_collision=check_collision,
            contact_distance=contact_distance, return_link_poses=link_poses, all_links=all_links)

        def convert(r):
            return FKResult(pose_from_msg(r.tcp_pose), tuple(r.link_names),
                            tuple(pose_from_msg(p) for p in r.link_poses), r.in_collision,
                            _contacts(r.contacts))
        self._call(self._fk, request, convert, done)

    def ik(self, group: str, pose: Pose, done: Done, ik_solver: str = '', seed: Sequence[float] = (),
           working_frame: str = '', tcp_frame: str = '', contact_distance: float = 0.05,
           include_redundant: bool = True) -> None:
        request = ComputeIK.Request(
            group=group, ik_solver=ik_solver, working_frame=working_frame, tcp_frame=tcp_frame,
            pose=pose_to_msg(pose), seed=[float(v) for v in seed], include_redundant=include_redundant,
            check_collision=True, contact_distance=contact_distance)

        def convert(r):
            solutions = tuple(
                Solution(tuple(s.positions), s.within_limits, s.redundant, s.source_index,
                         s.in_collision, _contacts(s.contacts))
                for s in r.solutions)
            return IKResult(r.ik_solver, tuple(r.joint_names), solutions, r.closest_to_seed)
        self._call(self._ik, request, convert, done)

    def resolve_profiles(self, profiles, done: Done) -> None:
        """The effective settings of a ProfileDictionary, by the server's converters."""
        if not self._profiles.service_is_ready():
            done(None, 'the kinematics service cannot resolve profiles: recreate it from the current '
                       'server image')
            return
        self._call(self._profiles, ResolveProfiles.Request(profiles=profiles), lambda r: r.effective, done)

    def check_trajectory(self, group: str, joint_names: Sequence[str], states: Sequence[Sequence[float]],
                         profile, done: Done) -> None:
        """Tesseract's checkTrajectory with a ContactCheckProfile message; ``done`` gets the response."""
        if not self._check.service_is_ready():
            done(None, 'the kinematics service cannot check trajectories: recreate it from the current '
                       'server image')
            return
        request = CheckTrajectory.Request(group=group, joint_names=list(joint_names), profile=profile,
                                          positions=[float(v) for state in states for v in state])
        self._call(self._check, request, lambda r: r, done, timeout=CHECK_TIMEOUT, attempts=1)

    def visuals(self, link_names: Sequence[str], done: Done) -> None:
        def convert(r):
            return tuple(Visual(v.link_name, v.type, pose_from_msg(v.origin), v.mesh_path,
                                tuple(v.dimensions)) for v in r.visuals)
        self._call(self._visuals, GetLinkVisuals.Request(link_names=list(link_names)), convert, done)
