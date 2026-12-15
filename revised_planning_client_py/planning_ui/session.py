"""The editing session: program, selection, previews and planning, between the window and ROS.

All methods run on the UI thread. ROS callbacks (joint states, service replies, marker feedback)
arrive on the executor thread and are handed to ``post``, which must run them on the UI thread.
The window listens through ``listener(event)``; events: 'environment', 'program', 'selection',
'preview', 'plan', 'planning' (started, progressed or ended: see ``planning``), 'profiles',
'status', 'joints', 'execution', 'executed', 'send', 'sent'.
"""

import time
from dataclasses import dataclass, field, replace
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from tesseract_msgs.msg import Joint
from tesseract_msgs.srv import GetEnvironmentInformation

from revised_planning_client_py import scene_commands
from revised_planning_client_py.planning_ui import (
    execution, ik_choice, plan_check, plan_match, planner_help, scene_objects, sending)
from revised_planning_client_py.planning_ui.model import (
    CartesianTarget, JointTarget, Move, NO_TOLERANCE, Pose, Program)
from revised_planning_client_py.planning_ui.plan_history import (
    JointLimit, PlanHistory, PlanInput, PlanRecord, PlanView)
from revised_planning_client_py.planning_ui.profile_workspace import ProfileWorkspace
from revised_planning_client_py.planning_ui.ros import ghosts as ghost_colors
from revised_planning_client_py.planning_ui.ros import messages, program_loader
from revised_planning_client_py.planning_ui.ros.environment_client import EnvironmentClient, SceneStamp
from revised_planning_client_py.planning_ui.ros.executor_client import (
    ExecutorClient, trajectory_message)
from revised_planning_client_py.planning_ui.ros.ghosts import GhostPublisher
from revised_planning_client_py.planning_ui.ros.joint_state_reader import JointStateReader
from revised_planning_client_py.planning_ui.ros.kinematics_client import EnvironmentInfo, KinematicsClient
from revised_planning_client_py.planning_ui.ros.planner_client import PlannerClient, PlanResult
from revised_planning_client_py.planning_ui.ros.trajectory_sender import TrajectorySender, full_name
from revised_planning_client_py.planning_ui.ros.waypoint_markers import WaypointMarkers
from revised_planning_client_py.profiles import check_profile_names, profile_dictionary

CONTACT_DISTANCE = 0.05  # m: report pairs closer than this
STATIC_DISTANCE = 0.2    # m: look this far for pairs that no pose moves apart (margins matter there)
DRAG_PERIOD = 0.1        # s between looks for a dragged pose to preview
FK_TIMEOUT = 20.0        # s to wait for the tool poses of a plan
EXECUTOR_LOST = 5.0      # s without the executor, or with it idle, before a result is given up
JOINTS_PERIOD = 0.1      # s between readings of the joint states
GHOST_PREVIEW = 'preview'
GHOST_PLANNED = 'planned'
GHOST_CONTACT = 'contact'


def joint_limits(joints) -> Dict[str, JointLimit]:
    """The limits of the moving joints of a GetEnvironmentInformation reply."""
    moving = (Joint.REVOLUTE, Joint.CONTINUOUS, Joint.PRISMATIC)
    return {j.name: JointLimit(j.limits.lower, j.limits.upper, j.limits.velocity, j.limits.acceleration,
                               j.type == Joint.PRISMATIC)
            for j in joints if j.type in moving and not j.limits.empty}


@dataclass
class PlanCheck:
    """One run of the trajectory check on a plan."""

    settings: plan_check.CheckSettings
    joint_names: Tuple[str, ...]        # of the contacts' states
    response: object = None             # CheckTrajectory.Response
    error: str = ''
    stamp: Optional[SceneStamp] = None  # the planning server's scene when it was run


@dataclass
class Preview:
    """What the window shows for the selected waypoint."""

    index: int
    kind: str                                    # 'cartesian' or 'joint'
    joint_names: Tuple[str, ...] = ()
    solutions: Tuple[ik_choice.Solution, ...] = ()
    configurations: List[ik_choice.Configuration] = field(default_factory=list)
    shown: Optional[int] = None                  # solution index on the ghost
    warnings: List[str] = field(default_factory=list)
    tcp_pose: Optional[Pose] = None              # joint targets: FK
    in_collision: bool = False
    closest: Optional[ik_choice.Contact] = None
    error: str = ''


class Session:
    """Front-end independent. The front end supplies how waypoints and ghost robots are drawn:

    * ``markers_factory(node, on_drag, on_select)`` returns an object with
      ``update(frame, poses, cartesian, labels, selected)``; it calls ``on_drag(index, pose, final)``
      and ``on_select(index)`` from any thread. Default: RViz interactive markers.
    * ``ghosts`` has ``set_visuals(visuals, frame)``, ``show(namespace, link_names, link_poses,
      color)``, ``clear(namespace)``, ``clear_all()``. Default: RViz MarkerArray.
    """

    def __init__(self, node, post: Callable[[Callable[[], None]], None], listener: Callable[[str], None],
                 run: Optional[Callable[[Callable[[], None]], None]] = None,
                 kinematics_namespace: str = '/planning_kinematics', markers_factory=None, ghosts=None,
                 executor_name: str = 'trajectory_executor', send_trajectory_topic: str = '', **planner_args):
        """``post``: run on the UI thread. ``run``: run on the ROS executor thread (requests)."""
        self._node = node
        self._post = post
        self._listener = listener
        self.kinematics = KinematicsClient(node, kinematics_namespace, run)
        self.planner = PlannerClient(node, run=run, **planner_args)
        self.server_environment = EnvironmentClient(
            node, planner_args.get('monitor_namespace', 'revised_planning_server'), run)
        self.ghosts = ghosts if ghosts is not None else GhostPublisher(node)
        self.markers = (markers_factory or WaypointMarkers)(node, self._drag_from_ros, self._select_from_ros)
        self._joint_reader = JointStateReader(node.get_name())
        node.create_timer(JOINTS_PERIOD, self._read_joints)

        self.environment: Optional[EnvironmentInfo] = None
        self.joint_limits: Dict[str, JointLimit] = {}        # as loaded on the planning server
        self.scene_stamp: Optional[SceneStamp] = None        # of the planning server now
        self._stamp_pending = False
        self.executor = ExecutorClient(node, executor_name, run)
        self.execution: Optional[execution.Execution] = None  # the motion this UI asked for
        self.execution_outcome: Tuple[str, str] = ('', '')   # succeeded/canceled/failed, text
        self.sender = TrajectorySender(node, run, reserved=[
            planner_args.get('workbench_topic', '/tesseract_joint_trajectory_workbench')])
        self.sender.set_topic(send_trajectory_topic)
        self.sending: Optional[int] = None                   # number of the plan being sent
        self.send_outcome: Tuple[str, str] = ('', '')        # sent/unconfirmed/refused, text
        self.last_sent = ''                                  # what was last published, when
        self._limits_wanted = True
        self._limits_pending = False
        self.scene_objects: Tuple[scene_objects.SceneObject, ...] = ()
        self.link_names: Tuple[str, ...] = ()               # every link of the environment
        self.scene_busy = False                              # a scene change is unanswered
        self.objects_stamp: Optional[SceneStamp] = None      # the scene the object list shows
        self._objects_loading = False
        self._objects_wanted = True
        self._scene_epoch = 0                                # grows with every change sent
        self.server_ids: Tuple[str, ...] = ()                # of the planning server last seen
        self.program = Program()
        self.selected: Optional[int] = None
        self.preview: Optional[Preview] = None
        self.history = PlanHistory()
        self.shown_plan: Optional[PlanRecord] = None
        self.profiles = ProfileWorkspace(lambda: self.program, self.kinematics.resolve_profiles, post,
                                         self._profiles_changed)
        self._profile_names_seen: Tuple[str, ...] = ()
        self._revision = 0                                   # of the program and its settings
        self._program_revision = 0                           # of the waypoints and program settings
        self._saved_revision = 0                             # ... when last saved or opened
        self.load_report: List[str] = []                     # about the program last opened
        self.planning = ''                                   # '', 'planning' or 'cancelling'
        self.planning_stage = ''
        self.planning_since = 0.0
        self.plan_outcome: Tuple[str, str] = ('', '')        # planned/failed/cancelled/stale, text
        self.status = 'connecting to the kinematics service…'
        self.saved_name = ''
        self.joints: Dict[str, float] = {}
        self._joint_times: Dict[str, float] = {}             # when each joint was last published
        self._previews: Dict[int, Tuple[float, ...]] = {}   # move -> joint pose shown (reference)
        self._joint_tcp: Dict[int, Pose] = {}               # joint moves -> FK pose for the marker
        self._static_epoch = 0                               # grows each time they are learned
        self.static_contacts: Dict[frozenset, float] = {}    # those pairs -> their distance (m)
        self._request = 0                                    # newest preview request
        self._pending_drag = None
        self._dragging = False
        self._preview_busy = False                           # a preview request is unanswered
        self._preview_waiting = False                        # ... and a newer one is wanted
        self._info_pending = False
        node.create_timer(1.0, lambda: self._post(self._poll_environment))
        node.create_timer(DRAG_PERIOD, lambda: self._post(self._flush_drag))
        node.create_timer(1.0, lambda: self._post(self._watch_execution))

    # ------------------------------------------------------------------
    # Environment (from the planning server, via the kinematics service)
    # ------------------------------------------------------------------

    @property
    def group(self):
        if self.environment is None or not self.program.group:
            return None
        return self.environment.group(self.program.group)

    def ik_groups(self) -> List[str]:
        return [g.name for g in self.environment.groups if g.has_ik] if self.environment else []

    def _load_joint_limits(self) -> None:
        if self._limits_pending or not self.server_environment.ready():
            return
        self._limits_pending = True
        self.server_environment.info(
            GetEnvironmentInformation.Request.JOINT_LIST,
            lambda response, error: self._post(lambda: self._joint_limits_reply(response, error)))

    def _joint_limits_reply(self, response, error) -> None:
        self._limits_pending = False
        if error:
            return  # asked again at the next look at the environment
        self._limits_wanted = False
        self.joint_limits = joint_limits(response.joints)

    def _read_stamp(self) -> None:
        if self._stamp_pending:
            return
        if not self.server_environment.ready():
            self.scene_stamp = None
            return
        self._stamp_pending = True
        epoch = self._scene_epoch

        def reply(stamp, _error):
            if epoch != self._scene_epoch:
                return  # asked before a change of this page: it may show the scene before it
            self._stamp_pending = False
            self.scene_stamp = stamp
            if stamp is not None:
                self.server_ids = stamp.server
                if stamp != self.objects_stamp:
                    self._load_scene_objects()
        self.server_environment.stamp(lambda stamp, error: self._post(lambda: reply(stamp, error)))

    def _poll_environment(self) -> None:
        self._read_stamp()
        if self._objects_wanted:
            self._load_scene_objects()
        if self._limits_wanted:
            self._load_joint_limits()
        if not self.kinematics.ready():
            if self.environment is not None:
                self._say('the kinematics service is gone: previews stopped')
            return
        if self._info_pending:
            return
        self._info_pending = True
        self.kinematics.info(lambda info, error: self._post(lambda: self._environment_reply(info, error)))

    def _environment_reply(self, info: Optional[EnvironmentInfo], error: Optional[str]) -> None:
        self._info_pending = False
        if error:
            if self.environment is None:
                self._say(error)
            return
        old = self.environment
        self.environment = info
        if old is None or (old.environment_id, old.revision) != (info.environment_id, info.revision):
            self._limits_wanted = True
            self._load_joint_limits()
            self._load_scene_objects()
        if old is not None and old.environment_id == info.environment_id and \
                {g.name for g in old.groups} == {g.name for g in info.groups} and old.revision == info.revision:
            return
        robot_changed = old is None or old.environment_id != info.environment_id or \
            [g.joint_names for g in old.groups] != [g.joint_names for g in info.groups]
        if robot_changed:
            if old is not None and self.program.moves:
                self._say(f"the planning server now runs '{info.environment_id}': program cleared")
                self.program = Program()
                self.selected = None
            groups = self.ik_groups()
            if not groups:
                self._say(f"'{info.environment_id}' has no group with IK")
                return
            if self.program.group not in groups:
                self.program.group = groups[0]
            self._load_visuals()
            self._say(f"connected: '{info.environment_id}', group '{self.program.group}'")
        else:
            self._say(f'the scene changed (revision {info.revision}): previews updated')
            self._load_visuals()  # an attached object belongs to the moving links
        self._listener('environment')
        self._refresh_all()

    def set_group(self, name: str) -> None:
        if name == self.program.group:
            return
        if self.program.moves:
            self.program = Program(pipeline=self.program.pipeline, profiles_file=self.program.profiles_file)
            self.selected = None
            self._say('group changed: program cleared')
        self.program.group = name
        self.program.ik_solver = ''
        self._load_visuals()
        self._listener('program')
        self._refresh_all()

    def _load_visuals(self) -> None:
        group = self.group
        if group is None:
            return
        self.kinematics.visuals(group.active_links, lambda visuals, error: self._post(
            lambda: self._visuals_reply(visuals, error)))

    def _visuals_reply(self, visuals, error) -> None:
        if error:
            self._say(f'no ghost robot: {error}')
            return
        self.ghosts.set_visuals(visuals, self.environment.root_link)
        self._learn_static_pairs()
        self._refresh_preview()

    def _learn_static_pairs(self) -> None:
        """FK at several joint states: pairs equally close in all of them are never news.

        Learned anew each time (another group, a changed scene): nothing is kept from before."""
        self._static_epoch += 1
        epoch = self._static_epoch
        self._set_static({})
        group = self.group
        start = self.current_positions()
        if group is None or start is None:
            return
        states = ik_choice.probe_states(start, group.lower_limits, group.upper_limits)
        samples: Dict[int, Tuple[ik_choice.Contact, ...]] = {}

        def reply(number, fk, error):
            if epoch != self._static_epoch or error:
                return  # outdated, or a sample is missing: then no pair counts as static
            samples[number] = fk.contacts
            if len(samples) == len(states):
                self._set_static(ik_choice.static_pairs([samples[i] for i in range(len(states))]))
                self._refresh_preview()

        for number, positions in enumerate(states):
            self.kinematics.fk(group.name, group.joint_names, positions,
                               lambda fk, e, number=number: self._post(lambda: reply(number, fk, e)),
                               contact_distance=STATIC_DISTANCE)

    def _set_static(self, pairs: Dict[frozenset, float]) -> None:
        if pairs == self.static_contacts:
            return
        self.static_contacts = pairs
        self._listener('profiles')  # pair_margins rows and margin warnings use them

    # ------------------------------------------------------------------
    # Joint states
    # ------------------------------------------------------------------

    def _read_joints(self) -> None:
        values = self._joint_reader.take()
        if values:
            self._post(lambda: self._joints(values))

    def _joints(self, values: Dict[str, float]) -> None:
        first = not self.joints
        self.joints.update(values)
        self._joint_times.update(dict.fromkeys(values, time.monotonic()))
        if first:
            self._learn_static_pairs()
            self._listener('joints')

    def current_positions(self) -> Optional[List[float]]:
        group = self.group
        if group is None or any(name not in self.joints for name in group.joint_names):
            return None
        return [self.joints[name] for name in group.joint_names]

    # ------------------------------------------------------------------
    # Editing
    # ------------------------------------------------------------------

    def _changed(self, selected: Optional[int], keep_before: Optional[int] = 0) -> None:
        self._profile_names_seen = (self.program.profile,) + tuple(m.profile for m in self.program.moves)
        """After any change. Previews are stored by move number and depend on the solver, the
        pipeline and the moves before them: those of moves ``keep_before`` and later are dropped
        (0: all, None: none)."""
        self._drop_previews_from(keep_before)
        self.selected = selected
        self._program_revision += 1
        self._outdate_plans()
        self.shown_plan = None  # the plan shown described the program before the change
        self.ghosts.clear(GHOST_PLANNED)
        self._listener('program')
        self._refresh_all()

    def _outdate_plans(self) -> None:
        self._revision += 1
        self.history.outdate_all()

    def _profiles_changed(self) -> None:
        names = (self.program.profile,) + tuple(move.profile for move in self.program.moves)
        if names != self._profile_names_seen:
            self._program_revision += 1  # an edit gave a waypoint a new profile name
            self._profile_names_seen = names
        self._outdate_plans()  # the plan shown stays: it is what the settings are tuned against
        self._listener('profiles')
        self._listener('plan')

    @property
    def plan_view(self) -> Optional[PlanView]:
        """The result of the plan shown, if the program is still the one it was made from."""
        shown = self.shown_plan
        return shown.view if shown is not None and shown.current else None

    def add_current_tool_pose(self) -> None:
        """A Cartesian waypoint at the TCP pose of the arm now (or of the selected waypoint)."""
        reference = self._reference_for(None if self.selected is None else self.selected + 1)
        if reference is None:
            self._say('no joint state yet: cannot read the tool pose')
            return
        group = self.group

        def reply(fk, error):
            if error:
                self._say(error)
                return
            move = Move(CartesianTarget(fk.tcp_pose), profile=self._default_profile())
            self._changed(self.program.add(move, self.selected))
        self.kinematics.fk(group.name, group.joint_names, reference,
                           lambda fk, error: self._post(lambda: reply(fk, error)),
                           self.program.working_frame, self.program.tcp_frame, check_collision=False)

    def add_joint_target(self, positions: Optional[Sequence[float]] = None, name: str = '') -> None:
        group = self.group
        if positions is None:
            positions = self.current_positions()
            if positions is None:
                self._say('no joint state yet')
                return
        move = Move(JointTarget(group.joint_names, tuple(positions)), profile=self._default_profile(), name=name)
        self._changed(self.program.add(move, self.selected))

    def add_named_pose(self, name: str) -> None:
        state = self.group.named_states[name]
        positions = [state.get(joint, self.joints.get(joint, 0.0)) for joint in self.group.joint_names]
        self.add_joint_target(positions, name)

    def _default_profile(self) -> str:
        if self.selected is not None:
            return self.program.moves[self.selected].profile
        return self.program.moves[-1].profile if self.program.moves else 'DEFAULT'

    def remove(self) -> None:
        if self.selected is None:
            return
        self.program.remove(self.selected)
        self._changed(min(self.selected, len(self.program.moves) - 1) if self.program.moves else None)

    def duplicate(self) -> None:
        if self.selected is not None:
            self._changed(self.program.duplicate(self.selected))

    def move_up(self) -> None:
        if self.selected is not None:
            self._changed(self.program.move_up(self.selected))

    def move_down(self) -> None:
        if self.selected is not None:
            self._changed(self.program.move_down(self.selected))

    def select(self, index: Optional[int]) -> None:
        if index == self.selected:
            return
        self.selected = index
        self._listener('selection')
        self._update_markers()
        self._refresh_preview()
        self._show_planned()

    def edit(self, **changes) -> None:
        """Change the selected move: move_type, profile, name, pose (Pose) or positions."""
        if self.selected is None:
            return
        move = self.program.moves[self.selected]
        target_edit = 'pose' in changes or 'positions' in changes
        if 'pose' in changes:
            if not move.is_cartesian:
                raise ValueError('a joint target has no pose; unpin it or add a Cartesian waypoint')
            move.target = replace(move.target, pose=changes.pop('pose').normalized())
        if 'positions' in changes:
            if move.is_cartesian:
                raise ValueError('a Cartesian target has no joint positions')
            move.target = replace(move.target, positions=tuple(changes.pop('positions')), pinned_from=None,
                                  pinned_tolerance=NO_TOLERANCE)
        for key, value in changes.items():
            setattr(move, key, value)
        if 'move_type' in changes:
            move.__post_init__()
        # A new target changes the previews of the moves after it (their reference).
        self._changed(self.selected, keep_before=self.selected if target_edit else None)

    def set_move_profile(self, move: Move, name: str) -> None:
        """Give the waypoint ``move``, selected or not, the move profile ``name``."""
        if any(other is move for other in self.program.moves):
            move.profile = name
            self._changed(self.selected, keep_before=None)

    def set_setting(self, **changes) -> None:
        """Program settings: pipeline, ik_solver, profiles_file, profile."""
        for key, value in changes.items():
            setattr(self.program, key, value)
        if 'pipeline' in changes:
            planner_help.pipeline(self.program.pipeline)
        self._changed(self.selected)

    def pin(self, solution_index: int) -> None:
        preview = self.preview
        if preview is None or preview.kind != 'cartesian' or self.selected != preview.index:
            return
        solution = preview.solutions[solution_index]
        self.program.pin(self.selected, preview.joint_names, solution.positions)
        self._say(planner_help.PINNED_HELP)
        self._changed(self.selected)

    def unpin(self) -> None:
        if self.selected is not None:
            self.program.unpin(self.selected)
            self._changed(self.selected)

    def show_solution(self, solution_index: int) -> None:
        preview = self.preview
        if preview is None or preview.kind != 'cartesian':
            return
        preview.shown = solution_index
        self._previews[preview.index] = preview.solutions[solution_index].positions
        self._ghost_for(preview.joint_names, preview.solutions[solution_index].positions,
                        preview.solutions[solution_index].in_collision)
        self._listener('preview')
        self._rematch()

    # ------------------------------------------------------------------
    # Markers
    # ------------------------------------------------------------------

    def _drag_from_ros(self, index: int, pose: Pose, final: bool) -> None:
        self._post(lambda: self._drag(index, pose, final))

    def _select_from_ros(self, index: int) -> None:
        self._post(lambda: self.select(index))

    def _drop_previews_from(self, index: Optional[int]) -> None:
        if index is not None:
            for stale in [k for k in self._previews if k >= index]:
                del self._previews[stale]

    def _drag(self, index: int, pose: Pose, final: bool) -> None:
        if index >= len(self.program.moves) or not self.program.moves[index].is_cartesian:
            return
        move = self.program.moves[index]
        move.target = replace(move.target, pose=pose.normalized())
        self._program_revision += 1
        self._dragging = not final
        self._outdate_plans()
        self.shown_plan = None
        if final:
            self._pending_drag = None
            self._drop_previews_from(index)
            self._listener('program')
            self._refresh_all(markers=False)
        else:
            self._pending_drag = index

    def _flush_drag(self) -> None:
        if self._pending_drag is None or self._preview_busy:
            return
        self._pending_drag = None
        self._listener('selection')
        self._refresh_preview()

    def _update_markers(self) -> None:
        if self.group is None:
            return
        poses = [m.target.pose if m.is_cartesian else self._joint_tcp.get(i)
                 for i, m in enumerate(self.program.moves)]
        frame = self.program.working_frame or self.group.base_link
        self.markers.update(frame, poses, [m.is_cartesian for m in self.program.moves],
                            self.program.labels(), self.selected)

    # ------------------------------------------------------------------
    # Previews
    # ------------------------------------------------------------------

    def _reference_for(self, index: Optional[int]) -> Optional[Sequence[float]]:
        """The joint pose before move ``index``: the previous waypoint's preview, else the arm now."""
        if index is not None:
            for previous in range(index - 1, -1, -1):
                move = self.program.moves[previous]
                if not move.is_cartesian:
                    return [move.target.as_dict()[n] for n in self.group.joint_names]
                if previous in self._previews:
                    return self._previews[previous]
        return self.current_positions()

    def _refresh_all(self, markers: bool = True) -> None:
        """FK of every joint target (marker poses), then the selected waypoint's preview."""
        group = self.group
        if group is None:
            return
        self._joint_tcp = {i: p for i, p in self._joint_tcp.items()
                           if i < len(self.program.moves) and not self.program.moves[i].is_cartesian}
        joint_moves = [i for i, m in enumerate(self.program.moves) if not m.is_cartesian]
        self._update_markers()
        for index in joint_moves:
            target = self.program.moves[index].target

            def reply(fk, error, index=index, target=target):
                if error or index >= len(self.program.moves) or self.program.moves[index].target != target:
                    return
                self._joint_tcp[index] = fk.tcp_pose
                self._update_markers()
            self.kinematics.fk(group.name, target.joint_names, target.positions,
                               lambda fk, error, reply=reply: self._post(lambda: reply(fk, error)),
                               self.program.working_frame, self.program.tcp_frame, check_collision=False)
        self._refresh_preview()

    def _refresh_preview(self) -> None:
        group = self.group
        self._request += 1
        request = self._request
        if group is None or self.selected is None or self.selected >= len(self.program.moves):
            self.preview = None
            self.ghosts.clear(GHOST_PREVIEW)
            self._listener('preview')
            return
        index = self.selected
        move = self.program.moves[index]
        if move.is_cartesian:
            self._previews.pop(index, None)  # until the reply: a plan must not compare with an old pose
        if self._preview_busy:
            # One at a time: sent faster than they are answered, requests pile up and time out.
            self._preview_waiting = True
            return
        self._preview_busy = True
        if move.is_cartesian:
            reference = self._reference_for(index)
            seed = planner_help.ik_seed_for(self.program.pipeline, self.current_positions() or [], reference)
            self.kinematics.ik(
                group.name, move.target.pose,
                lambda ik, error: self._post(lambda: self._ik_reply(request, index, reference, ik, error)),
                self.program.ik_solver, seed, self.program.working_frame, self.program.tcp_frame,
                CONTACT_DISTANCE,
                # While dragging without the +-2 pi copies: about 20 times faster.
                include_redundant=not self._dragging)
        else:
            target = move.target
            self.kinematics.fk(
                group.name, target.joint_names, target.positions,
                lambda fk, error: self._post(lambda: self._fk_reply(request, index, target, fk, error)),
                self.program.working_frame, self.program.tcp_frame, True, CONTACT_DISTANCE, True)

    def _preview_answered(self, request) -> bool:
        """False when the reply is outdated; the newest request is then sent."""
        self._preview_busy = False
        waiting, self._preview_waiting = self._preview_waiting, False
        if request == self._request or (self._dragging and waiting):
            if request != self._request:
                self._post(self._refresh_preview)  # after this answer is shown
            return True
        if waiting:
            self._refresh_preview()
        return False

    def _ik_reply(self, request, index, reference, ik, error) -> None:
        if not self._preview_answered(request):
            return
        if error:
            self.preview = Preview(index, 'cartesian', error=error)
            self.ghosts.clear(GHOST_PREVIEW)
            self._listener('preview')
            return
        configs = ik_choice.configurations(ik.solutions, reference, frozenset(self.static_contacts))
        free = sum(1 for c in configs if c.free_members)
        preview = Preview(index, 'cartesian', ik.joint_names, ik.solutions, configs)
        preview.warnings = planner_help.warnings_for(self.program.pipeline, free, len(configs))
        if configs:
            # The configuration nearest the previous pose: the most likely one for most planners.
            nearest = min(configs, key=lambda c: (bool(c.notes), ik_choice.joint_distance(
                ik.solutions[c.best].positions, reference) if reference is not None else 0.0))
            preview.shown = nearest.best
            self._previews[index] = ik.solutions[nearest.best].positions
            self._ghost_for(ik.joint_names, ik.solutions[nearest.best].positions,
                            ik.solutions[nearest.best].in_collision)
        else:
            self._previews.pop(index, None)
            self.ghosts.clear(GHOST_PREVIEW)
        self.preview = preview
        self._listener('preview')
        self._rematch()

    def _rematch(self) -> None:
        """Compare the plans of this program with the previews known now (a preview can arrive after
        the plan). Plans of an earlier program keep their comparison."""
        changed = False
        for record in self.history.records:
            if record.current and record.view.points:
                self._match(record)
                changed = True
        if changed:
            self._listener('plan')

    def _match(self, record: PlanRecord) -> None:
        view = record.view
        previews = [self._previews.get(i) if record.current else None for i in range(len(view.targets))]
        view.reached = plan_match.match(view.points, view.tcp, self.group.joint_names, view.targets, previews)

    def _fk_reply(self, request, index, target, fk, error) -> None:
        if not self._preview_answered(request):
            return
        if error:
            self.preview = Preview(index, 'joint', error=error)
            self._listener('preview')
            return
        self._joint_tcp[index] = fk.tcp_pose
        preview = Preview(index, 'joint', target.joint_names, tcp_pose=fk.tcp_pose, in_collision=fk.in_collision,
                          closest=ik_choice.closest_contact(fk.contacts, frozenset(self.static_contacts)))
        if fk.in_collision:
            preview.warnings.append('This joint pose is in collision: planning will fail here.')
        self._previews[index] = tuple(target.positions)
        self.ghosts.show(GHOST_PREVIEW, fk.link_names, fk.link_poses,
                         ghost_colors.RED if fk.in_collision else ghost_colors.GREEN)
        self.preview = preview
        self._update_markers()
        self._listener('preview')

    def _ghost_for(self, joint_names, positions, in_collision: bool, namespace: str = GHOST_PREVIEW,
                   color=None, done: Optional[Callable[[], None]] = None) -> None:
        group = self.group
        color = color or (ghost_colors.RED if in_collision else ghost_colors.GREEN)

        def reply(fk, error):
            # A reply can arrive after the plan it belongs to was dropped.
            if not error and not (namespace == GHOST_PLANNED and self.shown_plan is None):
                self.ghosts.show(namespace, fk.link_names, fk.link_poses, color)
            if done is not None:
                done()
        self.kinematics.fk(group.name, joint_names, positions, lambda fk, error: self._post(lambda: reply(fk, error)),
                           check_collision=False, link_poses=True)

    # ------------------------------------------------------------------
    # Planning
    # ------------------------------------------------------------------

    def plan(self) -> None:
        group = self.group
        start = self.current_positions()
        if group is None or not self.program.moves:
            self._say('nothing to plan: add a waypoint first')
            return
        if start is None:
            self._say('no joint state yet: the plan starts from the arm\'s current pose')
            return
        if self.planning:
            self._say('already planning')
            return
        if self.robot_moving():
            self._say('not planned: the trajectory executor is moving the robot')
            return
        working_frame = self.program.working_frame or group.base_link
        tcp_frame = self.program.tcp_frame or group.tip_links[0]
        try:
            profile_set = self.profiles.current()
            spec = profile_set.message_spec()
            profiles = profile_dictionary(spec) if spec else None
            info = messages.manipulator_info(self.program, group.name, working_frame, tcp_frame)
            composite = messages.to_composite(self.program, group.joint_names, start, info)
            if profiles is not None:
                check_profile_names(composite, profiles)
        except Exception as error:  # noqa: BLE001
            self._say(f'cannot plan: {error}')
            return
        label = self.saved_name or 'planning UI'
        number = len(self.history.records) + 1
        sent = PlanInput.of(self.program, spec, profile_set.dirty, working_frame, start, label)
        revision = self._revision
        frames = (self.program.working_frame, self.program.tcp_frame)
        scene = self.scene_stamp  # at most a second old: compared with the scene after planning
        self.planning, self.planning_stage, self.planning_since = 'planning', '', time.monotonic()
        self._say(f'planning with {self.program.pipeline}…')
        self._listener('planning')
        self.planner.plan(composite, profiles, self.program.pipeline,
                          f'#{number} {label} - {self.program.pipeline}',
                          lambda result: self._post(lambda: self._plan_reply(result, sent, revision, frames, scene)),
                          lambda text: self._post(lambda: self._plan_progress(text)))

    def _plan_progress(self, text: str) -> None:
        if not self.planning:
            return
        self.planning_stage = text
        if self.planning == 'planning':
            self._say(text)
        self._listener('planning')

    def cancel_plan(self) -> None:
        if self.planning != 'planning':
            self._say('a cancel is already on its way' if self.planning else 'nothing to cancel')
        elif self.planner.cancel():
            # The server looks at a cancel only once the planning run has ended.
            self.planning = 'cancelling'
            self._say('cancel requested: the server finishes its current run, then drops the result')
            self._listener('planning')
        else:
            self._say('too late to cancel: planning has ended, the result is being prepared')

    def _end_planning(self, outcome: str, text: str) -> None:
        self.planning = self.planning_stage = ''
        self.plan_outcome = (outcome, text)
        self._say(text)
        self._listener('planning')

    def _plan_reply(self, result: PlanResult, sent: PlanInput, revision: int, frames, scene=None) -> None:
        cancel_was_late = self.planning == 'cancelling' and result.successful
        current = revision == self._revision
        if result.successful:
            outcome = 'planned'
        else:
            outcome = 'cancelled' if result.cancelled else 'failed'
        record = self.history.add(time.strftime('%H:%M:%S'), sent, outcome, result.message,
                                  PlanView(result, limits=dict(self.joint_limits)), current)
        if scene is not None:  # failed plans too: the scene can be why one failed
            self._confirm_scene(record, scene)
        self.shown_plan = record
        text = f'plan #{record.number}: ' + ('the cancel came too late; ' if cancel_was_late else '') + result.message
        if not current:
            outcome, text = 'stale', f'{text} (the program or its settings changed while it was planned)'
        self._end_planning(outcome, text)
        if not result.successful:
            self.ghosts.clear(GHOST_PLANNED)  # not a leftover of an earlier plan
            self._listener('plan')
            return
        group = self.group
        order = [result.joint_names.index(n) for n in group.joint_names]
        points = [tuple(p[i] for i in order) for p in result.points]
        targets = [move.target for move in sent.moves]
        tcp: List[Optional[Pose]] = [None] * len(points)
        remaining = [len(points)]

        def matched():
            record.view.points, record.view.tcp, record.view.targets = points, tcp, targets
            self._match(record)
            self._listener('plan')
            if self.shown_plan is record:
                self._show_planned()

        def reply(i, fk, error):
            if not error:
                tcp[i] = fk.tcp_pose
            if remaining[0] <= 0:
                return  # gave up already
            remaining[0] -= 1
            if remaining[0] == 0:
                timer.cancel()
                matched()

        def give_up():
            timer.cancel()
            if remaining[0] > 0:
                remaining[0] = 0
                self._say(f'{sum(p is None for p in tcp)} of {len(tcp)} tool poses missing: matched without them')
                matched()
        timer = self._node.create_timer(FK_TIMEOUT, lambda: self._post(give_up))
        for i, point in enumerate(points):
            self.kinematics.fk(group.name, group.joint_names, point,
                               lambda fk, error, i=i: self._post(lambda: reply(i, fk, error)),
                               *frames, check_collision=False)

    def _confirm_scene(self, record: PlanRecord, before: SceneStamp) -> None:
        """The plan belongs to a scene only if nothing changed while it was planned."""
        def reply(after, _error):
            if after is not None and after == before:
                record.view.scene = before
            self._listener('execution')
            self._listener('plan')
        self.server_environment.stamp(lambda stamp, error: self._post(lambda: reply(stamp, error)))

    # ------------------------------------------------------------------
    # Execution (ros2_control, through the trajectory executor)
    # ------------------------------------------------------------------

    def robot_moving(self) -> bool:
        """A motion this UI asked for, or one the executor reports."""
        state = self.executor.state()
        return self.execution is not None or (state is not None and state.executing)

    def execution_blocker(self, record: Optional[PlanRecord]) -> str:
        """Why ``record`` cannot be executed now, or ''."""
        if self.execution is not None:
            return f'plan #{self.execution.number} is being executed'
        if self.scene_busy:
            return 'a scene change is pending'
        environment_id = self.environment.environment_id if self.environment else ''
        now = time.monotonic()
        ages = {name: now - when for name, when in self._joint_times.items()}
        return execution.blocker(record, self.executor.state(), environment_id, self.scene_stamp, self.joints,
                                 ages)

    def execute(self, number: int) -> None:
        """Run plan ``number`` on the robot. Call only when the user has confirmed it."""
        record = self.history.get(number)
        reason = self.execution_blocker(record)
        if reason:
            self._end_execution('refused', f'plan #{number} was not executed: {reason}')
            return
        # Claimed at once: a second press is refused while the scene is read.
        claim = self.execution = execution.Execution(number, record.duration, time.monotonic())
        epoch = self._scene_epoch
        self._listener('execution')

        def checked(stamp, error):
            if self.execution is not claim:
                return
            self.execution = None
            if epoch == self._scene_epoch:
                self.scene_stamp = stamp
                why = error or self.execution_blocker(record)
            else:
                why = 'the scene was changed while Execute was checking'
            if claim.cancelling:
                self._end_execution('canceled', f'plan #{number}: cancelled before it was sent')
                return
            if why:
                self._end_execution('refused', f'plan #{number} was not executed: {why}')
                return
            result = record.view.result
            self.execution = claim
            claim.sent = True
            self._say(f'executing plan #{number}…')
            self.executor.execute(
                trajectory_message(result.joint_names, result.points, result.velocities, result.times),
                lambda outcome, message: self._post(lambda: self._execution_done(claim, outcome, message)))
            self._listener('execution')
        self.server_environment.stamp(lambda stamp, error: self._post(lambda: checked(stamp, error)))

    def cancel_execution(self) -> None:
        """Cancel the motion. Pressed again, or for a motion this page did not start, the
        executor is asked to cancel whatever it has."""
        running = self.execution
        if running is not None and not running.cancelling:
            running.cancelling = True
            if running.sent:
                self.executor.cancel_goal()
            self._say('cancel requested')
        else:
            if running is not None:
                running.cancelling = True
            self.executor.cancel_motion(lambda accepted, message: self._post(
                lambda: self._say(message if accepted else f'cancel not done: {message}')))
        self._listener('execution')

    def _execution_done(self, claim, outcome: str, message: str) -> None:
        if self.execution is not claim:
            return
        self.execution = None
        self._end_execution(outcome, f'plan #{claim.number}: {message}')

    def _end_execution(self, outcome: str, text: str) -> None:
        self.execution_outcome = (outcome, text)
        self._say(text)
        self._listener('executed')

    def _watch_execution(self) -> None:
        running = self.execution
        if running is None or not running.sent:
            return
        state, now = self.executor.state(), time.monotonic()
        if state is None:
            running.idle_since = None
            if running.lost_since is None:
                running.lost_since = now
            elif now - running.lost_since > EXECUTOR_LOST:
                self._execution_done(running, 'unknown', 'the trajectory executor is gone: whether the robot '
                                                         'still moves is not known')
            return
        running.lost_since = None
        if state.executing:
            running.idle_since = None
        elif running.idle_since is None:
            running.idle_since = now
        elif now - running.idle_since > EXECUTOR_LOST:
            self._execution_done(running, 'unknown', 'the executor reports no motion and sent no result '
                                                     '(restarted?): check the robot')

    # ------------------------------------------------------------------
    # Sending a plan to a topic (a plain ROS publish: the receiver is not known here)
    # ------------------------------------------------------------------

    def _joint_ages(self) -> Dict[str, float]:
        now = time.monotonic()
        return {name: now - when for name, when in self._joint_times.items()}

    def _send_state_blocker(self, record: Optional[PlanRecord]) -> str:
        """What stops sending, apart from the topic."""
        if self.sending is not None:
            return f'plan #{self.sending} is being published'
        if self.planning:
            return 'planning is in progress'
        if self.robot_moving():
            return 'the trajectory executor is moving the robot'
        if self.scene_busy:
            return 'a scene change is pending'
        return sending.blocker(record, self.scene_stamp)

    def send_blocker(self, record: Optional[PlanRecord]) -> str:
        """Why ``record`` cannot be sent to the send topic now, or ''."""
        why = self._send_state_blocker(record)
        if why:
            return why
        topic = self.sender.state
        if topic.topic != self.sender.requested:
            return 'the topic is being set'
        if topic.problem:
            return topic.problem
        return '' if topic.subscribers else f"no subscriber on '{topic.topic}'"

    def send_warnings(self, record: PlanRecord) -> List[str]:
        return sending.warnings(record, self.joints, self._joint_ages())

    def send(self, number: int, topic: str) -> None:
        """Publish plan ``number`` on ``topic``. Call only when the user has confirmed both."""
        record = self.history.get(number)
        topic = full_name(topic)
        why = self.send_blocker(record)
        if not why and topic != self.sender.state.topic:
            why = 'the chosen topic changed since you confirmed'
        if why:
            self._end_send('refused', f'plan #{number} was not published: {why}')
            return
        self.sending = number  # claimed at once: a second press is refused while the scene is read
        epoch = self._scene_epoch
        self._listener('send')

        def done(outcome, text):
            self.sending = None
            if outcome != 'refused':
                self.last_sent = f'plan #{number} at {time.strftime("%H:%M:%S")}: {text}'
            self._end_send(outcome, f'plan #{number}{" was not published" if outcome == "refused" else ""}: {text}')

        def checked(stamp, error):
            self.sending = None
            if epoch == self._scene_epoch:
                self.scene_stamp = stamp
                why = error or self._send_state_blocker(record)
            else:
                why = 'the scene was changed during the check before publishing'
            if why:
                done('refused', why)
                return
            self.sending = number
            result = record.view.result
            message = trajectory_message(result.joint_names, result.points, result.velocities, result.times,
                                         result.accelerations)
            # The stamp stays zero: a joint_trajectory_controller starts such a trajectory at once,
            # whatever the clock of this computer says.
            message.header.frame_id = record.sent.working_frame
            self.sender.send(topic, message, lambda outcome, text: self._post(lambda: done(outcome, text)))
        self.server_environment.stamp(lambda stamp, error: self._post(lambda: checked(stamp, error)))

    def _end_send(self, outcome: str, text: str) -> None:
        self.send_outcome = (outcome, text)
        self._say(text)
        self._listener('sent')

    # ------------------------------------------------------------------
    # Plan check (tesseract::environment::checkTrajectory, through the kinematics service)
    # ------------------------------------------------------------------

    def load_check_settings(self, number: int) -> None:
        """The contact check settings plan ``number`` was made with, as the server fills them."""
        record = self.history.get(number)
        if record is None or record.view.check_base is not None or record.view.check_asked:
            return
        record.view.check_asked = True
        try:
            request = plan_check.request_dictionary(record.sent.profiles, record.sent.program_profile)
        except ValueError as error:
            record.view.check_error = str(error)
            return

        def reply(effective, error):
            if error:  # not asked again by itself: Run check asks again
                record.view.check_error = f"The plan's contact check settings could not be read: {error}"
            else:
                record.view.check_base = effective.entries[0].profile.contact_check[0]
                record.view.check_error = ''
            self._listener('check')
        self.kinematics.resolve_profiles(request, lambda effective, error: self._post(
            lambda: reply(effective, error)))

    def retry_check_settings(self, number: int) -> None:
        record = self.history.get(number)
        if record is not None and record.view.check_base is None and record.view.check_error:
            record.view.check_asked = False
            record.view.check_error = ''
            self.load_check_settings(number)
            self._listener('check')

    def run_check(self, number: int, settings: plan_check.CheckSettings) -> None:
        record = self.history.get(number)
        if record is None or record.view.check_base is None or record.view.checking \
                or not record.result.successful:
            return
        result = record.view.result
        try:
            profile = plan_check.with_settings(record.view.check_base, settings)
        except ValueError as error:
            record.view.check = PlanCheck(settings, result.joint_names, error=str(error))
            self._listener('check')
            return
        record.view.checking = True
        self._listener('check')
        stamp = self.scene_stamp

        def reply(response, error):
            record.view.checking = False
            record.view.check = PlanCheck(settings, result.joint_names, response, error or '', stamp)
            self._say(f'plan #{number}: check ' + (f'failed: {error}' if error
                      else f'found {response.total_contacts} contact(s)'))
            self._listener('check')
        self.kinematics.check_trajectory(
            record.sent.group, result.joint_names, result.points, profile,
            lambda response, error: self._post(lambda: reply(response, error)))

    def show_contact_pose(self, joint_names: Sequence[str], positions: Sequence[float]) -> None:
        group = self.group
        if group is None or not set(group.joint_names) <= set(joint_names):
            return
        values = dict(zip(joint_names, positions))
        self._ghost_for(group.joint_names, [values[n] for n in group.joint_names], False, GHOST_CONTACT,
                        ghost_colors.ORANGE)

    def hide_contact_pose(self) -> None:
        self.ghosts.clear(GHOST_CONTACT)

    # ------------------------------------------------------------------
    # Scene objects (Tesseract environment commands, on the live environment)
    # ------------------------------------------------------------------

    def _load_scene_objects(self) -> None:
        """The object list, and the scene it belongs to (``objects_stamp``)."""
        service = self.server_environment
        if self._objects_loading or not service.ready():
            self._objects_wanted = True
            return
        self._objects_wanted = False
        self._objects_loading = True

        def failed(error):
            self._objects_loading = False
            self._objects_wanted = True  # again at the next look at the environment
            self._say(f'the scene objects could not be read: {error}')

        def with_stamp(stamp, error):
            if error:
                failed(error)
                return

            def with_state(state, error):
                if error:
                    failed(error)
                    return

                def with_changes(changes, error):
                    if error:
                        failed(error)
                        return
                    self._objects_loading = False
                    if not stamp.revision == state.revision == changes.revision:
                        self._objects_wanted = True  # it changed while it was read
                        return
                    self.objects_stamp = stamp
                    self.link_names = tuple(state.link_names)
                    self.scene_objects = tuple(scene_objects.find_objects(
                        changes.commands, state.joints, state.link_names))
                    self._listener('scene')
                service.changes(1, lambda r, e: self._post(lambda: with_changes(r, e)))
            request = GetEnvironmentInformation.Request
            service.info(request.LINK_NAMES | request.JOINT_LIST,
                         lambda r, e: self._post(lambda: with_state(r, e)))
        service.stamp(lambda stamp, error: self._post(lambda: with_stamp(stamp, error)))

    def scene_object(self, name: str) -> Optional[scene_objects.SceneObject]:
        return next((o for o in self.scene_objects if o.name == name), None)

    def add_scene_object(self, name: str, shape: str, size: Sequence[float], parent: str, pose: Pose) -> None:
        problem = scene_objects.problem(name, shape, size, parent, pose, self.link_names)
        if problem:
            raise ValueError(problem)
        pose = pose.normalized()
        self._modify_scene(f"add '{name}'", [scene_commands.add_command(
            name, shape, size, parent, pose.position, pose.orientation)])

    def move_scene_object(self, name: str, pose: Pose) -> None:
        item = self._known_object(name)
        problem = scene_objects.pose_problem(pose)
        if problem:
            raise ValueError(problem)
        pose = pose.normalized()
        self._modify_scene(f"move '{name}'", [scene_commands.move_command(
            item.joint_name, pose.position, pose.orientation)])

    def remove_scene_object(self, name: str) -> None:
        self._known_object(name)
        self._modify_scene(f"remove '{name}'", [scene_commands.remove_command(name)])

    def _known_object(self, name: str) -> scene_objects.SceneObject:
        item = self.scene_object(name)
        if item is None:
            raise ValueError(f"'{name}' is not a scene object (any more)")
        return item

    def _modify_scene(self, what: str, commands) -> None:
        if self.environment is None:
            raise ValueError('not connected to the planning server')
        if self.scene_busy:
            raise ValueError('the last scene change is not answered yet')
        if self.robot_moving():
            raise ValueError('the scene is not changed while the executor moves the robot')
        shown = self.objects_stamp
        if shown is None or shown != self.scene_stamp:
            raise ValueError('the object list is not that of the scene now: wait until it is updated, and '
                             'check it again')
        self.scene_busy = True
        self._scene_epoch += 1
        self.scene_stamp = None  # until read again: no plan is executed while the scene changes
        self._stamp_pending = False
        self._say(f'scene: {what}…')
        self._listener('scene')

        def reply(response, error):
            self.scene_busy = False
            if error:
                self._say(f'scene: {what} failed: {error} (the scene may have changed meanwhile)')
            else:
                self._say(f'scene: {what} done (revision {response.revision})')
            self._scene_epoch += 1
            self._stamp_pending = False
            self.scene_stamp = None
            self.objects_stamp = None
            self._read_stamp()
            self._load_scene_objects()
            self._poll_environment()
            self._listener('scene')
        self.server_environment.modify(shown.environment_id, shown.revision, commands,
                                       lambda r, e: self._post(lambda: reply(r, e)))

    def show_record(self, number: int) -> None:
        """Preview an earlier plan of this session. Nothing is sent to the Workbench or the robot."""
        record = self.history.get(number)
        if record is None:
            return
        if record.result.successful and self.group is not None and \
                not set(self.group.joint_names) <= set(record.result.joint_names):
            self._say(f'plan #{number} was made for other joints')
            return
        self.shown_plan = record
        self._listener('plan')
        if not record.playable:
            self.ghosts.clear(GHOST_PLANNED)
        elif record.current:
            self._show_planned()
        else:
            self.show_planned_joints(record.view.points[-1])

    def distance_from_start(self, record: PlanRecord) -> Optional[float]:
        """How far (rad, the largest joint) the arm is now from where ``record`` starts."""
        positions = self.current_positions()
        if positions is None or not record.playable:
            return None
        return max(abs(a - b) for a, b in zip(positions, record.view.points[0]))

    def show_plan_state(self, index: int) -> None:
        """Blue ghost at trajectory state ``index`` (to scrub through the plan)."""
        view = self.shown_plan.view if self.shown_plan else None
        if view is None or not view.points:
            return
        index = max(0, min(index, len(view.points) - 1))
        self.show_planned_joints(view.points[index])

    def show_planned_joints(self, positions: Sequence[float], done: Optional[Callable[[], None]] = None) -> None:
        """Blue ghost at any joint pose of the plan (playback); ``done`` once it is drawn."""
        self._ghost_for(self.group.joint_names, positions, False, GHOST_PLANNED, ghost_colors.BLUE, done)

    def show_reached(self) -> None:
        """Blue ghost back on the pose the plan reaches at the selected waypoint."""
        self._show_planned()

    def _show_planned(self) -> None:
        if self.shown_plan is not None and not self.shown_plan.current:
            return  # an earlier plan is previewed: leave its ghost
        view = self.plan_view
        if view is None or not view.reached or self.selected is None or self.selected >= len(view.reached):
            self.ghosts.clear(GHOST_PLANNED)
            return
        self._ghost_for(self.group.joint_names, view.reached[self.selected].positions, False,
                        GHOST_PLANNED, ghost_colors.BLUE)

    # ------------------------------------------------------------------
    # Files
    # ------------------------------------------------------------------

    def available_programs(self, refresh: bool = False) -> List[str]:
        return program_loader.available(refresh)

    @property
    def has_unsaved_waypoints(self) -> bool:
        return bool(self.program.moves) and self._program_revision != self._saved_revision

    @property
    def program_revision(self) -> int:
        return self._program_revision

    def load(self, ref: str) -> bool:
        """Open a program file. ``load_report`` says what the user should know about it."""
        group = self.group
        if group is None:
            self._say('not connected yet')
            return False
        start = self.current_positions() or [0.0] * len(group.joint_names)
        info = messages.manipulator_info(Program(), group.name, group.base_link, group.tip_links[0],
                                         group.default_ik_solver)
        try:
            loaded = program_loader.load(ref, group.joint_names, start, info)
        except Exception as error:  # noqa: BLE001  the file is the user's code
            self.load_report = [f'**Not opened:** {error}']
            self._say(f'cannot open {ref}: {error}')
            return False
        program = loaded.program
        program.group = group.name
        report = [f'**Opened {ref}:** {len(program.moves)} waypoints.',
                  f'Profiles file: `{program.profiles_file}`.']
        if not loaded.declares_pipeline:
            program.pipeline = self.program.pipeline
            report.append(f'The file names no pipeline: **{program.pipeline}** stays selected.')
        if program.pipeline not in planner_help.PIPELINES:
            report.append(f'⚠ The UI cannot use the pipeline {program.pipeline}: TrajOptPipeline is selected.')
            program.pipeline = 'TrajOptPipeline'
        if any(move.is_cartesian and move.target.has_tolerance for move in program.moves):
            report.append('Some waypoints allow a tolerance. It is kept, sent and saved.')
        if loaded.not_kept:
            report.append('⚠ **Planning here differs from running the file.** The UI does not keep:\n'
                          + '\n'.join(f'- {line}' for line in loaded.not_kept))
        self.saved_name = ref if program_loader.written_by_ui(ref) else ''
        if not self.saved_name:
            report.append('Not written by the UI: saving needs a new name, the file is not overwritten.')
        self.load_report = report
        self.program = program
        self._previews.clear()
        self._joint_tcp.clear()
        warning = ('. WARNING, planning here differs from the file in: ' + '; '.join(loaded.not_kept)
                   if loaded.not_kept else '')
        self._say(f'opened {ref}: {len(program.moves)} waypoints{warning}')
        self._changed(0 if program.moves else None)
        self._saved_revision = self._program_revision
        return True

    def save(self, name: str) -> None:
        try:
            path = program_loader.save(self.program, name)
        except Exception as error:  # noqa: BLE001
            self._say(f'not saved: {error}')
            return
        self.saved_name = name
        self._saved_revision = self._program_revision
        note = ''
        if self.program.profiles_file in self.profiles.dirty_files():
            note = (f'. It refers to {self.program.profiles_file}, which has unsaved profile edits: '
                    'save the profiles too')
        self._say(f'saved {path}; run it with program:={name}{note}')
        self._listener('program')

    # ------------------------------------------------------------------

    def _say(self, text: str) -> None:
        self.status = text
        self._listener('status')
