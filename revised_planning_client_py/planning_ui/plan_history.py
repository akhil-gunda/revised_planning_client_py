"""Every planning run of this session, with what it was planned from. No ROS, no UI."""

from dataclasses import dataclass, field
import math
from typing import Any, List, Optional, Sequence, Tuple

from revised_planning_client_py.planning_ui.model import JointTarget, Program, Target
from revised_planning_client_py.planning_ui.profile_set import Spec, differences, unshared


@dataclass(frozen=True)
class MoveSnapshot:
    label: str
    target: Target
    move_type: str
    profile: str

    @property
    def is_cartesian(self) -> bool:
        return not isinstance(self.target, JointTarget)


@dataclass(frozen=True)
class JointLimit:
    """The limits of one joint as loaded in Tesseract (rad or m, per s, per s^2)."""

    lower: float
    upper: float
    velocity: float
    acceleration: float
    prismatic: bool = False


@dataclass
class PlanView:
    """The result of one planning run and where its trajectory passes the waypoints."""

    result: Any                                            # planner_client.PlanResult
    reached: list = field(default_factory=list)            # plan_match.Reached
    points: List[Tuple[float, ...]] = field(default_factory=list)  # group joint order
    tcp: list = field(default_factory=list)                # Pose or None per point, working frame
    targets: list = field(default_factory=list)
    limits: dict = field(default_factory=dict)             # joint -> JointLimit when planned
    scene: Any = None            # SceneStamp it was planned in; None when not known
    check_base: Any = None       # the resolved ContactCheckProfile of the plan, once read
    check: Any = None            # the last plan check (session.PlanCheck)
    checking: bool = False
    check_error: str = ''        # why the settings could not be read
    check_asked: bool = False


@dataclass
class PlanInput:
    """What a planning run was sent, copied at the time."""

    pipeline: str
    ik_solver: str
    program_profile: str
    moves: Tuple[MoveSnapshot, ...]
    profiles: Spec
    profiles_file: str
    profiles_edited: bool
    working_frame: str
    start: Tuple[float, ...]
    label: str = ''
    group: str = ''

    @classmethod
    def of(cls, program: Program, profiles: Spec, profiles_edited: bool, working_frame: str,
           start: Sequence[float], label: str) -> 'PlanInput':
        moves = tuple(MoveSnapshot(name, move.target, move.move_type, move.profile)
                      for name, move in zip(program.labels(), program.moves))
        return cls(program.pipeline, program.ik_solver, program.profile, moves, unshared(profiles),
                   program.profiles_file, profiles_edited, working_frame, tuple(start), label, program.group)


@dataclass
class PlanRecord:
    number: int
    time: str
    sent: PlanInput
    outcome: str          # planned / failed / cancelled
    message: str
    view: PlanView
    current: bool = True  # the program and its settings are unchanged since

    @property
    def result(self):
        return self.view.result

    @property
    def playable(self) -> bool:
        return self.result.successful and bool(self.view.points)

    @property
    def duration(self) -> float:
        return self.result.times[-1] if self.result.times else 0.0


class PlanHistory:
    def __init__(self):
        self.records: List[PlanRecord] = []

    def add(self, time: str, sent: PlanInput, outcome: str, message: str, view: PlanView,
            current: bool) -> PlanRecord:
        record = PlanRecord(len(self.records) + 1, time, sent, outcome, message, view, current)
        self.records.append(record)
        return record

    def get(self, number: int) -> Optional[PlanRecord]:
        return self.records[number - 1] if 0 < number <= len(self.records) else None

    def outdate_all(self) -> None:
        for record in self.records:
            record.current = False

    def last_published(self) -> Optional[PlanRecord]:
        """The latest plan sent to the Workbench topic: the one a running trajectory_executor holds."""
        for record in reversed(self.records):
            if record.result.shown_in_workbench:
                return record
        return None

    def previous(self, record: PlanRecord) -> Optional[PlanRecord]:
        return self.get(record.number - 1)


def input_changes(before: PlanInput, after: PlanInput) -> List[str]:
    """What was sent differently, in words."""
    out = []
    for title, old, new in (('pipeline', before.pipeline, after.pipeline),
                            ('IK solver', before.ik_solver or 'default', after.ik_solver or 'default'),
                            ('program profile', before.program_profile, after.program_profile),
                            ('profiles file', before.profiles_file, after.profiles_file)):
        if old != new:
            out.append(f'{title}: {old} → {new}')
    if len(before.moves) != len(after.moves):
        out.append(f'number of waypoints: {len(before.moves)} → {len(after.moves)}')
    for number, (old, new) in enumerate(zip(before.moves, after.moves), 1):
        changed = [text for text, differs in (('target', old.target != new.target),
                                              (f'type {old.move_type} → {new.move_type}',
                                               old.move_type != new.move_type),
                                              (f'profile {old.profile} → {new.profile}',
                                               old.profile != new.profile)) if differs]
        if changed:
            out.append(f'waypoint {number}: {", ".join(changed)}')
    out += [f'setting {line}' for line in differences(before.profiles, after.profiles)]
    if len(before.start) != len(after.start) or any(abs(a - b) > math.radians(0.5)
                                                    for a, b in zip(before.start, after.start)):
        out.append('start pose of the arm')
    return out
