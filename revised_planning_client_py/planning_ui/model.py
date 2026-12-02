"""The program being edited: moves with Cartesian or joint targets. No ROS."""

from dataclasses import dataclass, field, replace
import math
from typing import List, Optional, Sequence, Tuple, Union

FREESPACE = 'FREESPACE'
LINEAR = 'LINEAR'
MOVE_TYPES = (FREESPACE, LINEAR)
DEFAULT_PROFILE = 'DEFAULT'


@dataclass(frozen=True)
class Pose:
    """Position (m) and unit quaternion (x, y, z, w)."""

    position: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

    def normalized(self) -> 'Pose':
        norm = math.sqrt(sum(v * v for v in self.orientation))
        if norm < 1e-12:
            raise ValueError('orientation quaternion is zero')
        return replace(self, orientation=tuple(v / norm for v in self.orientation))

    def rpy(self) -> Tuple[float, float, float]:
        """Roll, pitch, yaw (rad, fixed axes x-y-z)."""
        x, y, z, w = self.orientation
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return roll, pitch, yaw

    @staticmethod
    def from_rpy(position: Sequence[float], roll: float, pitch: float, yaw: float) -> 'Pose':
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        return Pose(
            tuple(float(v) for v in position),
            (
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ),
        )


Tolerance = Tuple[float, ...]  # allowed error below or above a target; () = none
NO_TOLERANCE: Tuple[Tolerance, Tolerance] = ((), ())


def tolerance(values) -> Tolerance:
    """All zeros means no tolerance."""
    values = tuple(float(v) for v in values)
    return values if any(values) else ()


@dataclass(frozen=True)
class CartesianTarget:
    """A TCP pose in the program's working frame. The planner picks the joint pose.

    Tolerances (from program files): dx, dy, dz in m, then rotation about x, y, z in rad."""

    pose: Pose
    lower_tolerance: Tolerance = ()
    upper_tolerance: Tolerance = ()

    @property
    def has_tolerance(self) -> bool:
        return bool(self.lower_tolerance or self.upper_tolerance)


@dataclass(frozen=True)
class JointTarget:
    """Joint positions (rad or m). ``pinned_from`` is the Cartesian pose it was pinned from."""

    joint_names: Tuple[str, ...]
    positions: Tuple[float, ...]
    pinned_from: Optional[Pose] = None
    lower_tolerance: Tolerance = ()
    upper_tolerance: Tolerance = ()
    pinned_tolerance: Tuple[Tolerance, Tolerance] = NO_TOLERANCE  # of the pose, back on unpin

    def __post_init__(self):
        if len(self.joint_names) != len(self.positions):
            raise ValueError('joint_names and positions differ in length')

    def as_dict(self):
        return dict(zip(self.joint_names, self.positions))


Target = Union[CartesianTarget, JointTarget]


@dataclass
class Move:
    """One move of the program: how to get to the target and with which profile."""

    target: Target
    move_type: str = FREESPACE
    profile: str = DEFAULT_PROFILE
    name: str = ''

    def __post_init__(self):
        if self.move_type not in MOVE_TYPES:
            raise ValueError(f'move_type must be one of {MOVE_TYPES}, got {self.move_type!r}')

    @property
    def is_cartesian(self) -> bool:
        return isinstance(self.target, CartesianTarget)


@dataclass
class Program:
    """Moves after the start (the arm's pose when planning), and the settings to plan them.

    ``group``, ``working_frame``, ``tcp_frame`` come from the planning server; empty frames
    mean the group's defaults.
    """

    moves: List[Move] = field(default_factory=list)
    profile: str = DEFAULT_PROFILE
    pipeline: str = 'TrajOptPipeline'
    profiles_file: str = 'config/planner_profiles.yaml'
    group: str = ''
    working_frame: str = ''
    tcp_frame: str = ''
    ik_solver: str = ''

    def _check(self, index: int) -> None:
        if not 0 <= index < len(self.moves):
            raise IndexError(f'no move {index + 1} (the program has {len(self.moves)})')

    def add(self, move: Move, index: Optional[int] = None) -> int:
        """Insert ``move`` after ``index`` (default: at the end). Returns its index."""
        position = len(self.moves) if index is None else index + 1
        self.moves.insert(position, move)
        return position

    def remove(self, index: int) -> None:
        self._check(index)
        del self.moves[index]

    def duplicate(self, index: int) -> int:
        self._check(index)
        return self.add(replace(self.moves[index]), index)

    def move_up(self, index: int) -> int:
        self._check(index)
        if index == 0:
            return index
        self.moves[index - 1], self.moves[index] = self.moves[index], self.moves[index - 1]
        return index - 1

    def move_down(self, index: int) -> int:
        self._check(index)
        if index == len(self.moves) - 1:
            return index
        self.moves[index + 1], self.moves[index] = self.moves[index], self.moves[index + 1]
        return index + 1

    def pin(self, index: int, joint_names: Sequence[str], positions: Sequence[float]) -> None:
        """Make the Cartesian move ``index`` reach exactly this joint pose."""
        self._check(index)
        move = self.moves[index]
        if not move.is_cartesian:
            raise ValueError(f'move {index + 1} is already a joint target')
        move.target = JointTarget(tuple(joint_names), tuple(float(v) for v in positions), move.target.pose,
                                  pinned_tolerance=(move.target.lower_tolerance, move.target.upper_tolerance))

    def unpin(self, index: int) -> None:
        self._check(index)
        move = self.moves[index]
        if move.is_cartesian or move.target.pinned_from is None:
            raise ValueError(f'move {index + 1} was not pinned from a Cartesian pose')
        move.target = CartesianTarget(move.target.pinned_from, *move.target.pinned_tolerance)

    def labels(self) -> List[str]:
        return [move.name or f'waypoint {i + 1}' for i, move in enumerate(self.moves)]
