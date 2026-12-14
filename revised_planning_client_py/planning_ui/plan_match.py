"""Which trajectory state reached which waypoint, and did it reach the previewed pose. No ROS.

The response is one flat joint trajectory (more states than waypoints: MinLength and the planners
add states). Waypoints are matched in order, each searching forward from the previous match:
joint targets by joint distance, Cartesian targets by TCP distance (FK of every state).
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from revised_planning_client_py.planning_ui.model import CartesianTarget, JointTarget, Pose, Target


@dataclass(frozen=True)
class Reached:
    index: int                      # trajectory state
    positions: Tuple[float, ...]    # joints there
    error: float                    # m (Cartesian) or rad (joint) to the target
    differs_from_preview: bool      # Cartesian: not the configuration previewed
    previewed: bool = True          # False: no preview to compare with (Cartesian)
    tolerant: bool = False          # the pose has a tolerance: not compared with the preview


def pose_distance(a: Pose, b: Pose, metres_per_radian: float = 0.1) -> float:
    """Position distance plus rotation angle scaled to metres (0.1 m per rad)."""
    dp = math.dist(a.position, b.position)
    dot = abs(sum(x * y for x, y in zip(a.orientation, b.orientation)))
    angle = 2.0 * math.acos(min(1.0, dot))
    return dp + metres_per_radian * angle


def match(points: Sequence[Sequence[float]], tcp_poses: Sequence[Optional[Pose]],
          joint_order: Sequence[str], targets: Sequence[Target],
          previews: Sequence[Optional[Sequence[float]]], same_tolerance: float = 0.05) -> List[Reached]:
    """``previews``: per waypoint, the joint pose shown before planning (None = no preview).

    ``tcp_poses`` may hold None for states without FK; then Cartesian targets match the last state
    of their search range only when they are the last waypoint.
    """
    out: List[Reached] = []
    start = 0
    count = len(points)
    for number, target in enumerate(targets):
        last = number == len(targets) - 1
        candidates = range(count - 1, count) if last else range(start, count)
        if isinstance(target, JointTarget):
            wanted = [target.as_dict()[name] for name in joint_order]
            error_of = lambda i: math.dist(points[i], wanted)  # noqa: E731
        else:
            # A rotation tolerance lets the tool arrive turned: then only the position says where.
            turning = any(any(limit[3:]) for limit in (target.lower_tolerance, target.upper_tolerance))
            weight = 0.0 if turning else 0.1
            error_of = lambda i: (pose_distance(tcp_poses[i], target.pose, weight)  # noqa: E731
                                  if tcp_poses[i] is not None else math.inf)
        best = min(candidates, key=error_of)
        error = error_of(best)
        preview = previews[number] if number < len(previews) else None
        tolerant = isinstance(target, CartesianTarget) and target.has_tolerance
        differs = (isinstance(target, CartesianTarget) and preview is not None and not tolerant
                   and max(abs(math.remainder(a - b, 2 * math.pi)) for a, b in zip(points[best], preview)) > same_tolerance)
        out.append(Reached(best, tuple(points[best]), error, differs, preview is not None, tolerant))
        start = best
    return out
