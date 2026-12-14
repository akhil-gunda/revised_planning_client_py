"""May a plan of the history be sent to the send topic, and what to know before it is.

Sending publishes the plan as a trajectory_msgs/JointTrajectory. Nothing here knows the receiver:
it must check the trajectory, and where the robot is, before it moves anything. No ROS node, no
widgets.
"""

import math
from typing import Dict, List, Optional, Sequence, Tuple

START_TOLERANCE = math.radians(0.5)  # rad: farther from the plan's start is warned about
JOINT_MAX_AGE = 1.0                  # s: a published joint older than this is not known any more
PRISMATIC_TOLERANCE = 0.001          # m: a gripper may have moved this far since planning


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


def blocker(record, stamp) -> str:
    """Why the plan of ``record`` cannot be sent now, or ''. The topic is checked by the sender.

    ``stamp``: the SceneStamp of the planning server now, or None.
    """
    if record is None or not record.playable:
        return 'no plan with a motion is shown'
    if record.view.scene is None:
        return ('the scene of this plan is not known: it changed while this was planned, or the planning '
                'server did not answer')
    if stamp is None:
        return 'the scene of the planning server cannot be read now'
    if record.view.scene != stamp:
        return 'the scene or the planning server changed since this plan: plan again'
    return ''


def warnings(record, joints: Dict[str, float], ages: Optional[Dict[str, float]] = None) -> List[str]:
    """What does not stop sending but the user should know.

    ``joints``: the latest value of every published joint; ``ages``: how old each is (s).
    """
    result = record.view.result
    ages = ages or {}
    out = []
    if not record.current:
        out.append('the program or its settings changed since this plan')
    names: Sequence[str] = result.joint_names
    distance, joint = start_distance(result.points[0], names, joints)
    stale = next((name for name in names if ages.get(name, 0.0) > JOINT_MAX_AGE), None)
    if distance is None:
        out.append(f"where the arm is now is not known: no value for '{joint}'")
    elif stale is not None:
        out.append(f"where the arm is now is not known: no joint state for '{stale}' for {ages[stale]:.0f} s")
    elif distance > START_TOLERANCE:
        out.append(f"the arm is not where this plan starts: '{joint}' differs by {distance:.4f} rad "
                   f'({math.degrees(distance):.1f}°)')
    prismatic = [name for name, limit in record.view.limits.items() if limit.prismatic]
    moved = moved_other_joints(dict(result.initial_state), names, joints, START_TOLERANCE, prismatic)
    if moved:
        out.append(moved)
    return out
