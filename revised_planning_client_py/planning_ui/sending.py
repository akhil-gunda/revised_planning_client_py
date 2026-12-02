"""May a plan of the history be sent to the send topic, and what to know before it is.

Sending publishes the plan as a trajectory_msgs/JointTrajectory. Nothing here knows the receiver:
it must check the trajectory, and where the robot is, before it moves anything. No ROS node, no
widgets.
"""

import math
from typing import Dict, List, Optional, Sequence

from revised_planning_client_py.execution_checks import moved_other_joints, start_distance

START_TOLERANCE = math.radians(0.5)  # rad: farther from the plan's start is warned about
JOINT_MAX_AGE = 1.0                  # s: a published joint older than this is not known any more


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
