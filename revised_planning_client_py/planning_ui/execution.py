"""May a plan of the history be executed now, and the one execution the UI has going.

The executor checks the robot again before it moves it. What only the UI knows is checked here:
that the planning scene and the planning server are still those of the plan, and that joints the
plan does not move (a gripper) are where the planner saw them. No ROS, no widgets.
"""

import math
from dataclasses import dataclass
from typing import Dict, Optional

from revised_planning_client_py.execution_checks import moved_other_joints, start_distance

OTHER_JOINT_MAX_AGE = 1.0  # s: a published joint older than this is not known any more


@dataclass
class Execution:
    number: int                  # of the plan in the history
    duration: float              # s, as planned
    started: float               # time.monotonic()
    cancelling: bool = False
    sent: bool = False           # the goal is on its way to the executor
    lost_since: Optional[float] = None   # no status of the executor
    idle_since: Optional[float] = None   # the executor reports no motion, and no result came


def blocker(record, state, environment_id: str, stamp, joints: Dict[str, float],
            ages: Optional[Dict[str, float]] = None) -> str:
    """Why the plan of ``record`` cannot be executed now, or ''.

    ``state``: the executor's ExecutorState or None; ``stamp``: the SceneStamp now, or None;
    ``joints``: the latest value of every published joint; ``ages``: how old each is (s).
    """
    if record is None or not record.playable:
        return 'no plan with a motion is shown'
    if state is None:
        return 'the trajectory executor is not running (scripts/planning.sh executor)'
    if not state.ready:
        return state.message
    expected = state.values.get('environment_name', '')
    if expected and expected != environment_id:
        return f"the executor's robot file is for '{expected}', the planning server runs '{environment_id}'"
    result = record.view.result
    if set(result.joint_names) != set(state.joint_names):
        return "the plan moves other joints than the executor's robot has"
    if record.view.scene is None:
        return ('the scene of this plan is not known: it changed while this was planned, or the planning '
                'server did not answer')
    if stamp is None:
        return 'the scene of the planning server cannot be read now'
    if record.view.scene != stamp:
        return 'the scene or the planning server changed since this plan: plan again'
    tolerance = state.start_tolerance
    distance, joint = start_distance(result.points[0], result.joint_names, joints)
    if distance is None:
        return f"no value for '{joint}'"
    if distance > tolerance:
        return (f"the arm is not where this plan starts: '{joint}' differs by {distance:.4f} rad "
                f'({math.degrees(distance):.1f}°), the executor allows {tolerance} rad')
    for name, _ in result.initial_state:
        if name not in result.joint_names and (ages or {}).get(name, 0.0) > OTHER_JOINT_MAX_AGE:
            return (f"no joint state for '{name}' for {ages[name]:.0f} s: where it is now is not known "
                    '(the plan does not move it)')
    prismatic = [name for name, limit in record.view.limits.items() if limit.prismatic]
    moved = moved_other_joints(dict(result.initial_state), result.joint_names, joints, tolerance, prismatic)
    return moved or ''
