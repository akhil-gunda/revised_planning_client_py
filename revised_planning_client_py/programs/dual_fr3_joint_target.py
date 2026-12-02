"""Dual FR3 test: move every joint of the planned group from the live start by a fixed step.

Works for left_arm, right_arm (7 joints) and both_arms (14 joints, left joints first).
Right-arm joints 1, 3, 5, 7 are mirrored so the two arms move symmetrically.
Profile SLOW is in profiles/joint_target_profile.yaml.
"""

import math

from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import JointWaypoint
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

PROFILE = 'SLOW'

# Degrees added to joint 1..7 of the left arm; stays inside the FR3 limits from the ready pose.
LEFT_DELTA_DEG = (30.0, 20.0, 20.0, 15.0, 20.0, 20.0, 30.0)
MIRROR = (-1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0)


def _delta_deg(name):
    index = int(name.rsplit('joint', 1)[1]) - 1
    sign = MIRROR[index] if name.startswith('right_') else 1.0
    return sign * LEFT_DELTA_DEG[index]


def build_program(joint_names, start_positions, manipulator_info):
    program = CompositeInstruction()
    program.profile = PROFILE
    program.manipulator_info = manipulator_info

    start_waypoint = StateWaypoint()
    start_waypoint.joint_names = joint_names
    start_waypoint.position = start_positions
    start_move = MoveInstruction()
    start_move.move_type = MoveInstruction.FREESPACE
    start_move.manipulator_info = manipulator_info
    start_move.profile = PROFILE
    start_move.waypoint.state.append(start_waypoint)
    program.instructions.append(start_move)

    target = JointWaypoint()
    target.joint_names = joint_names
    target.position = [
        start + math.radians(_delta_deg(name))
        for name, start in zip(joint_names, start_positions)
    ]
    move_1 = MoveInstruction()
    move_1.move_type = MoveInstruction.FREESPACE
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.joint.append(target)
    program.instructions.append(move_1)
    return program
