"""Program model <-> tesseract_planning_instruction_msgs. Mirrors program_file.render exactly."""

from typing import Sequence

from tesseract_planning_instruction_msgs.msg import CartesianWaypoint
from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import JointWaypoint
from tesseract_planning_instruction_msgs.msg import ManipulatorInfo
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

from revised_planning_client_py.planning_ui.model import (
    CartesianTarget, FREESPACE, JointTarget, LINEAR, Move, Pose, Program, tolerance)
from revised_planning_client_py.planning_ui.program_file import parse_waypoint_name, waypoint_name

_MOVE_TYPES = {FREESPACE: MoveInstruction.FREESPACE, LINEAR: MoveInstruction.LINEAR}


def manipulator_info(program: Program, manipulator: str, working_frame: str, tcp_frame: str,
                     default_ik_solver: str = '') -> ManipulatorInfo:
    return ManipulatorInfo(
        manipulator=manipulator,
        working_frame=working_frame,
        tcp_frame=tcp_frame,
        manipulator_ik_solver=program.ik_solver or default_ik_solver,
    )


def to_composite(program: Program, joint_names: Sequence[str], start_positions: Sequence[float],
                 info: ManipulatorInfo) -> CompositeInstruction:
    composite = CompositeInstruction()
    composite.profile = program.profile
    composite.manipulator_info = info

    start = StateWaypoint(joint_names=list(joint_names), position=[float(v) for v in start_positions])
    start_move = MoveInstruction(move_type=MoveInstruction.FREESPACE, manipulator_info=info, profile=program.profile)
    start_move.waypoint.state.append(start)
    composite.instructions.append(start_move)

    for move in program.moves:
        instruction = MoveInstruction(move_type=_MOVE_TYPES[move.move_type], manipulator_info=info, profile=move.profile)
        if isinstance(move.target, CartesianTarget):
            waypoint = CartesianWaypoint(waypoint_name=move.name)
            waypoint.transform.position.x, waypoint.transform.position.y, waypoint.transform.position.z = (
                float(v) for v in move.target.pose.position)
            o = waypoint.transform.orientation
            o.x, o.y, o.z, o.w = (float(v) for v in move.target.pose.orientation)
            if move.target.lower_tolerance:
                waypoint.lower_tolerances = list(move.target.lower_tolerance)
            if move.target.upper_tolerance:
                waypoint.upper_tolerances = list(move.target.upper_tolerance)
            instruction.waypoint.cartesian.append(waypoint)
        else:
            waypoint = JointWaypoint(
                waypoint_name=waypoint_name(move.name, move.target.pinned_from),
                joint_names=list(move.target.joint_names),
                position=[float(v) for v in move.target.positions],
                lower_tolerance=list(move.target.lower_tolerance),
                upper_tolerance=list(move.target.upper_tolerance),
            )
            instruction.waypoint.joint.append(waypoint)
        composite.instructions.append(instruction)
    return composite


def from_composite(composite: CompositeInstruction) -> Program:
    """The moves after the start, the program profile and the IK solver of a composite."""
    program = Program(profile=composite.profile or 'DEFAULT',
                      ik_solver=composite.manipulator_info.manipulator_ik_solver)
    types = {v: k for k, v in _MOVE_TYPES.items()}
    for number, instruction in enumerate(composite.instructions):
        waypoint = instruction.waypoint
        if number == 0 and waypoint.state:
            continue  # the start
        move_type = types.get(instruction.move_type)
        if move_type is None:
            raise ValueError(f'move {number}: unsupported move_type {instruction.move_type}')
        if waypoint.cartesian:
            c = waypoint.cartesian[0]
            pose = Pose((c.transform.position.x, c.transform.position.y, c.transform.position.z),
                        (c.transform.orientation.x, c.transform.orientation.y,
                         c.transform.orientation.z, c.transform.orientation.w))
            target = CartesianTarget(pose, tolerance(c.lower_tolerances), tolerance(c.upper_tolerances))
            name = c.waypoint_name
        elif waypoint.joint or waypoint.state:
            j = waypoint.joint[0] if waypoint.joint else waypoint.state[0]
            name, pinned = parse_waypoint_name(j.waypoint_name if waypoint.joint else '')
            limits = (tolerance(j.lower_tolerance), tolerance(j.upper_tolerance)) if waypoint.joint else ((), ())
            target = JointTarget(tuple(j.joint_names), tuple(float(v) for v in j.position), pinned, *limits)
        else:
            raise ValueError(f'move {number}: empty waypoint')
        program.moves.append(Move(target, move_type, instruction.profile or 'DEFAULT', name))
    return program
