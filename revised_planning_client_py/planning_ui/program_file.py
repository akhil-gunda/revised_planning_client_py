"""Write a program as a module of ``revised_planning_client_py/programs`` (three_waypoints style).

The file runs with the command-line client (``program:=<name>``) and loads back into the UI: the UI
calls its ``build_program()`` (see ``ros/program_loader.py``). Settings the client takes from its
config are module constants the UI reads back (PIPELINE, PROFILES_FILE). Move names and the pose a
joint target was pinned from travel in ``waypoint_name``. No ROS here: this only writes text.
"""

import keyword
import os
import re
from typing import List, Optional, Sequence

from revised_planning_client_py.planning_ui.model import CartesianTarget, Pose, Program

UI_MARKER = '# Written by the planning UI.'
_PINNED = re.compile(r'^(?P<name>.*?)\s*\[pinned from (?P<values>[-+0-9.eE ]+)\]$')
_NAME = re.compile(r'^[a-z][a-z0-9_]*$')


def check_module_name(name: str) -> None:
    if not _NAME.match(name) or keyword.iskeyword(name):
        raise ValueError(f'{name!r} is not a valid program name: use lower case letters, digits, _')


def may_overwrite(path: str) -> bool:
    """Only files the UI wrote (or new files) may be overwritten."""
    if not os.path.exists(path):
        return True
    with open(path, encoding='utf-8') as source:
        return any(line.startswith(UI_MARKER) for line in source.readlines()[:5])


def waypoint_name(name: str, pinned_from: Optional[Pose]) -> str:
    if pinned_from is None:
        return name
    values = (*pinned_from.position, *pinned_from.orientation)
    return f'{name} [pinned from {" ".join(_number(v) for v in values)}]'.strip()


def parse_waypoint_name(text: str):
    """(name, pinned_from or None) from a waypoint_name written by ``waypoint_name``."""
    match = _PINNED.match(text)
    if not match:
        return text, None
    values = [float(v) for v in match.group('values').split()]
    if len(values) != 7:
        return text, None
    return match.group('name'), Pose(tuple(values[:3]), tuple(values[3:]))


def _number(value: float) -> str:
    """Shortest text that reads back as exactly the same float."""
    value = float(value)
    return '0.0' if value == 0.0 else repr(value)


def _list(values: Sequence) -> str:
    return '[' + ', '.join(repr(v) if isinstance(v, str) else _number(v) for v in values) + ']'


def render(program: Program, description: str = '') -> str:
    """Source code of the program module."""
    lines: List[str] = [
        f'"""{description or "Program written by the planning UI."}"""',
        f'{UI_MARKER} Saving from the UI overwrites it: rename the file to keep hand edits.',
        '',
        'from tesseract_planning_instruction_msgs.msg import CartesianWaypoint',
        'from tesseract_planning_instruction_msgs.msg import CompositeInstruction',
        'from tesseract_planning_instruction_msgs.msg import JointWaypoint',
        'from tesseract_planning_instruction_msgs.msg import ManipulatorInfo',
        'from tesseract_planning_instruction_msgs.msg import MoveInstruction',
        'from tesseract_planning_instruction_msgs.msg import StateWaypoint',
        '',
        '# Loaded by the planning UI with the program; the command-line client takes these from its',
        '# config (task_name, profiles_file).',
        f'PIPELINE = {program.pipeline!r}',
        f'PROFILES_FILE = {program.profiles_file!r}',
        '# Profile of the whole program (from PROFILES_FILE).',
        f'PROFILE = {program.profile!r}',
        '# IK solver for the Cartesian waypoints; empty = the one of the robot file.',
        f'IK_SOLVER = {program.ik_solver!r}',
        '',
        '',
        'def build_program(joint_names, start_positions, manipulator_info):',
        '    """Return the program to plan."""',
        '    manipulator_info = ManipulatorInfo(',
        '        manipulator=manipulator_info.manipulator,',
        '        working_frame=manipulator_info.working_frame,',
        '        tcp_frame=manipulator_info.tcp_frame,',
        '        manipulator_ik_solver=IK_SOLVER or manipulator_info.manipulator_ik_solver,',
        '    )',
        '    program = CompositeInstruction()',
        '    program.profile = PROFILE',
        '    program.manipulator_info = manipulator_info',
        '',
        "    # --- Start: the arm's current joints, read from /joint_states ---",
        '    start_waypoint = StateWaypoint()',
        '    start_waypoint.joint_names = joint_names',
        '    start_waypoint.position = start_positions',
        '',
        '    start_move = MoveInstruction()',
        '    start_move.move_type = MoveInstruction.FREESPACE',
        '    start_move.manipulator_info = manipulator_info',
        '    start_move.profile = PROFILE',
        '    start_move.waypoint.state.append(start_waypoint)',
        '    program.instructions.append(start_move)',
    ]
    for number, move in enumerate(program.moves, start=1):
        wp = f'waypoint_{number}'
        mv = f'move_{number}'
        title = f'--- Move {number}' + (f': {move.name}' if move.name else '') + ' ---'
        lines += ['', f'    # {title}']
        if isinstance(move.target, CartesianTarget):
            pose = move.target.pose
            lines += [
                '    # Tool pose in manipulator_info.working_frame, in metres; quaternion (x, y, z, w).',
                f'    {wp} = CartesianWaypoint()',
            ]
            if move.name:
                lines.append(f'    {wp}.waypoint_name = {move.name!r}')
            for axis, value in zip('xyz', pose.position):
                lines.append(f'    {wp}.transform.position.{axis} = {_number(value)}')
            for axis, value in zip('xyzw', pose.orientation):
                lines.append(f'    {wp}.transform.orientation.{axis} = {_number(value)}')
            if move.target.has_tolerance:
                lines.append('    # Allowed error: dx, dy, dz (m), then rotation about x, y, z (rad).')
            if move.target.lower_tolerance:
                lines.append(f'    {wp}.lower_tolerances = {_list(move.target.lower_tolerance)}')
            if move.target.upper_tolerance:
                lines.append(f'    {wp}.upper_tolerances = {_list(move.target.upper_tolerance)}')
            kind = 'cartesian'
        else:
            target = move.target
            note = ' (pinned from a tool pose, see waypoint_name)' if target.pinned_from else ''
            lines += [f'    # Joint pose in rad{note}.', f'    {wp} = JointWaypoint()']
            name = waypoint_name(move.name, target.pinned_from)
            if name:
                lines.append(f'    {wp}.waypoint_name = {name!r}')
            lines += [
                f'    {wp}.joint_names = {_list(target.joint_names)}',
                f'    {wp}.position = {_list(target.positions)}',
            ]
            if target.lower_tolerance:
                lines.append(f'    {wp}.lower_tolerance = {_list(target.lower_tolerance)}')
            if target.upper_tolerance:
                lines.append(f'    {wp}.upper_tolerance = {_list(target.upper_tolerance)}')
            kind = 'joint'
        lines += [
            '',
            f'    {mv} = MoveInstruction()',
            f'    {mv}.move_type = MoveInstruction.{move.move_type}',
            f'    {mv}.manipulator_info = manipulator_info',
            f'    {mv}.profile = {move.profile!r}',
            f'    {mv}.waypoint.{kind}.append({wp})',
            f'    program.instructions.append({mv})',
        ]
    lines += ['    return program', '']
    return '\n'.join(lines)


def write(program: Program, path: str, description: str = '') -> None:
    check_module_name(os.path.splitext(os.path.basename(path))[0])
    if not may_overwrite(path):
        raise PermissionError(f'{path} was not written by the planning UI; save under another name')
    text = render(program, description)
    compile(text, path, 'exec')  # never leave a broken program behind
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as out:
        out.write(text)
    os.replace(temporary, path)
