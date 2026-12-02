import importlib
import math
import pathlib

import pytest
from tesseract_planning_instruction_msgs.msg import (
    CompositeInstruction,
    ManipulatorInfo,
    MoveInstruction,
)

from revised_planning_client_py.profiles import check_profile_names, load_profiles

ROOT = pathlib.Path(__file__).resolve().parents[2]
JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
# program -> number of moves, including the start
PROGRAMS = {
    'three_waypoints': 4,
    'constraint_ee_down': 7,
    'collision': 3,
}


def build(name):
    module = importlib.import_module(f'revised_planning_client_py.programs.{name}')
    if hasattr(module, 'START_POSITION'):
        module.START_POSITION = (0.0, 0.0, 0.0)  # the user sets the real one
    return module.build_program(JOINTS, [0.0] * 6, ManipulatorInfo(manipulator='ur_arm'))


@pytest.mark.parametrize('name, moves', PROGRAMS.items())
def test_program_starts_where_the_arm_is_then_moves_to_poses(name, moves):
    program = build(name)
    assert isinstance(program, CompositeInstruction)
    assert len(program.instructions) == moves
    start, *targets = program.instructions
    assert list(start.waypoint.state[0].joint_names) == JOINTS
    assert list(start.waypoint.state[0].position) == [0.0] * 6
    for move in targets:
        assert len(move.waypoint.cartesian) == 1
        orientation = move.waypoint.cartesian[0].transform.orientation
        norm = math.sqrt(sum(v * v for v in (orientation.x, orientation.y, orientation.z, orientation.w)))
        assert norm == pytest.approx(1.0)


@pytest.mark.parametrize('name', PROGRAMS)
def test_profile_names_are_defined_in_the_programs_profile_file(name):
    program = build(name)
    profiles_file = ROOT / 'profiles' / f'{name}_profile.yaml'
    if not profiles_file.exists():
        check_profile_names(program, load_profiles(str(ROOT / 'config' / 'planner_profiles.yaml')))
        return
    check_profile_names(program, load_profiles(str(profiles_file)))
    assert program.profile != 'DEFAULT'
    # every planner entry is under the program's name, or MinLength etc. would be ignored
    import yaml
    entries = yaml.safe_load(profiles_file.read_text())['profiles']
    assert all(program.profile in names for names in entries.values())


def test_constraint_line_is_linear_after_the_approach_with_free_yaw():
    program = build('constraint_ee_down')
    moves = program.instructions[1:]
    assert [m.move_type for m in moves] == [MoveInstruction.FREESPACE] + [MoveInstruction.LINEAR] * 5
    waypoint = moves[0].waypoint.cartesian[0]
    assert list(waypoint.lower_tolerances) == [0.0, 0.0, 0.0, 0.0, 0.0, -2.4]
    assert list(waypoint.upper_tolerances) == [0.0, 0.0, 0.0, 0.0, 0.0, 2.4]
    ys = [m.waypoint.cartesian[0].transform.position.y for m in moves]
    assert ys == pytest.approx([-0.2, -0.12, -0.04, 0.04, 0.12, 0.2])


def test_go_ready_is_one_joint_move_from_the_start_to_the_ready_pose():
    module = importlib.import_module('revised_planning_client_py.programs.go_ready')
    joint_names = list(module.READY)
    program = module.build_program(joint_names, [0.1] * 6, ManipulatorInfo(manipulator='ur_arm'))

    start, target = program.instructions
    assert list(start.waypoint.state[0].position) == [0.1] * 6
    assert len(target.waypoint.joint) == 1 and not target.waypoint.cartesian
    goal = target.waypoint.joint[0]
    assert list(goal.joint_names) == joint_names
    assert list(goal.position) == [module.READY[name] for name in joint_names]
    check_profile_names(program, load_profiles(str(ROOT / 'config' / 'planner_profiles.yaml')))
