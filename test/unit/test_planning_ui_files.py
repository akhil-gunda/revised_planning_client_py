"""The files the planning UI reads and writes: programs and profiles."""
import glob
import importlib.util
import os

import pytest
from tesseract_planning_instruction_msgs.msg import ManipulatorInfo

from revised_planning_client_py.planning_ui import profile_fields, program_file
from revised_planning_client_py.planning_ui.model import CartesianTarget, LINEAR, Move, Pose, Program
from revised_planning_client_py.planning_ui.profile_set import ProfileSet
from revised_planning_client_py.planning_ui.ros import program_loader
from revised_planning_client_py.planning_ui.ros.messages import from_composite, manipulator_info, to_composite
from revised_planning_client_py.profiles import fill_message

PACKAGE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint',
          'wrist_3_joint']
START = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
INFO = ManipulatorInfo(manipulator='ur_arm', working_frame='base_link', tcp_frame='tool0',
                       manipulator_ik_solver='URInvKin')


def sample_program():
    program = Program(pipeline='OMPLPipeline', ik_solver='KDLInvKinChainLMA')
    program.add(Move(CartesianTarget(Pose((-0.2, 0.7, 0.35), (0.0, 1.0, 0.0, 0.0))),
                     profile='FREESPACE_TABLE', name="it's above"))
    program.add(Move(CartesianTarget(Pose((-0.2, 0.4, 0.35), (0.0, 1.0, 0.0, 0.0))), move_type=LINEAR))
    program.pin(1, JOINTS, [1.6, -1.0, 1.2, -1.7, -1.57, -3.05])
    program.add(Move(CartesianTarget(Pose((0.0, 0.4, 0.35), (0.0, 1.0, 0.0, 0.0)),
                                     (0.0, 0.0, 0.0, 0.0, 0.0, -2.4), (0.0, 0.0, 0.0, 0.0, 0.0, 2.4))))
    return program


def test_a_saved_program_sends_what_the_ui_sends_and_loads_back(tmp_path):
    program = sample_program()
    path = str(tmp_path / 'ui_test_program.py')
    program_file.write(program, path)
    spec = importlib.util.spec_from_file_location('written', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    from_file = module.build_program(JOINTS, START, INFO)
    assert from_file == to_composite(program, JOINTS, START,
                                     manipulator_info(program, 'ur_arm', 'base_link', 'tool0'))
    assert from_composite(from_file).moves == program.moves  # names and the pinned pose included


def test_saving_a_program_never_overwrites_a_hand_written_one(tmp_path):
    hand_written = tmp_path / 'three_waypoints.py'
    hand_written.write_text('# mine\n')
    with pytest.raises(PermissionError):
        program_file.write(sample_program(), str(hand_written))
    assert hand_written.read_text() == '# mine\n'


def test_saving_profiles_never_overwrites_a_hand_written_file(tmp_path):
    hand_written = tmp_path / 'hand.yaml'
    hand_written.write_text('# mine\nprofiles: {}\n')
    profiles = ProfileSet({'T': {'A': {'min_length': {'min_length': 5}}}})
    with pytest.raises(PermissionError):
        profiles.save(str(hand_written))
    assert hand_written.read_text().startswith('# mine')
    saved = str(tmp_path / 'ui.yaml')
    profiles.save(saved)
    assert ProfileSet.load(saved).spec == profiles.spec


def test_a_yaml_anchor_does_not_tie_two_profiles_together(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text('profiles:\n  T:\n    A:\n      min_length: &m {min_length: 5}\n'
                    '    B:\n      min_length: *m\n')
    profiles = ProfileSet.load(str(path))
    profiles.spec['T']['A']['min_length']['min_length'] = 9
    assert profiles.entry('T', 'B', 'min_length') == {'min_length': 5}


def test_every_setting_of_the_profile_files_reads_back():
    files = glob.glob(os.path.join(PACKAGE, 'profiles', '*.yaml'))
    for path in files + [os.path.join(PACKAGE, 'config', 'planner_profiles.yaml')]:
        for namespace, names in ProfileSet.load(path).spec.items():
            for name, types in names.items():
                for profile_type, settings in types.items():
                    message = fill_message(profile_fields.profile_class(profile_type)(), settings)
                    again = fill_message(profile_fields.profile_class(profile_type)(),
                                         profile_fields.to_plain(message))
                    assert again == message, f'{path}: {namespace}.{name}.{profile_type}'


@pytest.mark.parametrize('name', ['collision', 'constraint_ee_down', 'go_ready', 'three_waypoints',
                                  'whiteboard_write'])
def test_opening_a_hand_written_program_keeps_all_it_sends(name):
    loaded = program_loader.load(name, JOINTS, START, INFO)
    assert loaded.not_kept == []
    if name == 'constraint_ee_down':  # its tolerances were once dropped
        assert loaded.program.moves[0].target.upper_tolerance == (0.0, 0.0, 0.0, 0.0, 0.0, 2.4)
        assert loaded.program.profiles_file == 'profiles/constraint_ee_down_profile.yaml'


def test_opening_refuses_other_joints_and_reports_what_it_cannot_keep(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match='another robot'):
        program_loader.load('go_ready', [f'other_{i}' for i in range(6)], START, INFO)
    source = open(os.path.join(program_loader.programs_dir(), 'three_waypoints.py')).read()
    odd = tmp_path / 'odd.py'
    odd.write_text(source.replace('    return program', "    program.instructions[2].manipulator_info = "
                                  "type(manipulator_info)(manipulator='other')\n    return program"))
    monkeypatch.setattr(program_loader, '_found', {'odd': str(odd)})
    assert program_loader.load('odd', JOINTS, START, INFO).not_kept == ['waypoint 2: its own manipulator settings']
