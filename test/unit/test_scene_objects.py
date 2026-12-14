import math
from pathlib import Path

import pytest
from tesseract_msgs.msg import EnvironmentCommand, Joint

from revised_planning_client_py import scene_commands
from revised_planning_client_py.planning_ui import scene_objects
from revised_planning_client_py.planning_ui.model import Pose

SCENES = str(Path(__file__).resolve().parents[2] / 'scenes')


def _added(name, shape='box', size=(0.1, 0.2, 0.3), parent='base_link', position=(1.0, 0.0, 0.5)):
    command = scene_commands.add_command(name, shape, size, parent, position)
    return command, command.add_joint


def _fixed(parent, child):
    return Joint(name=f'j_{child}', type=Joint.FIXED, parent_link_name=parent, child_link_name=child)


def test_only_links_added_by_add_link_and_still_there_are_objects():
    add_a, joint_a = _added('a')
    add_gone, _ = _added('gone')
    add_ball, joint_ball = _added('ball', 'sphere', (0.05,), parent='a')
    joints = [_fixed('world', 'table'), joint_a, joint_ball]

    objects = scene_objects.find_objects([add_a, add_gone, add_ball], joints, ['world', 'table', 'a', 'ball'])

    assert [(o.name, o.shape, o.parent, o.below) for o in objects] == [
        ('a', 'box', 'base_link', ('ball',)), ('ball', 'sphere', 'a', ())]
    assert objects[0].size == pytest.approx((0.1, 0.2, 0.3))
    assert objects[0].pose.position == (1.0, 0.0, 0.5)
    assert objects[0].joint_name == 'joint_a'


def test_an_object_moved_to_another_parent_shows_where_it_is_now():
    add, _ = _added('a')
    now = _fixed('tool0', 'a')

    [item] = scene_objects.find_objects([add], [now], ['tool0', 'a'])

    assert (item.parent, item.joint_name) == ('tool0', 'j_a')


def test_a_link_on_a_moving_joint_is_not_offered():
    add, joint = _added('a')
    joint.type = Joint.REVOLUTE

    assert scene_objects.find_objects([add], [joint], ['a']) == []


def test_move_and_remove_are_the_tesseract_commands():
    move = scene_commands.move_command('joint_a', (1, 2, 3), (0, 0, 0, 1))
    remove = scene_commands.remove_command('a')

    assert move.command == EnvironmentCommand.CHANGE_JOINT_ORIGIN
    assert (move.change_joint_origin_name, move.change_joint_origin_pose.position.z) == ('joint_a', 3.0)
    assert (remove.command, remove.remove_link) == (EnvironmentCommand.REMOVE_LINK, 'a')


def test_every_geometry_has_a_uuid_because_the_server_needs_one():
    command, _ = _added('a')

    assert len(command.add_link.collision[0].geometry.uuid) == 36


@pytest.mark.parametrize('name, shape, size, parent, reason', [
    ('table', 'box', (1, 1, 1), 'world', 'already is a link'),
    ('1st', 'box', (1, 1, 1), 'world', 'start with a letter'),
    ('a', 'box', (1, 1, 1), 'nowhere', 'no link'),
    ('a', 'box', (1, 1), 'world', 'positive'),
    ('a', 'sphere', (0.0,), 'world', 'positive'),
    ('a', 'cylinder', (math.nan, 1.0), 'world', 'positive'),
    ('a', 'cone', (1.0,), 'world', 'shape'),
])
def test_what_cannot_be_added_is_said(name, shape, size, parent, reason):
    assert reason in scene_objects.problem(name, shape, size, parent, Pose(), ['world', 'table'])


@pytest.mark.parametrize('name', ['collision_scene', 'pick_box'])
def test_the_hand_written_scene_files_are_read_and_not_overwritten(name):
    item = scene_objects.read_scene_file(name, SCENES)

    assert (item.shape, item.parent, len(item.size)) == ('box', 'base_link', 3)
    assert item.pose.orientation == (0.0, 0.0, 0.0, 1.0)


def test_a_saved_object_reads_back_and_only_ui_files_are_overwritten(tmp_path):
    pose = Pose.from_rpy((0.1, -0.2, 0.3), 0.1, 0.2, 0.3)
    saved = scene_objects.SceneObject('tool-box', 'cylinder', (0.05, 0.2), 'base_link', 'joint_tool-box', pose)

    scene_objects.write_scene_file(saved, 'revised_planning_server', str(tmp_path))
    scene_objects.write_scene_file(saved, 'revised_planning_server', str(tmp_path))
    item = scene_objects.read_scene_file('tool-box', str(tmp_path))

    assert (item.name, item.shape, item.size, item.parent) == ('tool-box', 'cylinder', (0.05, 0.2), 'base_link')
    assert item.pose.rpy() == pytest.approx((0.1, 0.2, 0.3), abs=1e-5)
    (tmp_path / 'mine.yaml').write_text('modify_scene_client: {}\n')
    with pytest.raises(PermissionError):
        scene_objects.write_scene_file(saved._replace(name='mine'), 'ns', str(tmp_path))
    with pytest.raises(ValueError):
        scene_objects.read_scene_file('mine', str(tmp_path))
