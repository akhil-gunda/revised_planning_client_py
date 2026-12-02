from pathlib import Path

import pytest

from revised_planning_client_py.robots import available_robots
from revised_planning_client_py.robots import load_robot
from revised_planning_client_py.robots import robot_file

ROBOTS = str(Path(__file__).resolve().parents[2] / 'robots')
REQUIRED = {
    'environment_name', 'manipulator', 'working_frame', 'tcp_frame',
    'manipulator_ik_solver', 'joint_names', 'controller_action',
}


def test_the_expected_robots_exist():
    assert available_robots(ROBOTS) == [
        'dual_fr3_both', 'dual_fr3_left', 'dual_fr3_right', 'ur5e',
    ]


@pytest.mark.parametrize('robot', ['dual_fr3_both', 'dual_fr3_left', 'dual_fr3_right', 'ur5e'])
def test_every_robot_file_sets_all_robot_values(robot):
    values = load_robot(robot, ROBOTS)
    assert REQUIRED <= set(values)
    assert len(set(values['joint_names'])) == len(values['joint_names'])


def test_each_robot_names_its_environment_and_joint_count():
    assert load_robot('ur5e', ROBOTS)['environment_name'] == 'simple_ur_cell'
    assert len(load_robot('ur5e', ROBOTS)['joint_names']) == 6
    for robot, count in (('dual_fr3_left', 7), ('dual_fr3_right', 7), ('dual_fr3_both', 14)):
        values = load_robot(robot, ROBOTS)
        assert values['environment_name'] == 'dual_fr3_cell'
        assert len(values['joint_names']) == count


def test_each_fr3_arm_uses_its_own_joints_tcp_and_controller():
    for side in ('left', 'right'):
        values = load_robot(f'dual_fr3_{side}', ROBOTS)
        assert values['manipulator'] == f'{side}_arm'
        assert values['tcp_frame'] == f'{side}_fr3_hand_tcp'
        assert all(name.startswith(f'{side}_fr3_joint') for name in values['joint_names'])
        assert values['controller_action'] == f'/{side}_arm_controller/follow_joint_trajectory'


def test_both_arms_is_plan_only():
    values = load_robot('dual_fr3_both', ROBOTS)
    assert values['manipulator'] == 'both_arms'
    assert values['controller_action'] == ''


def test_an_unknown_robot_names_the_ones_that_exist():
    with pytest.raises(ValueError, match='unknown robot.*dual_fr3_left.*ur5e'):
        robot_file('ur10', ROBOTS)
