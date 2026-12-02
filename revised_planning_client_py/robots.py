"""The robot files in robots/: everything that belongs to the robot, not to a task.

A robot file is a ROS parameter file (`/**: ros__parameters:`) with the manipulator group, frames,
IK solver, joint names, the controller action that drives it and the name of the environment the
planning server must be running. The launch files pass it before the task config, so a task config
only chooses what to plan (program, profiles, pipeline) and can still override any robot value.
"""

import os
from typing import Dict, List, Optional

from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml

PACKAGE = 'revised_planning_client_py'
DEFAULT_ROBOT = 'ur5e'


def robots_dir() -> str:
    return os.path.join(get_package_share_directory(PACKAGE), 'robots')


def available_robots(directory: Optional[str] = None) -> List[str]:
    directory = directory or robots_dir()
    return sorted(
        name[:-len('.yaml')] for name in os.listdir(directory) if name.endswith('.yaml')
    )


def robot_file(robot: str, directory: Optional[str] = None) -> str:
    """Path of robots/<robot>.yaml; a clear error naming the robots that exist."""
    directory = directory or robots_dir()
    path = os.path.join(directory, f'{robot}.yaml')
    if not os.path.isfile(path):
        raise ValueError(
            f"unknown robot '{robot}'; available: {', '.join(available_robots(directory))}"
        )
    return path


def load_robot(robot: str, directory: Optional[str] = None) -> Dict:
    """The parameters of a robot file, e.g. load_robot('ur5e')['joint_names']."""
    with open(robot_file(robot, directory), encoding='utf-8') as stream:
        return yaml.safe_load(stream)['/**']['ros__parameters']


def declare_required(
    node: Node, name: str, parameter_type: Parameter.Type, allow_empty: bool = False
):
    """Declare a parameter that has no default and return its value.

    Robot values have no default on purpose: a node started without a robot file must stop,
    not plan or move a robot nobody chose. allow_empty accepts '' (a robot file that sets it
    empty on purpose, e.g. no controller_action); the caller then handles it.
    """
    value = node.declare_parameter(name, parameter_type).value
    is_empty = value is not None and not isinstance(value, (int, float)) and len(value) == 0
    if value is None or (is_empty and not allow_empty):
        raise ValueError(
            f"parameter '{name}' is not set. Start the node with a robot file, "
            f"e.g. robot:=<{'|'.join(available_robots())}> in the launch file."
        )
    return value
