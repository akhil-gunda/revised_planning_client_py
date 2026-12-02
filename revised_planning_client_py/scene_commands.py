"""Tesseract environment commands for a primitive scene object (tesseract_msgs).

An object is a link with one box, sphere or cylinder, on a fixed joint ``joint_<name>`` under a
parent link: ADD_LINK adds it, CHANGE_JOINT_ORIGIN moves it, REMOVE_LINK removes it. Shared by
modify_scene_client and the planning UI.
"""

from typing import Sequence
import uuid

from tesseract_msgs.msg import CollisionGeometry
from tesseract_msgs.msg import EnvironmentCommand
from tesseract_msgs.msg import Geometry
from tesseract_msgs.msg import Joint
from tesseract_msgs.msg import VisualGeometry

# shape -> the names of its size values (m)
SHAPES = {'box': ('x', 'y', 'z'), 'sphere': ('radius',), 'cylinder': ('radius', 'length')}
IDENTITY = (0.0, 0.0, 0.0, 1.0)  # quaternion x, y, z, w


def geometry_message(shape: str, size: Sequence[float]) -> Geometry:
    if shape not in SHAPES or len(size) != len(SHAPES[shape]):
        raise ValueError(f'a {shape} needs {", ".join(SHAPES.get(shape, ("an unknown shape",)))}')
    # The server parses the uuid; an empty one aborts it with boost::bad_lexical_cast.
    geometry = Geometry(uuid=str(uuid.uuid4()))
    if shape == 'sphere':
        geometry.type = Geometry.SPHERE
        geometry.sphere_radius = float(size[0])
    elif shape == 'cylinder':
        geometry.type = Geometry.CYLINDER
        geometry.cylinder_dimensions = [float(value) for value in size]
    else:
        geometry.type = Geometry.BOX
        geometry.box_dimensions = [float(value) for value in size]
    return geometry


def _set_pose(pose_msg, position: Sequence[float], orientation: Sequence[float]) -> None:
    pose_msg.position.x, pose_msg.position.y, pose_msg.position.z = (float(v) for v in position)
    (pose_msg.orientation.x, pose_msg.orientation.y, pose_msg.orientation.z,
     pose_msg.orientation.w) = (float(v) for v in orientation)


def add_command(name: str, shape: str, size: Sequence[float], parent: str, position: Sequence[float],
                orientation: Sequence[float] = IDENTITY, replace: bool = False) -> EnvironmentCommand:
    """ADD_LINK with a fixed joint under ``parent``; ``replace``: an object of the same name."""
    geometry = geometry_message(shape, size)
    visual = VisualGeometry(name=f'{name}_visual', geometry=geometry)
    visual.origin.orientation.w = 1.0
    visual.material.name = f'{name}_material'
    visual.material.color.r = 1.0
    visual.material.color.a = 1.0
    collision = CollisionGeometry(name=f'{name}_collision', geometry=geometry)
    collision.origin.orientation.w = 1.0

    command = EnvironmentCommand(command=EnvironmentCommand.ADD_LINK, add_replace_allowed=replace)
    command.add_link.name = name
    command.add_link.inertial.origin.orientation.w = 1.0
    command.add_link.inertial.empty = True
    command.add_link.visual.append(visual)
    command.add_link.collision.append(collision)
    joint = command.add_joint
    joint.name = f'joint_{name}'
    joint.type = Joint.FIXED
    joint.axis = [0.0, 0.0, 1.0]
    joint.parent_link_name = parent
    joint.child_link_name = name
    joint.limits.empty = True
    joint.dynamics.empty = True
    joint.safety.empty = True
    joint.calibration.empty = True
    joint.mimic.empty = True
    _set_pose(joint.parent_to_joint_origin_transform, position, orientation)
    return command


def move_command(joint_name: str, position: Sequence[float],
                 orientation: Sequence[float]) -> EnvironmentCommand:
    """CHANGE_JOINT_ORIGIN: the pose of the object's fixed joint in its parent link."""
    command = EnvironmentCommand(command=EnvironmentCommand.CHANGE_JOINT_ORIGIN,
                                 change_joint_origin_name=joint_name)
    _set_pose(command.change_joint_origin_pose, position, orientation)
    return command


def remove_command(name: str) -> EnvironmentCommand:
    """REMOVE_LINK: also removes what is attached below the link."""
    return EnvironmentCommand(command=EnvironmentCommand.REMOVE_LINK, remove_link=name)
