"""The scene objects of the planning server's environment, and the files of scenes/.

Which objects there are comes from Tesseract: a link is an object when an ADD_LINK command since
the environment was loaded added it with one box, sphere or cylinder, and it is still there on a
fixed joint. Robot links come from the URDF, not from ADD_LINK, so they are never listed.

A scene file is one of the project's scenes/*.yaml (the parameter file of modify_scene_client,
one object each). That format is this project's, not Tesseract's. No ROS calls, no widgets.
"""

import math
import os
import re
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

from tesseract_msgs.msg import EnvironmentCommand, Geometry, Joint
import yaml

from revised_planning_client_py import scene_commands
from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.paths import source_dir
from revised_planning_client_py.planning_ui.program_file import UI_MARKER, may_overwrite

SCENE_NODE = 'modify_scene_client'
_NAME = re.compile(r'^[A-Za-z][A-Za-z0-9_-]*$')
_SHAPE_OF_TYPE = {Geometry.BOX: 'box', Geometry.SPHERE: 'sphere', Geometry.CYLINDER: 'cylinder'}


class SceneObject(NamedTuple):
    name: str
    shape: str                    # box, sphere, cylinder
    size: Tuple[float, ...]       # m, as scene_commands.SHAPES names them
    parent: str                   # link
    joint_name: str
    pose: Pose                    # of the object in its parent link
    below: Tuple[str, ...] = ()   # links attached below it: removed with it


def _pose(msg) -> Pose:
    return Pose((msg.position.x, msg.position.y, msg.position.z),
                (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w))


def _shape_of(link) -> Optional[Tuple[str, Tuple[float, ...]]]:
    """The one primitive of a link whose geometry sits at its origin, else None."""
    if len(link.collision) != 1:
        return None
    collision = link.collision[0]
    shape = _SHAPE_OF_TYPE.get(collision.geometry.type)
    origin = _pose(collision.origin)
    if shape is None or any(abs(v) > 1e-9 for v in (*origin.position, *origin.orientation[:3])):
        return None
    geometry = collision.geometry
    size = {'box': geometry.box_dimensions, 'cylinder': geometry.cylinder_dimensions,
            'sphere': [geometry.sphere_radius]}[shape]
    return shape, tuple(float(v) for v in size)


def find_objects(changes: Sequence[EnvironmentCommand], joints: Sequence[Joint],
                 link_names: Sequence[str]) -> List[SceneObject]:
    """``changes``: the environment's commands after the first (its URDF); ``joints`` and
    ``link_names``: the environment now."""
    added = {c.add_link.name: c.add_link for c in changes if c.command == EnvironmentCommand.ADD_LINK}
    above = {j.child_link_name: j for j in joints}
    children: Dict[str, List[str]] = {}
    for joint in joints:
        children.setdefault(joint.parent_link_name, []).append(joint.child_link_name)

    def below(name: str) -> Tuple[str, ...]:
        found: List[str] = []
        for child in sorted(children.get(name, [])):
            found.extend((child, *below(child)))
        return tuple(found)

    objects = []
    for name in sorted(set(added) & set(link_names)):
        joint, shape = above.get(name), _shape_of(added[name])
        if joint is None or joint.type != Joint.FIXED or shape is None:
            continue
        objects.append(SceneObject(name, shape[0], shape[1], joint.parent_link_name, joint.name,
                                   _pose(joint.parent_to_joint_origin_transform), below(name)))
    return objects


def problem(name: str, shape: str, size: Sequence[float], parent: str, pose: Pose,
            link_names: Sequence[str]) -> Optional[str]:
    """Why a new object cannot be added, or None."""
    if not _NAME.match(name):
        return 'the name must start with a letter and hold only letters, digits, _ and -'
    if name in link_names:
        return f"there already is a link '{name}'"
    if parent not in link_names:
        return f"there is no link '{parent}' to attach to"
    return size_problem(shape, size) or pose_problem(pose)


def size_problem(shape: str, size: Sequence[float]) -> Optional[str]:
    names = scene_commands.SHAPES.get(shape)
    if names is None:
        return f"the shape must be one of {', '.join(scene_commands.SHAPES)}"
    if len(size) != len(names) or not all(math.isfinite(v) and v > 0 for v in size):
        return f'a {shape} needs positive {", ".join(names)}'
    return None


def pose_problem(pose: Pose) -> Optional[str]:
    if not all(math.isfinite(v) for v in (*pose.position, *pose.orientation)):
        return 'the pose has a value that is not a number'
    return None


# --- scenes/*.yaml ------------------------------------------------------------------------

class SceneFile(NamedTuple):
    name: str
    shape: str
    size: Tuple[float, ...]
    parent: str
    pose: Pose


def scene_dir() -> str:
    return os.path.join(source_dir(), 'scenes')


def scene_files(directory: Optional[str] = None) -> List[str]:
    directory = directory or scene_dir()
    if not os.path.isdir(directory):
        return []
    return sorted(n[:-len('.yaml')] for n in os.listdir(directory) if n.endswith('.yaml'))


def read_scene_file(name: str, directory: Optional[str] = None) -> SceneFile:
    """The object of scenes/<name>.yaml, whatever its modify_scene says."""
    path = os.path.join(directory or scene_dir(), f'{name}.yaml')
    with open(path, encoding='utf-8') as source:
        content = yaml.safe_load(source) or {}
    try:
        values = content[SCENE_NODE]['ros__parameters']
        shape = values['collision_object_shape']
        position = [float(v) for v in values['collision_object_position']]
        roll, pitch, yaw = (float(v) for v in values.get('collision_object_orientation', (0.0, 0.0, 0.0)))
        item = SceneFile(str(values['collision_object_name']), str(shape),
                         tuple(float(v) for v in values['collision_object_size']),
                         str(values['collision_object_parent']), Pose.from_rpy(position, roll, pitch, yaw))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'{name}.yaml is not a scene file of one object: {error!r}') from error
    if len(position) != 3:
        raise ValueError(f'{name}.yaml: collision_object_position needs x, y, z')
    return item


def write_scene_file(item: SceneObject, monitor_namespace: str, directory: Optional[str] = None) -> str:
    """Writes scenes/<object name>.yaml; only over a file the UI wrote. Returns the path."""
    if not _NAME.match(item.name):
        raise ValueError(f"'{item.name}' cannot be a file name")
    path = os.path.join(directory or scene_dir(), f'{item.name}.yaml')
    if not may_overwrite(path):
        raise PermissionError(f'scenes/{item.name}.yaml was not written by the planning UI: it is not overwritten')

    def numbers(values) -> str:
        return '[' + ', '.join(repr(round(float(v), 6) + 0.0) for v in values) + ']'

    text = f"""{UI_MARKER}
# Add it with: ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:={item.name}
# (after one build of the package), or Load on the planning UI's Scene tab.
{SCENE_NODE}:
  ros__parameters:
    monitor_namespace: {monitor_namespace}
    request_timeout: 10.0
    modify_scene: add # add|remove
    collision_object_name: {item.name}
    collision_object_shape: {item.shape} # sphere, cylinder or box
    collision_object_size: {numbers(item.size)} # sphere [radius]; cylinder [radius, length]; box [x, y, z]
    collision_object_position: {numbers(item.pose.position)} # in collision_object_parent
    collision_object_orientation: {numbers(item.pose.rpy())} # roll, pitch, yaw (rad)
    collision_object_parent: {item.parent}
    collision_object_replace: true # adding an existing name replaces it instead of failing
"""
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as out:
        out.write(text)
    os.replace(temporary, path)
    return path
