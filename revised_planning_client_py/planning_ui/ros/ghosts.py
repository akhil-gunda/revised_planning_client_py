"""See-through robots in RViz (MarkerArray): the link meshes at given link poses."""

from typing import Dict, Iterable, Sequence, Tuple

from builtin_interfaces.msg import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tesseract_planning_kinematics_msgs.msg import LinkVisual
from visualization_msgs.msg import Marker, MarkerArray

from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.ros.geometry import compose
from revised_planning_client_py.planning_ui.ros.kinematics_client import Visual, pose_to_msg

GREEN = (0.1, 0.9, 0.2, 0.6)
RED = (1.0, 0.1, 0.1, 0.65)
BLUE = (0.2, 0.5, 1.0, 0.55)
ORANGE = (1.0, 0.6, 0.1, 0.45)

_TYPES = {LinkVisual.MESH: Marker.MESH_RESOURCE, LinkVisual.BOX: Marker.CUBE,
          LinkVisual.CYLINDER: Marker.CYLINDER, LinkVisual.SPHERE: Marker.SPHERE}


class GhostPublisher:
    TOPIC = '/planning_ui/ghosts'

    def __init__(self, node):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = node.create_publisher(MarkerArray, self.TOPIC, qos)
        self._node = node
        self._visuals: Dict[str, Tuple[Visual, ...]] = {}
        self._shown: Dict[str, int] = {}  # namespace -> markers published
        self.frame = 'world'

    def set_visuals(self, visuals: Iterable[Visual], frame: str) -> None:
        by_link: Dict[str, list] = {}
        seen = set()
        for visual in visuals:
            key = (visual.link_name, visual.mesh_path, visual.origin)
            if key in seen:  # a .dae with several meshes appears once per mesh
                continue
            seen.add(key)
            by_link.setdefault(visual.link_name, []).append(visual)
        self._visuals = {k: tuple(v) for k, v in by_link.items()}
        self.frame = frame
        self.clear_all()

    def show(self, namespace: str, link_names: Sequence[str], link_poses: Sequence[Pose],
             color=GREEN) -> None:
        markers = MarkerArray()
        stamp = self._node.get_clock().now().to_msg()
        number = 0
        for link, link_pose in zip(link_names, link_poses):
            for visual in self._visuals.get(link, ()):
                marker = Marker()
                marker.header.frame_id = self.frame
                marker.header.stamp = stamp
                marker.ns = namespace
                marker.id = number
                marker.action = Marker.ADD
                marker.type = _TYPES.get(visual.kind, Marker.MESH_RESOURCE)
                marker.pose = pose_to_msg(compose(link_pose, visual.origin))
                d = visual.dimensions
                if visual.kind == LinkVisual.MESH:
                    marker.mesh_resource = 'file://' + visual.mesh_path
                    marker.scale.x, marker.scale.y, marker.scale.z = d
                elif visual.kind == LinkVisual.BOX:
                    marker.scale.x, marker.scale.y, marker.scale.z = d
                elif visual.kind == LinkVisual.CYLINDER:
                    marker.scale.x = marker.scale.y = 2 * d[0]
                    marker.scale.z = d[1]
                else:
                    marker.scale.x = marker.scale.y = marker.scale.z = 2 * d[0]
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
                marker.lifetime = Duration()
                markers.markers.append(marker)
                number += 1
        for stale in range(number, self._shown.get(namespace, 0)):
            markers.markers.append(Marker(ns=namespace, id=stale, action=Marker.DELETE))
        self._shown[namespace] = number
        self._publisher.publish(markers)

    def clear(self, namespace: str) -> None:
        self.show(namespace, (), ())

    def clear_all(self) -> None:
        self._publisher.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self._shown.clear()
