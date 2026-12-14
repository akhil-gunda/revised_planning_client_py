"""Interactive markers for the waypoints. RViz: InteractiveMarkers display, namespace
/planning_ui/waypoints.

Cartesian waypoints get a 6-DOF handle; joint waypoints a non-draggable marker at their FK pose
(click to select). Feedback runs on the ROS thread: ``on_drag(index, pose, final)`` and
``on_select(index)``.
"""

from typing import Callable, Optional, Sequence

from interactive_markers import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.ros.kinematics_client import pose_from_msg, pose_to_msg

NAMESPACE = 'planning_ui/waypoints'


def _axis_controls(marker: InteractiveMarker) -> None:
    for name, (w, x, y, z) in (('x', (1.0, 1.0, 0.0, 0.0)), ('y', (1.0, 0.0, 1.0, 0.0)), ('z', (1.0, 0.0, 0.0, 1.0))):
        for mode, prefix in ((InteractiveMarkerControl.MOVE_AXIS, 'move_'),
                             (InteractiveMarkerControl.ROTATE_AXIS, 'rotate_')):
            control = InteractiveMarkerControl()
            control.name = prefix + name
            control.orientation.w, control.orientation.x, control.orientation.y, control.orientation.z = w, x, y, z
            control.interaction_mode = mode
            marker.controls.append(control)


def _visual(selected: bool, cartesian: bool, label: str) -> InteractiveMarkerControl:
    control = InteractiveMarkerControl()
    control.always_visible = True
    control.interaction_mode = InteractiveMarkerControl.BUTTON
    control.name = 'select'
    # The tool axis (z), so the orientation is visible.
    arrow = Marker(type=Marker.ARROW)
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.012, 0.012
    arrow.pose.orientation.y = -0.7071068
    arrow.pose.orientation.w = 0.7071068  # x -> z
    sphere = Marker(type=Marker.SPHERE)
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
    color = (1.0, 0.8, 0.0, 1.0) if selected else ((0.2, 0.6, 1.0, 0.9) if cartesian else (0.6, 0.6, 0.6, 0.9))
    for m in (arrow, sphere):
        m.color.r, m.color.g, m.color.b, m.color.a = color
    text = Marker(type=Marker.TEXT_VIEW_FACING, text=label)
    text.scale.z = 0.035
    text.pose.position.z = 0.06
    text.color.r = text.color.g = text.color.b = text.color.a = 1.0
    control.markers.extend([arrow, sphere, text])
    return control


class WaypointMarkers:
    def __init__(self, node, on_drag: Callable[[int, Pose, bool], None], on_select: Callable[[int], None]):
        self._server = InteractiveMarkerServer(node, NAMESPACE)
        self._on_drag = on_drag
        self._on_select = on_select
        self._names: list = []

    def update(self, frame: str, poses: Sequence[Optional[Pose]], cartesian: Sequence[bool],
               labels: Sequence[str], selected: Optional[int]) -> None:
        """Replace all markers. ``poses[i]`` None = not known yet (joint target before FK)."""
        for name in self._names:
            self._server.erase(name)
        self._names = []
        for index, (pose, is_cartesian, label) in enumerate(zip(poses, cartesian, labels)):
            if pose is None:
                continue
            marker = InteractiveMarker()
            marker.header.frame_id = frame
            marker.name = f'waypoint_{index}'
            marker.description = ''
            marker.scale = 0.15
            marker.pose = pose_to_msg(pose)
            marker.controls.append(_visual(index == selected, is_cartesian, label))
            if is_cartesian and index == selected:
                _axis_controls(marker)
            self._server.insert(marker, feedback_callback=self._feedback)
            self._names.append(marker.name)
        self._server.applyChanges()

    def _feedback(self, feedback: InteractiveMarkerFeedback) -> None:
        try:
            index = int(feedback.marker_name.rsplit('_', 1)[1])
        except (IndexError, ValueError):
            return
        if feedback.event_type == InteractiveMarkerFeedback.BUTTON_CLICK:
            self._on_select(index)
        elif feedback.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            self._on_drag(index, pose_from_msg(feedback.pose), False)
        elif feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            self._on_drag(index, pose_from_msg(feedback.pose), True)
