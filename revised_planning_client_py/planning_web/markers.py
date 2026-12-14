"""Waypoints in the Viser view (the session's ``markers`` port).

Every waypoint: a small frame (tool axes) and a label; click the sphere to select. The selected
Cartesian waypoint gets a drag gizmo. Poses are in the program's working frame; the view is in the
root frame, so ``frame_pose(name)`` (root -> frame, from the live scene) converts them.
"""

import threading
from typing import Callable, List, Optional, Sequence

from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.ros.geometry import compose, inverse
from revised_planning_client_py.planning_web.scene import from_wxyz, wxyz

SELECTED = (255, 200, 0)
CARTESIAN = (50, 150, 255)
JOINT = (160, 160, 160)


class ViserWaypoints:
    def __init__(self, server, frame_pose: Callable[[str], Optional[Pose]],
                 on_drag: Callable[[int, Pose, bool], None], on_select: Callable[[int], None]):
        self._server = server
        self._frame_pose = frame_pose
        self._on_drag = on_drag
        self._on_select = on_select
        self._handles: List[object] = []
        self._gizmo = None
        self._gizmo_index: Optional[int] = None
        self._dragging = False
        self._frame = ''
        self._lock = threading.Lock()
        self._last = None

    def update(self, frame: str, poses: Sequence[Optional[Pose]], cartesian: Sequence[bool],
               labels: Sequence[str], selected: Optional[int]) -> None:
        self._last = (frame, list(poses), list(cartesian), list(labels), selected)
        base = self._frame_pose(frame)
        if base is None:
            return  # no scene yet; redrawn by refresh()
        with self._lock:
            self._frame = frame
            for handle in self._handles:
                handle.remove()
            self._handles = []
            for index, (pose, is_cartesian, label) in enumerate(zip(poses, cartesian, labels)):
                if pose is None:
                    continue
                world = compose(base, pose)
                color = SELECTED if index == selected else (CARTESIAN if is_cartesian else JOINT)
                name = f'/waypoints/w{index}'
                frame_handle = self._server.scene.add_frame(
                    name, axes_length=0.06, axes_radius=0.004, origin_radius=0.0,
                    position=world.position, wxyz=wxyz(world))
                sphere = self._server.scene.add_icosphere(
                    f'{name}/select', radius=0.018, color=color, opacity=0.9)
                sphere.on_click(lambda _event, index=index: self._on_select(index))
                shown = str(index + 1) if label == f'waypoint {index + 1}' else f'{index + 1} {label}'
                self._server.scene.add_label(f'{name}/label', shown,
                                                    position=(0.0, 0.0, 0.03))
                self._handles.append(frame_handle)  # removing it removes its children
            self._update_gizmo(base, poses, cartesian, selected)

    def refresh(self) -> None:
        """Redraw with the last arguments (e.g. once the scene pose of the frame is known)."""
        if self._last is not None and not self._handles:
            self.update(*self._last)

    def _update_gizmo(self, base: Pose, poses, cartesian, selected) -> None:
        wanted = selected if (selected is not None and selected < len(poses)
                              and cartesian[selected] and poses[selected] is not None) else None
        if wanted is None:
            if self._gizmo is not None:
                self._gizmo.remove()
                self._gizmo = None
            self._gizmo_index = None
            return
        world = compose(base, poses[wanted])
        if self._gizmo is None or self._gizmo_index != wanted:
            if self._gizmo is not None:
                self._gizmo.remove()
            self._gizmo = self._server.scene.add_transform_controls(
                '/waypoint_gizmo', scale=0.18, depth_test=False, position=world.position, wxyz=wxyz(world))
            self._gizmo_index = wanted
            gizmo = self._gizmo

            @gizmo.on_drag_start
            def _start(_event):
                self._dragging = True

            @gizmo.on_update
            def _moved(_event, gizmo=gizmo, index=wanted):
                if self._dragging:
                    self._emit(gizmo, index, False)

            @gizmo.on_drag_end
            def _end(_event, gizmo=gizmo, index=wanted):
                self._dragging = False
                self._emit(gizmo, index, True)
        elif not self._dragging:
            self._gizmo.position = world.position
            self._gizmo.wxyz = wxyz(world)

    def _emit(self, gizmo, index: int, final: bool) -> None:
        base = self._frame_pose(self._frame)
        if base is None:
            return
        world = from_wxyz(gizmo.position, gizmo.wxyz)
        self._on_drag(index, compose(inverse(base), world), final)
