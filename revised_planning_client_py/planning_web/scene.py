"""Robot and scene drawing in Viser: link meshes as nodes under one frame per link."""

import threading
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import trimesh

from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.ros.kinematics_client import Visual
from tesseract_planning_kinematics_msgs.msg import LinkVisual


def wxyz(pose: Pose) -> Tuple[float, float, float, float]:
    x, y, z, w = pose.orientation
    return (w, x, y, z)


def from_wxyz(position, quaternion) -> Pose:
    w, x, y, z = (float(v) for v in quaternion)
    return Pose(tuple(float(v) for v in position), (x, y, z, w)).normalized()


TINT = (150, 85, 200)  # RGB of the scene objects


class MeshLibrary:
    """Loads each mesh file once (.stl, .dae, ...) as a single trimesh."""

    def __init__(self):
        self._cache: Dict[str, Optional[trimesh.Trimesh]] = {}
        self._lock = threading.Lock()

    def get(self, visual: Visual) -> Optional[trimesh.Trimesh]:
        if visual.kind == LinkVisual.BOX:
            return trimesh.creation.box(extents=visual.dimensions)
        if visual.kind == LinkVisual.CYLINDER:
            return trimesh.creation.cylinder(radius=visual.dimensions[0], height=visual.dimensions[1])
        if visual.kind == LinkVisual.SPHERE:
            return trimesh.creation.icosphere(radius=visual.dimensions[0])
        with self._lock:
            if visual.mesh_path not in self._cache:
                try:
                    mesh = trimesh.load(visual.mesh_path, force='mesh')
                    self._cache[visual.mesh_path] = mesh if len(mesh.faces) else None
                except Exception:  # noqa: BLE001  a missing or unreadable file: draw nothing
                    self._cache[visual.mesh_path] = None
            mesh = self._cache[visual.mesh_path]
        if mesh is None:
            return None
        mesh = mesh.copy()
        mesh.apply_scale(visual.dimensions)
        return mesh


class RobotLayer:
    """One drawing of links (the live scene, a ghost). Nodes are made once, then only moved."""

    def __init__(self, server, root: str, library: MeshLibrary, color=None, opacity: Optional[float] = None):
        self._server = server
        self._root = root
        self._library = library
        self._color = color          # None: the mesh's own colours (scene)
        self._opacity = opacity
        self._frames: Dict[str, object] = {}
        self._meshes: Dict[str, List[object]] = {}
        self._made_of: Dict[str, List[tuple]] = {}  # link -> (visual, mesh) of its drawn nodes
        self._tinted: set = set()
        self.visible = True

    def set_visuals(self, visuals: Iterable[Visual]) -> None:
        self.clear()
        seen = set()
        for visual in visuals:
            key = (visual.link_name, visual.mesh_path, visual.origin, visual.kind, visual.dimensions)
            if key in seen:
                continue
            seen.add(key)
            mesh = self._library.get(visual)
            if mesh is None:
                continue
            link = visual.link_name
            if link not in self._frames:
                self._frames[link] = self._server.scene.add_frame(
                    f'{self._root}/{_safe(link)}', show_axes=False, visible=False)
            self._made_of.setdefault(link, []).append((visual, mesh))
            self._meshes.setdefault(link, []).append(
                self._add(link, len(self._meshes.get(link, [])), visual, mesh))

    def _add(self, link: str, number: int, visual: Visual, mesh):
        name = f'{self._root}/{_safe(link)}/m{number}'
        origin = visual.origin
        vertices, faces = np.asarray(mesh.vertices, dtype=np.float32), np.asarray(mesh.faces, dtype=np.uint32)
        if self._color is None:
            if link in self._tinted:  # not trimesh colours: they need scipy, which the image lacks
                return self._server.scene.add_mesh_simple(
                    name, vertices, faces, color=TINT, flat_shading=True, position=origin.position,
                    wxyz=wxyz(origin))
            return self._server.scene.add_mesh_trimesh(
                name, mesh, position=origin.position, wxyz=wxyz(origin))
        return self._server.scene.add_mesh_simple(
            name, vertices, faces, color=self._color, opacity=self._opacity, position=origin.position,
            wxyz=wxyz(origin), cast_shadow=False, receive_shadow=False)

    def tint(self, links) -> None:
        """Draw these links in the scene object colour (primitives are grey like much of a cell)."""
        links = set(links)
        changed = links ^ self._tinted
        self._tinted = links
        for link in changed:
            if link in self._meshes:
                for handle in self._meshes[link]:
                    handle.remove()
                self._meshes[link] = [self._add(link, number, visual, mesh)
                                      for number, (visual, mesh) in enumerate(self._made_of[link])]

    def show(self, link_names: Sequence[str], link_poses: Sequence[Pose], color=None) -> None:
        if color is not None and self._color is not None and tuple(color) != tuple(self._color):
            self._color = tuple(color)
            for handles in self._meshes.values():
                for handle in handles:
                    handle.color = self._color
        shown = set()
        for link, pose in zip(link_names, link_poses):
            frame = self._frames.get(link)
            if frame is None:
                continue
            frame.position = pose.position
            frame.wxyz = wxyz(pose)
            frame.visible = True
            shown.add(link)
        for link, frame in self._frames.items():
            if link not in shown:
                frame.visible = False

    def hide(self) -> None:
        for frame in self._frames.values():
            frame.visible = False

    def clear(self) -> None:
        for frame in self._frames.values():
            frame.remove()
        self._frames.clear()
        self._meshes.clear()
        self._made_of.clear()


def _safe(name: str) -> str:
    return name.replace('/', '_')


# --- the session's drawing ports ----------------------------------------------------------------

COLORS = {  # namespace colour of the ghosts (RGB 0-255), opacity
    'preview': ((40, 220, 70), 0.55),
    'planned': ((60, 130, 255), 0.5),
    'contact': ((255, 140, 0), 0.6),
}
RED = (240, 40, 40)


class ViserGhosts:
    """Ghost robots (the session's ``ghosts`` port)."""

    def __init__(self, server, library: MeshLibrary):
        self._server = server
        self._library = library
        self._layers: Dict[str, RobotLayer] = {}
        self._visuals: Tuple[Visual, ...] = ()

    def _layer(self, namespace: str) -> RobotLayer:
        if namespace not in self._layers:
            color, opacity = COLORS.get(namespace, ((200, 200, 200), 0.5))
            layer = RobotLayer(self._server, f'/ghost_{namespace}', self._library, color, opacity)
            layer.set_visuals(self._visuals)
            layer.hide()
            self._layers[namespace] = layer
        return self._layers[namespace]

    def set_visuals(self, visuals, frame: str) -> None:
        self._visuals = tuple(visuals)
        for layer in self._layers.values():
            layer.set_visuals(self._visuals)
            layer.hide()

    def show(self, namespace: str, link_names, link_poses, color=None) -> None:
        layer = self._layer(namespace)
        base, _ = COLORS.get(namespace, ((200, 200, 200), 0.5))
        rgb = base
        if color is not None and color[0] > 0.8 and color[1] < 0.3:  # the session's RED: in collision
            rgb = RED
        layer.show(link_names, link_poses, rgb)

    def clear(self, namespace: str) -> None:
        if namespace in self._layers:
            self._layers[namespace].hide()

    def clear_all(self) -> None:
        for layer in self._layers.values():
            layer.hide()
