"""The Scene panel: the objects added to the planning server's environment (ADD_LINK boxes, spheres
and cylinders): add, move (CHANGE_JOINT_ORIGIN), remove (REMOVE_LINK), and the files of scenes/.

Every change goes into the server's live environment, for every client. Editing is off until
**Edit scene** is ticked; removing asks first. Both only guard against slips.
"""

import math
from typing import Callable, Dict, Optional

from revised_planning_client_py import scene_commands
from revised_planning_client_py.planning_ui import scene_objects
from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.ros.geometry import compose, inverse
from revised_planning_client_py.planning_web.scene import from_wxyz, wxyz

NONE = '—'
DEFAULT_PARENT = 'base_link'
SIZES = ('x', 'y', 'z', 'radius', 'length')
DEFAULT_SIZE = {'x': 0.1, 'y': 0.1, 'z': 0.1, 'radius': 0.05, 'length': 0.1}
NEW_POSITION = (0.0, 0.5, 0.3)  # of a new object in its parent, before it is moved
HANDLE_SCALE = 0.25


def describe(item: scene_objects.SceneObject) -> str:
    size = ', '.join(f'{name} {value:g}' for name, value in zip(scene_commands.SHAPES[item.shape], item.size))
    text = f'**{item.shape}** ({size} m) on link **{item.parent}**'
    if item.below:
        text += f'\n\nAttached below it, and removed with it: {", ".join(item.below)}'
    return text


def free_name(taken) -> str:
    number = 1
    while f'obj_{number}' in taken:
        number += 1
    return f'obj_{number}'


class ScenePanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable,
                 link_poses: Dict[str, Pose]):
        """Draws into the current GUI container. ``link_poses``: the live poses of every link."""
        self._server = server
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._link_poses = link_poses
        self._shown: Optional[scene_objects.SceneObject] = None   # whose pose is in the boxes
        self._handle = None
        self._handle_of = None   # (object, pose of its parent) the handle was placed for
        self._dragging = False
        self._drag_item: Optional[scene_objects.SceneObject] = None  # what the drag started on
        self._build()

    def _build(self) -> None:
        gui = self._server.gui
        gui.add_markdown('Boxes, spheres and cylinders added to the planning server\'s environment. '
                         '**A change goes into the live scene, for every client**, and older plans can no '
                         'longer be published.')
        self.edit_cb = gui.add_checkbox('Edit scene', False, hint='Off: nothing on this tab changes the scene')
        self.object_dd = gui.add_dropdown('Object', [NONE])
        self.status_md = gui.add_markdown('')
        with gui.add_folder('Selected object') as self.selected_folder:
            self.about_md = gui.add_markdown('')
            self.position_v = gui.add_vector3('position', (0.0, 0.0, 0.0), step=0.001, hint='m, in the parent link')
            self.rpy_v = gui.add_vector3('roll, pitch, yaw', (0.0, 0.0, 0.0), step=1.0, hint='degrees')
            self.apply_btn = gui.add_button('Apply pose', hint='CHANGE_JOINT_ORIGIN')
            self.remove_btn = gui.add_button('Remove object', color='red', hint='REMOVE_LINK')
        with gui.add_folder('Add object'):
            self.name_txt = gui.add_text('name', 'obj_1')
            self.shape_dd = gui.add_dropdown('shape', list(scene_commands.SHAPES))
            self.size_nr = {name: gui.add_number(name, DEFAULT_SIZE[name], min=0.001, step=0.001, hint='m')
                            for name in SIZES}
            self.parent_dd = gui.add_dropdown('parent link', [DEFAULT_PARENT])
            self.new_position_v = gui.add_vector3('position ', NEW_POSITION, step=0.001, hint='m, in the parent link')
            self.new_rpy_v = gui.add_vector3('rpy', (0.0, 0.0, 0.0), step=1.0, hint='roll, pitch, yaw in degrees')
            self.add_btn = gui.add_button('Add object', color='green', hint='ADD_LINK with a fixed joint')
        with gui.add_folder('Scene files'):
            gui.add_markdown("The project's `scenes/*.yaml` (one object each, as `modify_scene_client` "
                             'reads them). The format is the project\'s, not Tesseract\'s.')
            self.file_dd = gui.add_dropdown('File', [NONE])
            self.load_btn = gui.add_button('Add from file')
            self.save_btn = gui.add_button('Save selected object')
            self.save_all_btn = gui.add_button('Save all objects', hint='One file per object, named after it')
            self.files_md = gui.add_markdown('')
        self._show_sizes()
        self._refresh_files()

        def call(function):
            return lambda _event: self._post(lambda: self._guarded(function))

        def on_change(widget, function):
            widget.on_update(lambda event: event.client is not None and self._post(lambda: self._guarded(function)))

        on_change(self.edit_cb, self.refresh)
        on_change(self.object_dd, self.refresh)
        on_change(self.shape_dd, self._show_sizes)
        self.apply_btn.on_click(call(self.apply_pose))
        self.add_btn.on_click(call(self.add))
        self.load_btn.on_click(call(self.load))
        self.save_btn.on_click(call(lambda: self.save(everything=False)))
        self.save_all_btn.on_click(call(lambda: self.save(everything=True)))

        @self.remove_btn.on_click
        def _(event):
            if event.client is not None:
                self._post(lambda: self._guarded(lambda: self.confirm_removal(event.client)))

    # ------------------------------------------------------------------
    # What is shown
    # ------------------------------------------------------------------

    def selected(self) -> Optional[scene_objects.SceneObject]:
        return self._session.scene_object(self.object_dd.value)

    def refresh(self) -> None:
        s = self._session
        names = [NONE] + [o.name for o in s.scene_objects]
        value = self.object_dd.value if self.object_dd.value in names else NONE
        if tuple(self.object_dd.options) != tuple(names):
            self.object_dd.options = names
        self.object_dd.value = value
        parents = sorted(s.link_names) or [DEFAULT_PARENT]
        parent = self.parent_dd.value if self.parent_dd.value in parents else (
            DEFAULT_PARENT if DEFAULT_PARENT in parents else parents[0])
        if tuple(self.parent_dd.options) != tuple(parents):
            self.parent_dd.options = parents
        self.parent_dd.value = parent
        if self.name_txt.value in s.link_names:
            self.name_txt.value = free_name(s.link_names)
        self.status_md.content = '' if s.scene_objects else '*No scene objects now.*'

        item = self.selected()
        self.selected_folder.visible = item is not None
        # The boxes are refilled only when the object itself changed: typing is not overwritten.
        if item != self._shown:
            self._shown = item
            if item is not None:
                self.about_md.content = describe(item)
                self.position_v.value = tuple(round(v, 4) for v in item.pose.position)
                self.rpy_v.value = tuple(round(math.degrees(v), 2) for v in item.pose.rpy())
        editing = bool(self.edit_cb.value) and not s.scene_busy
        for button in (self.apply_btn, self.remove_btn, self.add_btn, self.load_btn):
            button.disabled = not editing
        self.save_btn.disabled = item is None
        self.save_all_btn.disabled = not s.scene_objects
        self._place_handle()

    def _show_sizes(self) -> None:
        for name, box in self.size_nr.items():
            box.visible = name in scene_commands.SHAPES[self.shape_dd.value]

    def _refresh_files(self) -> None:
        files = [NONE] + scene_objects.scene_files()
        value = self.file_dd.value if self.file_dd.value in files else NONE
        if tuple(self.file_dd.options) != tuple(files):
            self.file_dd.options = files
        self.file_dd.value = value

    # ------------------------------------------------------------------
    # 3D handle
    # ------------------------------------------------------------------

    def tick(self) -> None:
        """The handle follows its object, also on a moving parent link."""
        if self._handle is not None and not self._dragging:
            item = self.selected()
            if item is not None and self._handle_of != (item, self._link_poses.get(item.parent)):
                self._place_handle()

    def _place_handle(self) -> None:
        item = self.selected()
        parent = self._link_poses.get(item.parent) if item is not None else None
        if item is None or parent is None or not self.edit_cb.value:
            self._remove_handle()
            return
        if self._dragging:
            if self._drag_item is not None and self._drag_item.name == item.name:
                return
            self._remove_handle()  # another object was chosen: the drag is off
        world = compose(parent, item.pose)
        if self._handle is None:
            self._handle = self._server.scene.add_transform_controls(
                '/scene_object_handle', scale=HANDLE_SCALE, position=world.position, wxyz=wxyz(world))
            self._handle.on_drag_start(lambda _event: self._drag_started())
            self._handle.on_drag_end(lambda _event: self._post(lambda: self._guarded(self._dragged)))
        else:
            self._handle.position = world.position
            self._handle.wxyz = wxyz(world)
        self._handle_of = (item, parent)

    def _remove_handle(self) -> None:
        if self._handle is not None:
            self._handle.remove()
        self._handle = None
        self._handle_of = None
        self._dragging = False
        self._drag_item = None

    def _drag_started(self) -> None:
        self._drag_item = self._handle_of[0] if self._handle_of else None
        self._dragging = True

    def _dragged(self) -> None:
        """One command when the handle is let go, not one per mouse movement."""
        started_on, self._drag_item = self._drag_item, None
        self._dragging = False
        item = self.selected()
        parent = self._link_poses.get(item.parent) if item is not None else None
        if self._handle is None or parent is None or not self.edit_cb.value:
            return
        if item != started_on:  # another object, or this one was changed by someone meanwhile
            self._handle_of = None
            self._place_handle()
            raise ValueError('the object changed while it was dragged: nothing was moved')
        world = from_wxyz(self._handle.position, self._handle.wxyz)
        try:
            self._session.move_scene_object(item.name, compose(inverse(parent), world))
        except ValueError:
            self._handle_of = None  # back to where the object is
            self._place_handle()
            raise

    # ------------------------------------------------------------------
    # Changes
    # ------------------------------------------------------------------

    def _editing(self) -> None:
        if not self.edit_cb.value:
            raise ValueError('tick Edit scene to change the scene')

    @staticmethod
    def _pose_of(position, rpy) -> Pose:
        return Pose.from_rpy([float(v) for v in position], *(math.radians(float(v)) for v in rpy))

    def apply_pose(self) -> None:
        self._editing()
        item = self.selected()
        if item is not None:
            self._session.move_scene_object(item.name, self._pose_of(self.position_v.value, self.rpy_v.value))

    def add(self) -> None:
        self._editing()
        shape = self.shape_dd.value
        size = [float(self.size_nr[name].value) for name in scene_commands.SHAPES[shape]]
        self._session.add_scene_object(self.name_txt.value.strip(), shape, size, self.parent_dd.value,
                                       self._pose_of(self.new_position_v.value, self.new_rpy_v.value))

    def confirm_removal(self, client) -> None:
        self._editing()
        item = self.selected()
        if item is None:
            return
        with client.gui.add_modal(f"Remove '{item.name}'?") as modal:
            client.gui.add_markdown(f'{describe(item)}\n\nPlanning will no longer avoid it, **for every '
                                    'client**. There is no undo.')
            remove = client.gui.add_button('Remove', color='red')
            back = client.gui.add_button('Back', color='gray')
        pressed = []

        @remove.on_click
        def _(_event):
            if not pressed:
                pressed.append(True)
                modal.close()
                self._post(lambda: self._guarded(lambda: self.remove_confirmed(item)))

        back.on_click(lambda _event: modal.close())

    def remove_confirmed(self, asked: scene_objects.SceneObject) -> None:
        """Only what the question showed is removed, and only while editing is on."""
        self._editing()
        if self._session.scene_object(asked.name) != asked:
            raise ValueError(f"'{asked.name}' changed since the question was asked: check it, and remove it again")
        self._session.remove_scene_object(asked.name)

    # ------------------------------------------------------------------
    # Files
    # ------------------------------------------------------------------

    def load(self) -> None:
        self._editing()
        self._refresh_files()
        if self.file_dd.value == NONE:
            raise ValueError('choose a file first')
        item = scene_objects.read_scene_file(self.file_dd.value)
        self._session.add_scene_object(item.name, item.shape, item.size, item.parent, item.pose)
        self.files_md.content = f'`{self.file_dd.value}.yaml`: adding **{item.name}**.'

    def save(self, everything: bool) -> None:
        items = list(self._session.scene_objects) if everything else [self.selected()]
        namespace = self._session.server_environment.namespace
        lines = []
        for item in items:
            if item is None:
                continue
            try:
                scene_objects.write_scene_file(item, namespace)
                lines.append(f'Saved `scenes/{item.name}.yaml`.')
            except (OSError, ValueError) as error:
                lines.append(f'Not saved: {error}')
        self.files_md.content = '  \n'.join(lines)
        self._refresh_files()
