"""The Program panel: robot and planner, opening a program, the waypoints, the selected waypoint
and its inverse kinematic solutions."""

import math
from typing import Callable, List

from revised_planning_client_py.planning_ui import planner_help
from revised_planning_client_py.planning_ui.model import MOVE_TYPES, Pose
from revised_planning_client_py.planning_web.waypoint_info import WaypointInfo

NONE = '—'
ARM_NOW = 'the arm now'
ROW_COLOR, SELECTED_ROW_COLOR = 'gray', 'yellow'  # yellow as the waypoint's ball


class ProgramTab:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable):
        """Draws into the current GUI container."""
        self._server = server
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._replace_asked = None  # (file, program revision) waiting for a second click on Open
        self._rows: List[object] = []
        self.joint_sliders: List[object] = []
        self._build()
        self._wire()

    def _build(self) -> None:
        gui = self._server.gui
        with gui.add_folder('Robot and planner'):
            self.environment_md = gui.add_markdown('')
            self.group_dd = gui.add_dropdown('Group', [NONE])
            self.solver_dd = gui.add_dropdown('IK solver', [NONE])
            self.pipeline_dd = gui.add_dropdown('Pipeline', list(planner_help.PIPELINE_NAMES),
                                                initial_value='TrajOptPipeline')
            self.profiles_txt = gui.add_text('Profiles file', 'config/planner_profiles.yaml')
            self.program_profile_dd = gui.add_dropdown('Program profile', ['DEFAULT'])
            self.pipeline_md = gui.add_markdown('')

        with gui.add_folder('Open a program (.py)'):
            self.load_dd = gui.add_dropdown('Program file', [NONE], hint='Every .py file under workspace/src '
                                            'with a build_program()')
            self.load_btn = gui.add_button('Open', hint='Replaces the waypoints')
            self.rescan_btn = gui.add_button('Search for new files', color='gray')
            self.report_md = gui.add_markdown('')

        with gui.add_folder('Waypoints'):
            self.empty_md = gui.add_markdown('')
            self.list_folder = gui.add_folder(None)
            self.add_cartesian_btn = gui.add_button(
                '+ Cartesian waypoint', hint='A tool pose, starting where the tool is at the selected '
                'waypoint (or on the arm now)')
            self.joint_source_dd = gui.add_dropdown(
                'Joint values from', [ARM_NOW], hint='What + Joint waypoint starts with')
            self.add_joint_btn = gui.add_button('+ Joint waypoint', hint='Joint angles: reached exactly')
            self.edit_bg = gui.add_button_group('Edit', ('Up', 'Down', 'Duplicate', 'Delete'))
            self.save_folder = gui.add_folder('Save the program', visible=False)
            with self.save_folder:
                self.save_txt = gui.add_text('Save as', '', hint='programs/<name>.py; only files written '
                                             'by the UI are overwritten')
                self.save_btn = gui.add_button('Save')

        self.selected_folder = gui.add_folder('Selected waypoint', visible=False)
        with self.selected_folder:
            self.name_txt = gui.add_text('Name', '')
            self.type_dd = gui.add_dropdown('Move type', list(MOVE_TYPES))
            self.profile_dd = gui.add_dropdown('Profile', ['DEFAULT'])
            self.kind_md = gui.add_markdown('')
            self.position_vec = gui.add_vector3('Position (m)', (0.0, 0.0, 0.0), step=0.005)
            self.rpy_vec = gui.add_vector3('Roll pitch yaw (°)', (0.0, 0.0, 0.0), step=1.0)
            self.apply_pose_btn = gui.add_button('Apply pose')
            self.joint_folder = gui.add_folder('Joints (°)')
            self.apply_joints_btn = gui.add_button('Apply joints')
            self.unpin_btn = gui.add_button('Unpin (back to the tool pose)')

        self.robot_folder = gui.add_folder('Inverse kinematic solutions for waypoint', visible=False,
                                           expand_by_default=False)
        with self.robot_folder:
            # Its warnings go with the selected waypoint: this folder is usually closed.
            self.waypoint_info = WaypointInfo(self._server, self._session, self._post, self._guarded,
                                              warnings_in=self.selected_folder)

    def _wire(self) -> None:
        s = self._session

        def on_change(handle, action):
            @handle.on_update
            def _(event):
                if event.client is not None:  # a change made in the browser
                    value = handle.value
                    self._post(lambda: self._guarded(lambda: action(value)))

        def on_click(handle, action):
            @handle.on_click
            def _(_event):
                self._post(lambda: self._guarded(action))

        on_change(self.group_dd, lambda v: v != NONE and s.set_group(v))
        on_change(self.solver_dd, lambda v: v != NONE and s.set_setting(
            ik_solver='' if v.endswith('(default)') else v))
        on_change(self.pipeline_dd, lambda v: s.set_setting(pipeline=v))
        on_change(self.profiles_txt, lambda v: s.set_setting(profiles_file=v.strip()))
        on_change(self.program_profile_dd, lambda v: s.set_setting(profile=v))
        on_click(self.add_cartesian_btn, self.add_cartesian)
        on_click(self.add_joint_btn, self.add_joint)

        @self.edit_bg.on_click
        def _(event):
            action = {'Up': s.move_up, 'Down': s.move_down, 'Duplicate': s.duplicate, 'Delete': s.remove}
            chosen = event.target.value
            self._post(lambda: self._guarded(action[chosen]))

        on_change(self.name_txt, lambda v: s.edit(name=v.strip()))
        on_change(self.type_dd, lambda v: s.edit(move_type=v))
        on_change(self.profile_dd, lambda v: s.edit(profile=v))
        on_click(self.apply_pose_btn, self._apply_pose)
        on_click(self.apply_joints_btn, self._apply_joints)
        on_click(self.unpin_btn, s.unpin)
        on_click(self.load_btn, self.open_chosen)
        on_click(self.rescan_btn, self.search_files)
        on_click(self.save_btn, lambda: s.save(self.save_txt.value.strip()))

    # --- actions ------------------------------------------------------------

    def open_chosen(self) -> None:
        """Open the chosen file; unsaved waypoints are replaced only on a second click."""
        s = self._session
        ref = self.load_dd.value
        if ref == NONE:
            return
        if s.has_unsaved_waypoints and self._replace_asked != (ref, s.program_revision):
            self._replace_asked = (ref, s.program_revision)
            self._notify('Not opened yet', f'{len(s.program.moves)} waypoints are not saved. Press Open again '
                         'to replace them.', 'yellow')
            return
        self._replace_asked = None
        opened = s.load(ref)
        self.report_md.content = '\n\n'.join(s.load_report)
        if not opened:
            self._notify('Not opened', s.status, 'red')
            return
        differs = any(line.startswith('⚠') for line in s.load_report)
        self._notify('Opened', ref + (': read the warning under Open a program' if differs else ''),
                     'yellow' if differs else 'green')

    def search_files(self) -> None:
        found = self._session.available_programs(refresh=True)
        self._set_options(self.load_dd, found, self.load_dd.value)
        self._notify('Search done', f'{len(found)} program files under workspace/src', 'green')

    def add_cartesian(self) -> None:
        self._session.add_current_tool_pose()

    def add_joint(self) -> None:
        source = self.joint_source_dd.value
        if source == ARM_NOW:
            self._session.add_joint_target()
        else:
            self._session.add_named_pose(source)

    def click_row(self, index: int) -> None:
        if index >= len(self._session.program.moves):
            return
        if index == self._session.selected:
            self._session.show_reached()  # after a playback: back to this waypoint
        else:
            self._session.select(index)

    def _apply_pose(self) -> None:
        roll, pitch, yaw = (math.radians(v) for v in self.rpy_vec.value)
        self._session.edit(pose=Pose.from_rpy(self.position_vec.value, roll, pitch, yaw))

    def _apply_joints(self) -> None:
        self._session.edit(positions=[math.radians(slider.value) for slider in self.joint_sliders])

    # --- what is shown ---------------------------------------------------------

    @staticmethod
    def _set_options(handle, options: List[str], value: str) -> None:
        options = options or [NONE]
        if tuple(handle.options) != tuple(options):
            handle.options = options
        handle.value = value if value in options else options[0]

    def _profile_names(self) -> List[str]:
        return self._session.profiles.names()

    def refresh_settings(self) -> None:
        s = self._session
        env = s.environment
        self.environment_md.content = (f'Environment **{env.environment_id}** (revision {env.revision}); '
                                       'robot, joints and IK solvers come from the planning server.'
                                       if env else 'Not connected to the kinematics service.')
        self._set_options(self.group_dd, s.ik_groups(), s.program.group)
        group = s.group
        if group is not None:
            solvers = [f'{group.default_ik_solver} (default)'] + [x for x in group.ik_solvers
                                                                  if x != group.default_ik_solver]
            self._set_options(self.solver_dd, solvers, s.program.ik_solver or solvers[0])
            self._set_options(self.joint_source_dd, [ARM_NOW] + sorted(group.named_states),
                              self.joint_source_dd.value)
        self._set_options(self.pipeline_dd, list(planner_help.PIPELINE_NAMES), s.program.pipeline)
        self.pipeline_md.content = f'*{planner_help.pipeline(s.program.pipeline).summary}.*'
        self.profiles_txt.value = s.program.profiles_file
        self._set_options(self.program_profile_dd, self._profile_names(), s.program.profile)
        self._set_options(self.load_dd, s.available_programs(), self.load_dd.value)
        if s.saved_name:
            self.save_txt.value = s.saved_name

    def refresh_list(self) -> None:
        """One button per waypoint; the selected one is highlighted."""
        s = self._session
        moves = s.program.moves
        self.empty_md.content = ('*The motion starts where the arm is when you plan.*' if moves
                                 else '**No waypoints yet.** Add one below, or open a program above.')
        self.save_folder.visible = bool(moves)
        self.edit_bg.visible = bool(moves)
        while len(self._rows) > len(moves):
            self._rows.pop().remove()
        for index, move in enumerate(moves):
            kind = 'Cartesian' if move.is_cartesian else ('Pinned' if move.target.pinned_from else 'Joint')
            mark = '▶ ' if index == s.selected else ''
            named = f'{move.name} · ' if move.name else ''
            text = f'{mark}{index + 1}. {named}{kind} · {move.move_type}'
            hint = f'Profile {move.profile}'
            color = SELECTED_ROW_COLOR if index == s.selected else ROW_COLOR
            if index == len(self._rows):
                with self.list_folder:
                    button = self._server.gui.add_button(text, color=color, hint=hint)
                button.on_click(lambda _event, index=index: self._post(
                    lambda: self._guarded(lambda: self.click_row(index))))
                self._rows.append(button)
                continue
            button = self._rows[index]
            for name, value in (('label', text), ('color', color), ('hint', hint)):
                if getattr(button, name) != value:
                    setattr(button, name, value)

    def refresh_selected(self) -> None:
        s = self._session
        move = s.program.moves[s.selected] if s.selected is not None and s.selected < len(s.program.moves) else None
        self.selected_folder.visible = move is not None
        self.robot_folder.visible = move is not None
        if move is None:
            return
        cartesian = move.is_cartesian
        for handle in (self.position_vec, self.rpy_vec, self.apply_pose_btn):
            handle.visible = cartesian
        for handle in (self.joint_folder, self.apply_joints_btn):
            handle.visible = not cartesian
        self.unpin_btn.visible = not cartesian and move.target.pinned_from is not None
        self.name_txt.value = move.name
        self.type_dd.value = move.move_type
        self._set_options(self.profile_dd, self._profile_names(), move.profile)
        if cartesian:
            self.kind_md.content = ('Cartesian: the planner chooses the joint pose. Drag the gizmo or type.'
                                    + self._tolerance_text(move.target))
            self.position_vec.value = tuple(move.target.pose.position)
            self.rpy_vec.value = tuple(math.degrees(v) for v in move.target.pose.rpy())
        else:
            self.kind_md.content = ('Joint target, pinned from a tool pose: exact.' if move.target.pinned_from
                                    else 'Joint target: exact, every pipeline must reach it.')
            if move.target.lower_tolerance or move.target.upper_tolerance:
                self.kind_md.content = 'Joint target with a tolerance from the program file (kept as it is).'
            self._joint_sliders(move.target)

    @staticmethod
    def _tolerance_text(target) -> str:
        if not target.has_tolerance:
            return ''
        lower, upper = (limit or (0.0,) * 6 for limit in (target.lower_tolerance, target.upper_tolerance))
        parts = []
        for index, name in enumerate(('x', 'y', 'z', 'rotation about x', 'about y', 'about z')):
            if lower[index] or upper[index]:
                unit = 'm' if index < 3 else 'rad'
                parts.append(f'{name} {lower[index]:g} to {upper[index]:+g} {unit}')
        return ('\n\n**Tolerance** (from the program file; kept, not editable here): ' + ', '.join(parts)
                + '. Descartes pipelines do not use it.')

    def _joint_sliders(self, target) -> None:
        for slider in self.joint_sliders:
            slider.remove()
        self.joint_sliders = []
        group = self._session.group
        limits = {}
        if group is not None:
            limits = {n: (lo, hi) for n, lo, hi in zip(group.joint_names, group.lower_limits, group.upper_limits)}
        with self.joint_folder:
            for name, value in zip(target.joint_names, target.positions):
                lo, hi = limits.get(name, (-2 * math.pi, 2 * math.pi))
                self.joint_sliders.append(self._server.gui.add_slider(
                    name, round(math.degrees(lo)), round(math.degrees(hi)), 0.5, round(math.degrees(value), 1)))
