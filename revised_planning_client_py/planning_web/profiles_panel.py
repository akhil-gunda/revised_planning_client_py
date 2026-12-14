"""The Profile panel, in the order of the chosen pipeline: the waypoint's move profile name and the
program profile name, then one folder per task with the move profile and the program profile that
the task reads under those names. A change is applied as soon as it is made."""

import html
import time
from typing import Callable, Dict, List, Optional

from revised_planning_client_py.planning_ui import pair_margins
from revised_planning_client_py.planning_ui.profile_editor import ApplyReport, EntryView, written
from revised_planning_client_py.planning_ui.profile_fields import profile_class
from revised_planning_client_py.planning_ui.profile_groups import MOVE, PROGRAM, Group, groups_for
from revised_planning_client_py.planning_ui.profile_options import CARTESIAN, JOINT
from revised_planning_client_py.planning_ui.profile_set import dump
from revised_planning_client_py.planning_ui.profile_workspace import (
    DEFAULT, SPEED_FACTORS, SPLINE_COMPOSITE, SPLINE_MOVE, is_auto, speed_overrides)
from revised_planning_client_py.planning_web.profile_form import ProfileForm, Surroundings
from revised_planning_client_py.planning_web.style import PROFILES_TAB_MARK

NONE = '—'
TYPING_PAUSE = 1.2  # s without a key before a typed value is applied
SCOPE_TITLE = {MOVE: 'move', PROGRAM: 'program'}
TRAJOPT_COMPOSITES = ('trajopt_default_composite', 'trajopt_ifopt_default_composite')
# The colour of the band above each profile: move and composite profiles must be told apart.
MOVE_COLOR, COMPOSITE_COLOR, OTHER_COLOR = '#1c7ed6', '#e8590c', '#868e96'


def tasks_of(groups) -> List[tuple]:
    """``[(task, [its groups, the move profiles first])]`` in the order the tasks run."""
    tasks: Dict[str, List[Group]] = {}
    for group in groups:
        tasks.setdefault(group.namespace, []).append(group)
    return [(task, sorted(own, key=lambda g: g.scope != MOVE)) for task, own in tasks.items()]


class ProfilesPanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable,
                 geometry_links: Callable[[], set]):
        """Draws into the current GUI container."""
        self._gui = server.gui
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._geometry_links = geometry_links
        self._pending: Dict[object, tuple] = {}  # key -> (due, group, move, make)
        self._shape = None                       # what the task folders were built for
        self._folders: List[tuple] = []          # (folder, number, task, groups)
        self._forms: Dict[tuple, tuple] = {}     # (task, type) -> (heading, note, form)
        self._move = None                        # the selected waypoint
        self._drawn_move = None                  # the waypoint whose values the controls show
        self._data = None                        # what the controls show, or are asked for
        self._request = 0
        self._overwrite = True                   # also overwrite what is being typed
        self._names: Dict[str, Dict[str, str]] = {MOVE: {}, PROGRAM: {}}  # dropdown option -> name
        self._build()
        self._wire()

    def _build(self) -> None:
        gui = self._gui
        gui.add_html(PROFILES_TAB_MARK)
        self.speed_md = gui.add_markdown('', visible=False)  # first: not to be missed
        self.file_md = gui.add_markdown('')
        self.pipeline_md = gui.add_markdown('')
        self.waypoint_dd = gui.add_dropdown('Waypoint', [NONE])
        self.move_dd = gui.add_dropdown('move profile', [NONE])
        self.move_name_txt = gui.add_text('move profile name', '', visible=False)
        self.move_keep_btn = gui.add_button(
            'Save move profile', visible=False, hint='Saves these settings under the name above and gives '
            'it to every waypoint. The profile they came from stays as it is.')
        self.program_dd = gui.add_dropdown('program profile', [DEFAULT])
        self.program_name_txt = gui.add_text('program profile name', '', visible=False)
        self.program_keep_btn = gui.add_button(
            'Save program profile', visible=False, hint='Saves these settings under the name above. The '
            'profile they came from stays as it is.')
        self.result_md = gui.add_markdown('')
        self.warnings_md = gui.add_markdown('')
        self.tasks_box = gui.add_folder(None)
        with gui.add_folder('These entries as YAML', expand_by_default=False):
            self.yaml_md = gui.add_markdown('')
        with gui.add_folder('Profiles file', expand_by_default=False):
            self.save_txt = gui.add_text('Save as', 'tuned', hint='profiles/<name>_profile.yaml')
            self.save_btn = gui.add_button('Save profiles file')
            self.revert_btn = gui.add_button('Revert to the file', color='red')

    def _wire(self) -> None:
        @self.waypoint_dd.on_update
        def _(event):
            if event.client is not None and self.waypoint_dd.value != NONE:
                index = int(self.waypoint_dd.value.split('.')[0]) - 1
                self._post(lambda: self._guarded(lambda: self._session.select(index)))

        for scope, dropdown in ((MOVE, self.move_dd), (PROGRAM, self.program_dd)):
            def choose(event, scope=scope, dropdown=dropdown):
                if event.client is not None and dropdown.value in self._names[scope]:
                    name = self._names[scope][dropdown.value]
                    self._post(lambda: self._guarded(lambda: self._use(scope, name)))
            dropdown.on_update(choose)

        for button, action in ((self.move_keep_btn, lambda: self._keep(MOVE)),
                               (self.program_keep_btn, lambda: self._keep(PROGRAM)),
                               (self.save_btn, self._save), (self.revert_btn, self._revert)):
            button.on_click(lambda _event, action=action: self._post(lambda: self._guarded(action)))

    # ------------------------------------------------------------------
    # Edits
    # ------------------------------------------------------------------

    def has_pending(self) -> bool:
        """A change has not reached the profiles yet."""
        return bool(self._pending) or self._session.profiles.busy

    def _edit(self, group: Group, key, typed: bool, make: Optional[Callable]) -> None:
        """From a control, on the UI thread. A move profile edit is for the waypoint whose
        values the control showed."""
        if make is None:
            self._pending.pop(key, None)
            return
        move = None
        if group.scope == MOVE:
            move = self._drawn_move
            if move is None:
                return
        due = time.monotonic() + (TYPING_PAUSE if typed else 0.0)
        self._pending[key] = (due, group, move, make)

    def tick(self, now: float) -> None:
        for key in [k for k, entry in self._pending.items() if now >= entry[0]]:
            self._send(key)

    def _flush(self) -> None:
        for key in list(self._pending):
            self._send(key)

    def _send(self, key) -> None:
        entry = self._pending.pop(key, None)
        if entry is None:
            return
        _, group, move, make = entry

        def done(name: str, report: Optional[ApplyReport], error: Optional[str]):
            if error:
                self.result_md.content = f'✘ **Rejected, nothing changed:** {error}'
                self._notify('Rejected', error, 'red')
                self._redraw()
                return
            lines = [f'✔ {group.profile_type} of **{name}** changed.']
            if report.made_from:
                lines.append(f'**{name}** is new, made from **{report.made_from}**, which is unchanged.')
            if report.unused:
                lines.append(f'Another name was chosen meanwhile: nothing uses **{name}** yet.')
            if report.kept:
                lines.append('\nAlso written, so that nothing else changes:')
                lines += [f'- {line}' for line in report.kept]
            if report.notes:
                lines.append('\nThe server also changes:')
                lines += [f'- {line}' for line in report.notes]
            lines += [f'\n⚠ **{block}** is not enabled: this setting does nothing until it is.'
                      for block in report.inactive]
            self.result_md.content = '\n'.join(lines)
        self._session.profiles.edit(group, move, make, done)

    def _use(self, scope: str, name: str) -> None:
        """Another profile name for the waypoint, or for the program."""
        move = self._move
        self.result_md.content = ''
        self._flush()  # what was typed still goes to the old name; its message stays

        def switch():
            self._overwrite = True
            if scope == PROGRAM:
                self._session.set_setting(profile=name)
            elif move is not None:
                self._session.set_move_profile(move, name)
        self._session.profiles.when_idle(lambda: self._guarded(switch))

    def _keep(self, scope: str) -> None:
        """Save a profile made here under the user's name. A move profile goes to every waypoint."""
        self._flush()
        self._require_idle()
        holder = self._move if scope == MOVE else self._session.program
        if holder is None:
            return
        text = self.move_name_txt if scope == MOVE else self.program_name_txt
        target = text.value.strip()
        others = self._session.profiles.save_profile(holder.profile, target, every_waypoint=scope == MOVE)
        text.value = ''
        lines = [f'✔ {SCOPE_TITLE[scope].capitalize()} profile **{target}** saved.']
        if scope == MOVE:
            lines.append('Every waypoint uses it now.')
            lines += [f'\n- waypoint {number} had **{previous}**' for number, previous in others]
        lines.append('\n\nNot in a file yet: see **Profiles file** below.')
        self.result_md.content = ' '.join(lines)
        self._notify('Profile saved', target, 'green')

    def _require_idle(self) -> None:
        if self._session.profiles.busy:
            raise ValueError('a change is still being checked: press again')

    def _save(self) -> None:
        self._flush()
        self._require_idle()
        path = self._session.profiles.save(self.save_txt.value.strip())
        self._data = None
        self._session.set_setting(profiles_file=path)
        self._notify('Profiles saved', f'{path}. Save the program too: it holds the profile names.', 'green')

    def _revert(self) -> None:
        self._require_idle()
        self._pending.clear()  # typed, not sent: reverted with the rest
        self._overwrite, self._data = True, None
        self._session.profiles.revert()
        self.result_md.content = ''
        self._notify('Reverted', 'The profiles are as in the file again.', 'yellow')

    def _redraw(self) -> None:
        self._overwrite, self._data = True, None
        self.refresh()

    # ------------------------------------------------------------------
    # What is shown
    # ------------------------------------------------------------------

    def refresh(self) -> None:
        """After a change of program, selection or profiles."""
        s = self._session
        if s.group is None:
            return
        program, workspace = s.program, s.profiles
        try:
            profiles = workspace.current()
        except (OSError, ValueError) as error:
            self.file_md.content = f'**Cannot read the profiles file:** {error}'
            return
        state = '**unsaved changes**' if profiles.dirty else 'as in the file'
        self.file_md.content = f'`{program.profiles_file or "(no profiles file)"}`: {state}'
        # About every waypoint, not only the selected one.
        warning = _speed_warning(program, *speed_overrides(program, profiles))
        self.speed_md.visible, self.speed_md.content = bool(warning), warning
        move = program.moves[s.selected] if s.selected is not None and s.selected < len(program.moves) else None
        if move is not self._move:
            self._flush()
            self._move, self._overwrite = move, True
            self.result_md.content = ''

        labels = [f'{i + 1}. {m.name + " · " if m.name else ""}'
                  f'{"Cartesian" if m.is_cartesian else "Joint"} · {m.move_type}'
                  for i, m in enumerate(program.moves)]
        self._set_options(self.waypoint_dd, labels or [NONE],
                          labels[s.selected] if move is not None else None)
        groups = groups_for(program.pipeline)
        self.pipeline_md.content = f'**{program.pipeline}**'  # its tasks are the folders below
        self._show_names(move)

        geometry = self._geometry_links()
        around = Surroundings(set(s.group.active_links) & geometry, geometry - set(s.group.active_links),
                              dict(s.static_contacts), s.group.ik_solvers)
        wanted = [(g, move.profile if g.scope == MOVE else program.profile)
                  for _, own in tasks_of(groups) for g in own if g.scope != MOVE or move is not None]
        entries = tuple((g.namespace, name, g.profile_type, profiles.has_entry(g.namespace, name, g.profile_type),
                         repr(profiles.entry(g.namespace, name, g.profile_type))) for g, name in wanted)
        kind = JOINT if move is not None and not move.is_cartesian else CARTESIAN
        data = (workspace.file, program.pipeline, id(move), kind, entries, around.moving, around.fixed,
                tuple(sorted(around.static.values())), around.ik_solvers)
        if data == self._data:
            return
        self._data = data
        self._request += 1
        request, views = self._request, {}

        def arrived(group, name, view, error):
            if request != self._request:
                return
            if error:
                self._data = None  # try again at the next refresh
                self.result_md.content = f'**No settings:** {error}'
                return
            views[(group.namespace, group.profile_type)] = (group, name, view)
            if len(views) == len(wanted):
                self._draw(move, kind, around, [views[(g.namespace, g.profile_type)] for g, _ in wanted])

        for group, name in wanted:
            workspace.view(group, name, lambda view, error, group=group, name=name:
                           arrived(group, name, view, error))

    @staticmethod
    def _set_options(handle, options: List[str], value: Optional[str]) -> None:
        if tuple(handle.options) != tuple(options):
            handle.options = options
        handle.value = value if value in options else options[0]

    def _name_options(self, scope: str, dropdown, chosen: str) -> None:
        workspace = self._session.profiles
        names = {}
        for name in workspace.names():
            planners = workspace.planners_with(name, scope == MOVE)
            names[f'{name}  [{", ".join(planners)}]' if planners else name] = name
        current = next((label for label, name in names.items() if name == chosen), chosen)
        names.setdefault(current, chosen)
        self._names[scope] = names
        self._set_options(dropdown, list(names), current)

    def _show_names(self, move) -> None:
        """The two name dropdowns. What a change will do is in their hints: the message after a
        change says it too."""
        s = self._session
        program, workspace = s.program, s.profiles
        self._name_options(PROGRAM, self.program_dd, program.profile)
        made_here = is_auto(program.profile)
        about = ('For the whole program. Made here: changes apply to it.' if made_here else
                 f'For the whole program. A change makes a new profile; {program.profile} stays as it is.')
        self.program_dd.hint = f'{about} [..]: planners with a composite or solver profile under the name.'
        self.program_name_txt.visible = self.program_keep_btn.visible = made_here

        self.move_dd.visible = move is not None
        if move is None:
            self.move_name_txt.visible = self.move_keep_btn.visible = False
            return
        self._name_options(MOVE, self.move_dd, move.profile)
        made_here = is_auto(move.profile)
        others = [str(i + 1) for i in workspace.moves_using(move.profile) if i != s.selected]
        lines = []
        if others:
            lines.append(f'Also used by waypoint{"s" if len(others) > 1 else ""} {", ".join(others)}.')
        if made_here and workspace.only_user(move):
            lines.append('Made here for this waypoint: changes apply to it.')
        else:
            lines.append(f'A change makes a new profile for this waypoint only; {move.profile} stays as it is.')
        self.move_dd.hint = f'{" ".join(lines)} [..]: planners with a move profile under the name.'
        self.move_name_txt.visible = self.move_keep_btn.visible = made_here

    # --- the task folders --------------------------------------------------------

    def _draw(self, move, kind: str, around: Surroundings, shown: list) -> None:
        """``shown``: (group, name, view), in the order of the controls."""
        overwrite, self._overwrite = self._overwrite, False
        by_key = {(g.namespace, g.profile_type): (name, view) for g, name, view in shown}
        views: Dict[str, EntryView] = {g.profile_type: view for g, _, view in shown}
        shape = (tuple(by_key), around.moving, around.fixed, around.ik_solvers)
        if shape != self._shape:
            self._build_tasks(around, by_key)
            self._shape = shape
        self._drawn_move = move
        scopes = {(g.namespace, g.profile_type): g.scope for g, _, _ in shown}
        for key, (heading, note, form) in self._forms.items():
            name, view = by_key[key]
            profile_type = key[1]
            # No entry: Tesseract's defaults apply, except for a waypoint's speed factors, where
            # the composite's do (DEFAULT has the server's own entry).
            absent = profile_type == SPLINE_MOVE and not view.exists and name != DEFAULT
            form.around = around
            form.update(view, overwrite, absent, kind)
            heading.content = band(profile_type, scopes[key], name, self._session.selected)
            note.content = _note(profile_type, name, view, views)
        for folder, number, task, own in self._folders:
            folder.label = _task_label(number, task, own, by_key)
        warnings = _margin_warnings(views, around)
        for group, name, view in shown:
            warnings += [f'⚠ {group.profile_type} of {name}, changed although not written: {line}'
                         for line in view.implicit]
        self.warnings_md.content = '\n\n'.join(warnings)
        spec: Dict = {}
        for group, name, view in shown:
            if view.exists:
                spec.setdefault(group.namespace, {}).setdefault(name, {})[group.profile_type] = view.settings
        self.yaml_md.content = f'```yaml\n{dump(spec)}```' if spec else '*No entries: Tesseract defaults.*'

    def _build_tasks(self, around: Surroundings, by_key: Dict) -> None:
        for folder, _, _, _ in self._folders:
            folder.remove()
        self._folders, self._forms = [], {}
        tasks = tasks_of(groups_for(self._session.program.pipeline))
        for number, (task, own) in enumerate(tasks, 1):
            with self.tasks_box:
                folder = self._gui.add_folder(_task_label(number, task, own, by_key), expand_by_default=False)
            self._folders.append((folder, number, task, own))
            with folder:
                drawn = 0
                for scope in (MOVE, PROGRAM):
                    of_scope = [g for g in own if g.scope == scope]
                    if not of_scope:
                        self._gui.add_markdown(f'*No {SCOPE_TITLE[scope]} profile.*')
                    for group in of_scope:
                        key = (task, group.profile_type)
                        if key not in by_key:
                            self._gui.add_markdown(f'*{group.profile_type}: no waypoint selected.*')
                            continue
                        if drawn:
                            self._gui.add_divider()
                        drawn += 1
                        heading, note = self._gui.add_html(''), self._gui.add_markdown('')

                        def edited(control, typed, make, group=group):
                            self._post(lambda: self._edit(group, control, typed, make))
                        form = ProfileForm(self._gui, group.profile_type, by_key[key][1], around, edited,
                                           lambda control: control in self._pending, self._post)
                        self._forms[key] = (heading, note, form)


def _band(color: str, title: str, lines: str) -> str:
    """A coloured band. ``title`` and ``lines``: HTML."""
    return (f'<div style="margin:0.35em 0.75em;padding:0.35em 0.6em;border-left:6px solid {color};'
            f'border-radius:3px;background:{color}24;overflow-wrap:anywhere;line-height:1.35">'
            f'<div style="font-weight:700;font-size:0.85rem;color:{color}">{title}</div>'
            f'<div style="font-size:0.75rem">{lines}</div></div>')


def band(profile_type: str, scope: str, name: str, waypoint: Optional[int]) -> str:
    """The heading of one profile's controls. ``waypoint``: the index of the selected one."""
    if scope == MOVE:
        color, kind = MOVE_COLOR, 'MOVE PROFILE'
        applies = 'one waypoint' if waypoint is None else f'waypoint {waypoint + 1}'
    else:
        applies = 'the whole program'
        if profile_type.endswith('_composite'):
            color, kind = COMPOSITE_COLOR, 'COMPOSITE PROFILE'
        else:
            color, kind = OTHER_COLOR, 'SOLVER PROFILE' if 'solver' in profile_type else 'PROGRAM PROFILE'
    return _band(color, f'{kind} · {applies}',
                 f'name <b>{html.escape(name)}</b><br><code>{html.escape(profile_type)}</code>')


def _speed_warning(program, limit: tuple, faster: list) -> str:
    """'' when nothing runs faster than the composite says."""
    if not faster:
        return ''
    rows: Dict[tuple, List[str]] = {}
    for who, name, own, from_server in faster:
        rows.setdefault((name, own, from_server), []).append(who)
    lines = ['⚠ **Faster than the program\'s speed:** `iterative_spline_move` replaces '
             f'`{SPLINE_COMPOSITE}`.', '',
             f'<small>{SPEED_FACTORS[0]} / {SPEED_FACTORS[1]}</small>', '',
             f'- composite of **{program.profile}**: {limit[0]:g} / {limit[1]:g}']
    for (name, own, from_server), who in rows.items():
        numbers = [w.split()[1] for w in who if w.startswith('waypoint ')]
        named = ([w for w in who if not w.startswith('waypoint ')]
                 + ([f'waypoint{"s" if len(numbers) > 1 else ""} {", ".join(numbers)}'] if numbers else []))
        source = f'{name}, the server\'s own entry' if from_server else name
        lines.append(f'- **{", ".join(named)}** ({source}): **{own[0]:g} / {own[1]:g}**')
    return '\n'.join(lines)


def _task_label(number: int, task: str, own: List[Group], by_key: Dict) -> str:
    """With how many options the chosen names set for the task."""
    keys = [(task, g.profile_type) for g in own if (task, g.profile_type) in by_key]
    count = sum(len(written(by_key[k][1].settings, profile_class(k[1]))) for k in keys)
    return f'{number}. {task} ({count} set)' if count else f'{number}. {task}'


def _note(profile_type: str, name: str, view: EntryView, views: Dict[str, EntryView]) -> str:
    """What the controls of a profile cannot say."""
    lines = []
    if profile_type in ('trajopt_default_move', 'trajopt_ifopt_default_move'):
        composite = profile_type.replace('_move', '_composite')
        lines.append(f'No collision settings here: they are in {composite}, below.')
    if profile_type == SPLINE_MOVE:
        if view.exists:
            lines.append(f'An entry replaces both factors of {SPLINE_COMPOSITE} for this waypoint.')
        elif name == DEFAULT:
            lines.append(f'No entry in the file: the server\'s own {DEFAULT} entry applies (factors 1). It '
                         f'replaces those of {SPLINE_COMPOSITE}.')
        else:
            composite = views.get(SPLINE_COMPOSITE)
            values = '' if composite is None else ' (' + ', '.join(
                f'{factor} {composite.effective.get(factor, 1.0):g}' for factor in SPEED_FACTORS) + ')'
            lines.append(f'No entry: the factors of {SPLINE_COMPOSITE} apply{values}. The boxes are empty '
                         'because nothing is set here.')
    elif not view.exists:
        lines.append(f'No entry under {name}: Tesseract defaults.')
    return f'<small>{" ".join(lines)}</small>' if lines else ''


def _margin_warnings(views: Dict[str, EntryView], around: Surroundings) -> List[str]:
    """Margins a plan cannot meet, or that the final check judges more strictly than the planner."""
    out = []
    for profile_type, view in views.items():
        if 'contact_manager_config' in view.effective:
            configs = [view.effective]
        else:
            configs = [view.effective.get(name) or {}
                       for name in ('collision_constraint_config', 'collision_cost_config')]
        margins = [(c.get('contact_manager_config') or {}).get('default_margin') for c in configs
                   if c.get('enabled', True)]
        largest = max((m for m in margins if m is not None), default=None)
        if largest is None:
            continue
        close = sorted((distance, sorted(pair)) for pair, distance in around.static.items() if distance < largest)
        if close:
            distance, pair = close[0]
            out.append(f'⚠ {profile_type}: **default_margin** {largest:g} applies to every link pair. '
                       f'{pair[0]} – {pair[1]} are {distance:.4f} m apart in every pose.')
    check = views.get('contact_check')
    planner = next((views[name] for name in TRAJOPT_COMPOSITES if name in views), None)
    if check is None or planner is None:
        return out
    constraint = planner.effective.get('collision_constraint_config') or {}
    if constraint.get('enabled', True):
        checked = check.effective.get('contact_manager_config')
        planned = constraint.get('contact_manager_config')
        pairs = [(p['first_link'], p['second_link']) for p in (checked or {}).get('pair_margins') or []]
        pairs.append(('', ''))  # default_margin
        if any(pair_margins.margin_for(checked, *pair) > pair_margins.margin_for(planned, *pair)
               for pair in pairs):
            out.append('⚠ contact_check asks for a larger margin than collision_constraint_config: '
                       'a plan can pass TrajOpt and fail the check.')
    return out
