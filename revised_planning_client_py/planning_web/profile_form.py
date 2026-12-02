"""The controls of one profile type: every option, labelled with its name in the profiles YAML.

The controls are built once and then updated in place, so that open folders stay open and a box
being typed in is not drawn again. A change is reported as soon as it is made. ● marks a setting
that is written in the profile; the others show what the server uses. A control without effect
at present is greyed out, and its hint says why.
"""

from typing import Any, Callable, Dict, FrozenSet, List, Optional, Sequence

from revised_planning_client_py.planning_ui import pair_margins, planner_list, profile_fields as fields
from revised_planning_client_py.planning_ui.profile_editor import RESET, EntryView, written
from revised_planning_client_py.planning_ui.profile_fields import format_value, parse_value
from revised_planning_client_py.planning_ui.profile_help import FIELD_HELP
from revised_planning_client_py.planning_ui.profile_options import (
    CARTESIAN, JOINT, Row, Section, combined_margins, inactive_reason, own_margins, sections, value_at)

NONE = '—'
MARK = '● '
DEFAULT_PREFIX = 'default: '  # a dropdown's choice that leaves the setting unwritten
EVERY_LINK = 'every moving link'  # as second_link: one pair with each link that moves
PAIR_KEYS = ('first_link', 'second_link')
COLUMNS = {'collision_constraint_config': 'constraint', 'collision_cost_config': 'cost'}

# on_edit(key, typed, make): ``make(settings, profiles)`` gives {path: value or RESET} when the
# edit is applied. ``typed``: wait until the typing stops. make None: take the edit back.
OnEdit = Callable[[object, bool, Optional[Callable]], None]


class Surroundings:
    """What the pair_margins rows and the IK solver list are made from."""

    def __init__(self, moving: Sequence[str] = (), fixed: Sequence[str] = (),
                 static: Optional[Dict[FrozenSet[str], float]] = None, ik_solvers: Sequence[str] = ()):
        self.moving = tuple(sorted(moving))
        self.fixed = tuple(sorted(fixed))
        self.static = static or {}  # pairs no pose changes -> their distance (m)
        self.ik_solvers = tuple(ik_solvers)


def put(handle, **values) -> None:
    """Set what differs: every assignment is a message to the browser."""
    for name, value in values.items():
        if getattr(handle, name) != value:
            setattr(handle, name, value)


class ProfileForm:
    """Draws into the current GUI container."""

    def __init__(self, gui, profile_type: str, view: EntryView, around: Surroundings, on_edit: OnEdit,
                 pending: Callable[[object], bool], post: Callable[[Callable[[], None]], None]):
        """``pending(key)``: an edit of that control has not been sent yet. ``post(function)``:
        run it on the UI thread."""
        self._post = post
        self._gui = gui
        self._type = profile_type
        self._message = fields.profile_class(profile_type)
        self.around = around
        self._on_edit = on_edit
        self._pending = pending
        self._updaters: List[Callable[[bool], None]] = []
        self.view = view
        self._written = written(view.settings, self._message)
        self._absent = False  # no entry and nothing applies in its place: the boxes stay empty
        self._kind = CARTESIAN
        combined = combined_margins(profile_type)
        layout = sections(profile_type)
        last_combined = max((i for i, s in enumerate(layout) if any(c.name == s.title for c in combined)),
                            default=None)
        for number, section in enumerate(layout):
            self._section(section)
            if number == last_combined:
                self._combined(combined)
        self.update(view, force=True)

    def update(self, view: EntryView, force: bool = False, absent: bool = False,
               kind: str = CARTESIAN) -> None:
        """``force``: also overwrite what is being typed (another waypoint or name is shown, or a
        value was refused). ``kind``: of the waypoint's target."""
        self.view = view
        self._absent = absent
        self._kind = kind
        self._written = written(view.settings, self._message)
        for updater in self._updaters:
            updater(force)

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------

    def _count(self, title: str) -> int:
        return sum(1 for path in self._written if path[0] == title)

    def _section_label(self, title: str) -> str:
        count = self._count(title)
        label = f'{title} ({count} set)' if count else title
        if self._type.startswith('trajopt') and title.startswith((CARTESIAN + '_', JOINT + '_')) \
                and not title.startswith(self._kind + '_'):
            label += f' (not used by a {self._kind.capitalize()} waypoint)'
        return label

    def _section(self, section: Section) -> None:
        if not section.title:
            for row in section.rows:
                self._row(row)
            return
        folder = self._gui.add_folder(self._section_label(section.title), expand_by_default=False)
        with folder:
            heading = ()
            for row in section.rows:
                below = row.path[1:-1]
                if below and below != heading:
                    self._gui.add_markdown(f'**{".".join(below)}**')
                heading = below
                self._row(row)
        self._updaters.append(lambda _force: put(folder, label=self._section_label(section.title)))

    def _row(self, row: Row) -> None:
        kind, path = row.field.kind, row.path
        if kind == fields.PLANNERS:
            self._planners(row)
        elif kind == fields.BLOCKS:
            config = own_margins(self._type, path)
            if config is not None:
                self._pair_editor((config,))
            else:
                self._read_only(row)
        elif kind == fields.BOOL:
            self._choice(path, ('true', 'false'), fields.BOOL)
        elif kind == fields.ENUM:
            self._choice(path, row.field.choices, fields.ENUM)
        elif path[-1] == 'manipulator_ik_solver':
            self._choice(path, self.around.ik_solvers, fields.STRING)
        else:
            self._text(path, kind)

    # ------------------------------------------------------------------
    # One value
    # ------------------------------------------------------------------

    def _label(self, path) -> str:
        return MARK + path[-1] if path in self._written else path[-1]

    def _reason(self, path) -> str:
        return inactive_reason(self._type, path, self.view.effective)

    def _hint(self, path) -> str:
        usual = format_value(value_at(self.view.default, path)) or 'not set'
        parts = [self._reason(path), f'{".".join(path)}.', FIELD_HELP.get(path[-1], ''),
                 f'Tesseract default: {usual}.']
        return ' '.join(part for part in parts if part)

    def _reset_or_set(self, path, value) -> Callable:
        """``value`` None: back to the default."""
        def make(settings, _profiles):
            if value is None:
                return {path: RESET} if path in written(settings, self._message) else {}
            return {path: value}
        return make

    def _choice(self, path, choices: Sequence[str], kind: str) -> None:
        handle = self._gui.add_dropdown(path[-1], (DEFAULT_PREFIX + NONE,) + tuple(choices),
                                        initial_value=DEFAULT_PREFIX + NONE)
        key = (self, path)

        @handle.on_update
        def _(event):
            if event.client is None:
                return
            text = handle.value
            value = None if text.startswith(DEFAULT_PREFIX) else parse_value(kind, text)
            self._on_edit(key, False, self._reset_or_set(path, value))

        def update(force):
            mine = path in self._written
            shown = format_value(value_at(self.view.effective, path))
            usual = format_value(value_at(self.view.default if mine else self.view.effective, path))
            first = DEFAULT_PREFIX + (usual or NONE)
            options = (first,) + tuple(choices)
            if mine and shown and shown not in choices:
                options += (shown,)
            reason = self._reason(path)
            put(handle, label=self._label(path), hint=self._hint(path), disabled=bool(reason))
            if force or not self._pending(key):
                put(handle, options=options)
                put(handle, value=shown if mine and shown else first)
        self._updaters.append(update)

    def _shown(self, path):
        return None if self._absent else value_at(self.view.effective, path)

    def _text(self, path, kind: str) -> None:
        handle = self._gui.add_text(path[-1], '')
        key = (self, path)

        @handle.on_update
        def _(event):
            if event.client is None:
                return
            text = handle.value.strip()
            if self._same(kind, text, self._shown(path)):
                self._on_edit(key, True, None)
                return

            def make(settings, profiles):
                if not text:
                    return self._reset_or_set(path, None)(settings, profiles)
                try:
                    return {path: parse_value(kind, text)}
                except ValueError as error:
                    raise ValueError(f'{path[-1]}: {error}') from None
            self._on_edit(key, True, make)

        def update(force):
            put(handle, label=self._label(path), hint=self._hint(path) + ' Empty: back to the default.',
                disabled=bool(self._reason(path)))
            value = self._shown(path)
            # '0.020' stays as typed while the value is 0.02.
            if force or not (self._pending(key) or self._same(kind, handle.value, value)):
                put(handle, value=format_value(value))
        self._updaters.append(update)

    @staticmethod
    def _same(kind: str, text: str, value) -> bool:
        if not text.strip():
            return value is None or value == '' or value == []
        try:
            return parse_value(kind, text) == value
        except ValueError:
            return False

    # ------------------------------------------------------------------
    # Lists
    # ------------------------------------------------------------------

    def _redrawn(self, signature: Callable[[], Any], build: Callable[[], Callable[[], None]]) -> None:
        """Controls whose number follows the values: ``build()`` draws them and returns what
        updates them; they are built again when ``signature()`` changes."""
        box = self._gui.add_folder(None)
        state: Dict[str, Any] = {'signature': None, 'children': [], 'update': None}

        def update(force):
            now = signature()
            if force or state['update'] is None or now != state['signature']:
                for child in state['children']:
                    child.remove()
                state['signature'], state['children'] = now, []
                with box:
                    state['update'] = build(state['children'].append)
            state['update'](force)
        self._updaters.append(update)

    def _read_only(self, row: Row) -> None:
        handle = self._gui.add_markdown('')
        path = row.path

        def update(_force):
            items = value_at(self.view.effective, path) or []
            if path[-1] == 'pair_margins':  # edited in the table below, with the other config's
                count = f'{len(items)} pair{"s" if len(items) != 1 else ""}' if items else 'none'
                handle.content = f'{self._label(path)}: {count} <small>(table below)</small>'
                return
            lines = [f'{self._label(path)}: ' + ('' if items else 'none')]
            for item in items:
                if all(k in item for k in PAIR_KEYS):
                    rest = ', '.join(format_value(v) for k, v in item.items() if k not in PAIR_KEYS)
                    lines.append(f'- {item["first_link"]} – {item["second_link"]}: {rest}')
                else:
                    lines.append('- ' + ', '.join(f'{k}: {format_value(v)}' for k, v in item.items()))
            handle.content = '\n'.join(lines) + '\n\n<small>Edit in the YAML.</small>'
        self._updaters.append(update)

    def _planners(self, row: Row) -> None:
        """OMPL runs one thread per entry. Under each planner's type are its parameters."""
        path = row.path
        types = {f.name: f.message for f in fields.describe(row.field.message)}
        kinds = list(types)
        key = (self, path)

        def in_effect() -> list:
            return [next(iter(entry.items())) for entry in value_at(self.view.effective, path) or []]

        def build(keep):
            gui = self._gui
            head = gui.add_markdown('')
            keep(head)
            handles, parameter_updates = [], []
            for place, (kind, _) in enumerate(in_effect()):
                chosen = gui.add_dropdown(f'planner {place + 1}', [NONE] + kinds, initial_value=kind,
                                          hint=f'{NONE} removes it.')
                handles.append(chosen)
                keep(chosen)
                if not fields.describe(types[kind]):
                    continue  # a planner without parameters
                folder = gui.add_folder(f'{kind} parameters', expand_by_default=False)
                keep(folder)  # removes its controls with it
                with folder:
                    updates = [self._planner_parameter(path, place, kind, parameter)
                               for parameter in fields.describe(types[kind])]
                parameter_updates.append((folder, place, kind, updates))
            added = gui.add_dropdown('add planner', [NONE] + kinds, initial_value=NONE,
                                     hint='One thread per planner.')
            handles.append(added)
            note = gui.add_markdown('')
            back = gui.add_button('planners: default', color='gray')
            for handle in (added, note, back):
                keep(handle)

            def edit(event):
                if event.client is None:
                    return
                before = [kind for kind, _ in in_effect()]
                chosen = [None if h.value == NONE else h.value for h in handles]

                def make(settings, _profiles):
                    new = planner_list.with_types(planner_list.entries(value_at(settings, path), before), chosen)
                    return {path: new or RESET}
                self._on_edit(key, False, make)
            for handle in handles:
                handle.on_update(edit)
            back.on_click(lambda _event: self._on_edit(key, False, self._reset_or_set(path, None)))

            def update(force):
                now = in_effect()
                head.content = self._label(path)
                back.visible = path in self._written
                if not self._pending(key):
                    for handle, (kind, _) in zip(handles, now):
                        put(handle, value=kind)
                mine = planner_list.entries(value_at(self.view.settings, path), [kind for kind, _ in now])
                for folder, place, kind, updates in parameter_updates:
                    count = len(mine[place][1]) if place < len(mine) else 0
                    put(folder, label=f'{kind} parameters' + (f' ({count} set)' if count else ''))
                    for one in updates:
                        one(force)
                solver = value_at(self.view.effective, path[:-1]) or {}
                note.content = ''
                if solver.get('optimize') and all(kind == 'rrt_connect' for kind, _ in now):
                    note.content = ('⚠ rrt_connect is not an optimizing planner: **optimize** changes nothing '
                                    'here. An optimizing one is, for example, rrt_star.')
            return update

        self._redrawn(lambda: tuple(kind for kind, _ in in_effect()), build)

    def _planner_parameter(self, path, place: int, kind: str, parameter) -> Callable[[bool], None]:
        """One parameter of the planner in ``place``; returns what updates it."""
        name, value_kind = parameter.name, parameter.kind
        key = (self, path, place, name)

        def effective():
            planners = value_at(self.view.effective, path) or []
            return (planners[place].get(kind) or {}).get(name) if place < len(planners) else None

        def mine() -> bool:
            written_list = value_at(self.view.settings, path) or []
            return place < len(written_list) and name in (written_list[place].get(kind) or {})

        def usual() -> str:
            if not mine():
                return format_value(effective())
            return format_value(self.view.planner_defaults.get(kind, {}).get(name))

        def change(value) -> Callable:
            """``value`` None: unset."""
            before = [k for k, _ in (next(iter(e.items())) for e in value_at(self.view.effective, path) or [])]

            def make(settings, _profiles):
                old = planner_list.entries(value_at(settings, path), before)
                new = planner_list.with_parameter(old, place, kind, name, value)
                return {} if new is None else {path: new}
            return make

        if value_kind == fields.BOOL:
            handle = self._gui.add_dropdown(name, (DEFAULT_PREFIX + NONE, 'true', 'false'),
                                            initial_value=DEFAULT_PREFIX + NONE)
        else:
            handle = self._gui.add_text(name, format_value(effective()))

        @handle.on_update
        def _(event):
            if event.client is None:
                return
            text = handle.value.strip()
            if value_kind == fields.BOOL:
                value = None if text.startswith(DEFAULT_PREFIX) else parse_value(value_kind, text)
                self._on_edit(key, False, change(value))
                return
            if text and self._same(value_kind, text, effective()):
                self._on_edit(key, True, None)
                return
            try:
                make = change(parse_value(value_kind, text) if text else None)
            except ValueError as error:
                message = f'{name}: {error}'

                def make(_settings, _profiles):
                    raise ValueError(message)
            self._on_edit(key, True, make)

        def update(force: bool) -> None:
            hint = f'{kind}: {name}. Tesseract default: {usual() or "not known"}.'
            put(handle, label=MARK + name if mine() else name)
            if value_kind == fields.BOOL:
                first = DEFAULT_PREFIX + (usual() or NONE)
                put(handle, hint=hint)
                if force or not self._pending(key):
                    put(handle, options=(first, 'true', 'false'))
                    put(handle, value=format_value(effective()) if mine() else first)
                return
            put(handle, hint=hint + ' Empty: back to the default.')
            if force or not (self._pending(key) or self._same(value_kind, handle.value, effective())):
                put(handle, value=format_value(effective()))
        return update

    # --- pair_margins ----------------------------------------------------------

    def _pair_table(self, configs) -> list:
        return pair_margins.table(self.view.settings, configs, self.around.moving)

    def _combined(self, configs) -> None:
        def label() -> str:
            count = len(self._pair_table(configs))
            return f'pair_margins ({count} pair{"s" if count != 1 else ""})' if count else 'pair_margins'
        folder = self._gui.add_folder(label(), expand_by_default=False)
        with folder:
            self._pair_editor(configs, titled=False)
        self._updaters.append(lambda _force: put(folder, label=label()))

    def _config_off(self, config) -> str:
        """Why margins of ``config`` have no effect; '' when they have one."""
        return self._reason(config.prefix + ('pair_margins',))

    def _pair_editor(self, configs, titled: bool = True) -> None:
        """The pairs as a table, and below it one pair to set or remove: choose the two links, and
        the boxes show the margins the pair has."""
        gui = self._gui
        title = gui.add_markdown('') if titled else None
        table_md = gui.add_markdown('')
        first_dd = gui.add_dropdown('first_link', [NONE], hint='Choose two links to add, change or remove '
                                    'their pair. Type to search.')
        second_dd = gui.add_dropdown('second_link', [NONE], hint=f'{EVERY_LINK}: a pair of first_link with '
                                     'each link that moves.')
        boxes = {}
        for number, config in enumerate(configs):
            column = COLUMNS.get(config.name, 'margin')
            follows = (f' Filled with the {COLUMNS[configs[0].name]} margin + {config.extra:g}, until you type '
                       'here. Empty: no pair in this config.') if number else ''
            label = f'{column} margin' if len(configs) > 1 else column
            boxes[config.name] = gui.add_text(label, '', hint=f'{config.name}: margin (m).{follows}')
        note = gui.add_markdown('')
        set_btn = gui.add_button('Set pair margin', disabled=True)
        remove_btn = gui.add_button('Remove pair', color='gray', disabled=True)
        key = (self, 'pairs', configs[0].prefix)
        state = {'filled': None, 'follow': True}

        def seconds(first: str, second: str, to_set: bool) -> list:
            if first == NONE or second in (NONE, first):
                return []
            if second != EVERY_LINK:
                return [second]
            # A new pair that no pose moves apart could never be met, or never matters.
            return [link for link in self.around.moving
                    if link != first and not (to_set and frozenset((first, link)) in self.around.static)]

        def typed() -> dict:
            """The margins in the boxes, of the configs that are on. ValueError for other text."""
            out = {}
            for config in configs:
                if self._config_off(config):
                    continue
                text = boxes[config.name].value.strip()
                try:
                    out[config.name] = float(text) if text else None
                except ValueError:
                    raise ValueError(f'pair_margins: {text!r} is not a number') from None
            return out

        def change(targets: list, margins: dict) -> Callable:
            first, effective = first_dd.value, self.view.effective

            def make(settings, _profiles):
                return pair_margins.changes(settings, effective, configs, first, targets, margins, RESET)
            return make

        def would_change(targets: list, margins: dict) -> bool:
            return bool(targets and change(targets, margins)(self.view.settings, None))

        def show(force: bool = False) -> None:
            around = self.around
            written_pairs = self._pair_table(configs)
            links = list(around.fixed) + list(around.moving)
            links += sorted({link for a, b, _ in written_pairs for link in (a, b)} - set(links))
            put(first_dd, options=(NONE,) + tuple(links))
            first = first_dd.value
            put(second_dd, options=(NONE, EVERY_LINK) + tuple(link for link in links if link != first),
                disabled=first == NONE)
            targets = seconds(first, second_dd.value, to_set=False)
            now = pair_margins.margins_of(self.view.settings, configs, first, targets) if targets else {}
            filled = (first, second_dd.value, tuple(now.get(c.name) for c in configs))
            if force or filled != state['filled']:
                state['filled'] = filled
                base = now.get(configs[0].name)
                for config in configs:
                    value = now.get(config.name)
                    put(boxes[config.name], value='' if value is None else f'{value:g}')
                # The other boxes follow the first one only where they did so far.
                state['follow'] = all(
                    now.get(c.name) is None if base is None else
                    now.get(c.name) is not None and abs(now[c.name] - base - c.extra) < 1e-9
                    for c in configs[1:])
            for config in configs:
                put(boxes[config.name], disabled=not targets or bool(self._config_off(config)))
            buttons()
            note.content = about(first, second_dd.value)

        def buttons() -> None:
            first, second = first_dd.value, second_dd.value
            try:
                margins = typed()
                useful = any(v is not None for v in margins.values()) and \
                    would_change(seconds(first, second, to_set=True), margins)
            except ValueError:
                useful = True  # pressing says what is wrong
            put(set_btn, disabled=not useful)
            everything = {config.name: None for config in configs}
            put(remove_btn, disabled=not would_change(seconds(first, second, to_set=False), everything))

        def about(first: str, second: str) -> str:
            lines = [f'{reason} Its margin stays as it is.' for reason in
                     (self._config_off(c) for c in configs) if reason]
            if first != NONE and second == EVERY_LINK:
                left_out = sorted(set(seconds(first, second, False)) - set(seconds(first, second, True)))
                lines.append(f'{len(seconds(first, second, True))} pairs.' + (
                    f' Left out, as far apart in every pose: {", ".join(left_out)}.' if left_out else ''))
            distance = self.around.static.get(frozenset((first, second)))
            if distance is not None:
                lines.append(f'⚠ {first} – {second} are {distance:.4f} m apart in every pose: a larger margin '
                             'cannot be met.')
            return f'<small>{" ".join(lines)}</small>' if lines else ''

        def update(force: bool) -> None:
            if title is not None:
                title.content = self._label(configs[0].prefix + ('pair_margins',))
            table_md.content = self._table_text(configs)
            show(force)
        self._updaters.append(update)

        def on_user(handle, action) -> None:
            @handle.on_update
            def _(event):
                if event.client is not None:
                    self._post(action)

        on_user(first_dd, show)
        on_user(second_dd, show)

        def edited_first() -> None:
            if state['follow']:
                text = boxes[configs[0].name].value.strip()
                for config in configs[1:]:
                    try:
                        put(boxes[config.name], value=f'{round(float(text) + config.extra, 9):g}')
                    except ValueError:
                        put(boxes[config.name], value='')
            buttons()

        def edited_other() -> None:
            state['follow'] = False
            buttons()

        for number, config in enumerate(configs):
            on_user(boxes[config.name], edited_other if number else edited_first)

        def press_set() -> None:
            targets = seconds(first_dd.value, second_dd.value, to_set=True)
            try:
                margins = typed()
            except ValueError as error:
                message = str(error)

                def refuse(_settings, _profiles):
                    raise ValueError(message)
                self._on_edit(key, False, refuse)
                return
            if targets:
                self._on_edit(key, False, change(targets, margins))

        def press_remove() -> None:
            targets = seconds(first_dd.value, second_dd.value, to_set=False)
            if targets:
                self._on_edit(key, False, change(targets, {config.name: None for config in configs}))

        set_btn.on_click(lambda _event: self._post(press_set))
        remove_btn.on_click(lambda _event: self._post(press_remove))

    def _table_text(self, configs) -> str:
        """The pairs as markdown tables, one per first link."""
        rows = self._pair_table(configs)
        if not rows:
            return 'No pairs.'
        heads = [COLUMNS.get(c.name, 'margin') + (' (off)' if self._config_off(c) else ' (m)') for c in configs]
        out = []
        for first in dict.fromkeys(a for a, _, _ in rows):
            out.append(f'| {first} – | ' + ' | '.join(heads) + ' |')
            out.append('|:--|' + '--:|' * len(configs))
            for a, second, margins in rows:
                if a == first:
                    cells = [f'{margins[c.name]:g}' if c.name in margins else NONE for c in configs]
                    out.append(f'| {second} | ' + ' | '.join(cells) + ' |')
            out.append('')
        return '\n'.join(out)
