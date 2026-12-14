"""About the shown plan: what it reached, what was sent differently, what it was planned from."""

import math
from typing import Callable, Optional

from revised_planning_client_py.planning_ui.plan_history import PlanRecord, input_changes
from revised_planning_client_py.planning_ui.profile_set import dump
from revised_planning_client_py.planning_web.waypoint_info import degrees

PREVIOUS = 'the plan before'
MARKS = {'planned': '✔', 'failed': '✘', 'cancelled': '■'}


def readable(change: str) -> str:
    """'setting Task.NAME.type.a.b: 1 → 2' -> '**NAME**, type: a › b: 1 → 2' (it can wrap)."""
    if not change.startswith('setting '):
        return change
    where, _, what = change[len('setting '):].partition(': ')
    parts = where.split('.')
    if len(parts) < 3:
        return change
    setting = ' › '.join(parts[3:])
    return f'**{parts[1]}**, {parts[2]}: ' + (f'{setting}: {what}' if setting else what)


def scene_changes(before: PlanRecord, after: PlanRecord) -> list:
    """The planning scene of the two plans, when it differed."""
    old, new = before.view.scene, after.view.scene
    if old is None or new is None or old == new:
        return []
    if old.server != new.server:
        return ['planning scene: the planning server was restarted in between']
    return [f'planning scene: revision {old.revision} → {new.revision} (changed in between)']


class PlanInfo:
    """Under the playback: the reached poses, the comparison and the details of the shown plan."""

    def __init__(self, server, session, post: Callable, guarded: Callable, path_changed: Callable[[], None]):
        """Draws into the current GUI container. ``path_changed()``: the compared plan to draw changed."""
        gui = server.gui
        self._session = session
        self.reached_folder = gui.add_folder('Reached poses', visible=False, expand_by_default=False)
        with self.reached_folder:
            self.reached_md = gui.add_markdown('')
        self.changes_folder = gui.add_folder('Compare with previous plans', visible=False,
                                             expand_by_default=False)
        with self.changes_folder:
            self.compare_dd = gui.add_dropdown('Compare with', [PREVIOUS])
            self.compare_path_cb = gui.add_checkbox('Show its tool path', False, hint='In orange')
            self.changes_md = gui.add_markdown('')
        self.details_folder = gui.add_folder('Plan details and settings sent', visible=False,
                                             expand_by_default=False)
        with self.details_folder:
            self.detail_md = gui.add_markdown('')
            self.sent_md = gui.add_markdown('')

        def compare():
            self._refresh_changes()
            path_changed()

        @self.compare_dd.on_update
        def _(event):
            if event.client is not None:
                post(lambda: guarded(compare))

        self.compare_path_cb.on_update(lambda _event: post(lambda: guarded(path_changed)))

    def compared(self) -> Optional[PlanRecord]:
        """The plan the shown one is compared with."""
        history, record = self._session.history, self._session.shown_plan
        if record is None:
            return None
        value = self.compare_dd.value
        return history.previous(record) if value == PREVIOUS else history.get(int(value[1:]))

    def refresh(self) -> None:
        record = self._session.shown_plan
        for folder in (self.changes_folder, self.details_folder):
            folder.visible = record is not None
        self.reached_folder.visible = record is not None and bool(record.view.reached)
        if record is None:
            self.reached_md.content = self.detail_md.content = self.sent_md.content = ''
        else:
            self.detail_md.content = self._details(record)
            self.reached_md.content = self._reached_table(record)
            self.sent_md.content = f'```yaml\n{dump(record.sent.profiles) if record.sent.profiles else "(none)"}\n```'
        self._refresh_changes()

    def _details(self, record: PlanRecord) -> str:
        sent = record.sent
        parts = [record.message]
        if record.result.task_times:
            parts.append(f'Time per step: {record.result.task_times}')
        parts.append(f'{sent.pipeline}, IK solver {sent.ik_solver or "default"}, program profile '
                     f'**{sent.program_profile}**, profiles `{sent.profiles_file or "(none)"}`'
                     + (' with unsaved changes' if sent.profiles_edited else ''))
        parts.append('\n'.join(f'- {m.label[:1].upper()}{m.label[1:]}: {"Cartesian" if m.is_cartesian else "joints"}, '
                               f'{m.move_type}, {m.profile}' for m in sent.moves))
        parts.append('**Profiles sent:**')
        return '\n\n'.join(parts)

    @staticmethod
    def _reached_table(record: PlanRecord) -> str:
        if not record.view.reached:
            return ''
        rows = ['| Waypoint | Reached joints (°) | Error | Compared with the preview |', '|---|---|---|---|']
        for number, (move, reached) in enumerate(zip(record.sent.moves, record.view.reached), 1):
            error = f'{reached.error * 1000:.1f} mm' if move.is_cartesian else f'{math.degrees(reached.error):.2f} °'
            if not move.is_cartesian:
                compare = 'exact target'
            elif reached.tolerant:
                compare = 'has a tolerance: not compared'
            elif not reached.previewed:
                compare = 'no preview yet (select it)' if record.current else 'not compared (no preview)'
            elif reached.differs_from_preview:
                compare = '**another configuration than previewed**'
            else:
                compare = 'as previewed'
            rows.append(f'| {number} | {degrees(reached.positions)} | {error} | {compare} |')
        return '\n'.join(rows)

    def _refresh_changes(self) -> None:
        history = self._session.history
        record = self._session.shown_plan
        options = [PREVIOUS] + [f'#{r.number}' for r in history.records
                                if record is None or r.number != record.number]
        value = self.compare_dd.value if self.compare_dd.value in options else PREVIOUS
        if tuple(self.compare_dd.options) != tuple(options):
            self.compare_dd.options = options
        self.compare_dd.value = value
        if record is None:
            self.changes_md.content = ''
            return
        other = self.compared()
        if other is None:
            self.changes_md.content = 'This is the first plan.'
            return
        changes = scene_changes(other, record) + input_changes(other.sent, record.sent)
        head = f'Plan #{record.number} compared with #{other.number}:'
        if not changes:
            known = other.view.scene is not None and record.view.scene is not None
            self.changes_md.content = (
                f'{head} sent the same' + (', in the same scene. A different result comes from the planner '
                                           'itself.' if known else '. Whether the scene was the same is not known.'))
            return
        listed = '\n'.join(f'- {readable(line)}' for line in changes[:30])
        more = f'\n- … and {len(changes) - 30} more' if len(changes) > 30 else ''
        self.changes_md.content = f'{head}\n{listed}{more}'
