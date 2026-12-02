"""What the robot does at the selected waypoint: the preview, the IK solutions and the choice of
one of them."""

import math
from typing import Callable, Optional

from revised_planning_client_py.planning_ui import planner_help

NONE = '—'


def degrees(values) -> str:
    return ' '.join(f'{math.degrees(v):+.0f}' for v in values)


class WaypointInfo:
    def __init__(self, server, session, post: Callable, guarded: Callable, warnings_in):
        """Draws into the current GUI container, and the warnings into ``warnings_in``."""
        gui = server.gui
        self._session = session
        self.preview_md = gui.add_markdown('')
        with warnings_in:
            self.warning_md = gui.add_markdown('')
        self.solution_dd = gui.add_dropdown('Show solution', [NONE], visible=False)
        self.pin_btn = gui.add_button('Pin this solution', visible=False,
                                      hint='Make it a joint target: the preview becomes exact')
        self.solutions_md = gui.add_markdown('')
        self.legend_folder = gui.add_folder('How to read the table', visible=False)
        with self.legend_folder:
            self.legend_md = gui.add_markdown('')
        with gui.add_folder('What the chosen pipeline does here'):
            self.help_md = gui.add_markdown('')

        @self.solution_dd.on_update
        def _(event):
            if event.client is not None and self.solution_dd.value != NONE:
                index = self._index(self.solution_dd.value)
                post(lambda: guarded(lambda: session.show_solution(index)))

        @self.pin_btn.on_click
        def _(_event):
            if self.solution_dd.value != NONE:
                index = self._index(self.solution_dd.value)
                post(lambda: guarded(lambda: session.pin(index)))

    @staticmethod
    def _index(option: str) -> int:
        return int(option.rsplit('#', 1)[1])

    def refresh_help(self, kind: Optional[str] = None) -> None:
        self.help_md.content = self._help(planner_help.pipeline(self._session.program.pipeline), kind)

    def refresh(self) -> None:
        s = self._session
        preview = s.preview
        self.warning_md.content = ''
        self.solutions_md.content = ''
        self.legend_md.content = ''
        self.refresh_help(preview.kind if preview else None)
        options, shown, rows = [], NONE, []
        if preview is None:
            self.preview_md.content = ''
            self._show_choice(options, shown)
            return
        target = s.program.moves[preview.index].target if preview.index < len(s.program.moves) else None
        title = f'**Waypoint {preview.index + 1}.** '
        if getattr(target, 'has_tolerance', False):
            title += ('It allows a tolerance, so the planner may arrive differently from the exact pose shown '
                      'here. ')
        if preview.error:
            self.preview_md.content = f'{title}No preview: {preview.error}'
        elif preview.kind == 'joint':
            pose = preview.tcp_pose
            closest = (f'closest {preview.closest.link_a} – {preview.closest.link_b} '
                       f'{preview.closest.distance * 1000:.0f} mm' if preview.closest else 'nothing within 5 cm')
            state = '**in collision**' if preview.in_collision else 'collision-free'
            self.preview_md.content = (
                f'{title}**Exact.** {planner_help.PINNED_HELP}\n\nTool at ({pose.position[0]:.3f}, '
                f'{pose.position[1]:.3f}, {pose.position[2]:.3f}) m; {state}, {closest}. The green ghost is this '
                'pose (red if it collides).')
        else:
            free = sum(1 for c in preview.configurations if c.free_members)
            self.preview_md.content = (
                f'{title}**{planner_help.GUESS_LABEL}**\n\n{len(preview.configurations)} configurations, {free} '
                'without a problem. The green ghost shows the one marked **▶**. **Pin** it to require it. After '
                'planning, the blue ghost shows the pose actually reached.')
            rows = ['| # | Joints (°) | State | Closest links | Usable copies |', '|---|---|---|---|---|']
            for number, config in enumerate(preview.configurations, start=1):
                solution = preview.solutions[config.best]
                state = ', '.join(config.notes) or 'free'
                closest = (f'{config.closest.link_a} – {config.closest.link_b} {config.closest.distance * 1000:.0f} mm'
                           if config.closest else '> 5 cm')
                option = f'{number}: {degrees(solution.positions)} ({state}) #{config.best}'
                options.append(option)
                if config.best == preview.shown:
                    shown = option
                row = f'**▶{number}**' if config.best == preview.shown else str(number)
                rows.append(f'| {row} | {degrees(solution.positions)} | {state} | {closest} | '
                            f'{config.free_members}/{len(config.members)} |')
        self._show_choice(options, shown)
        if options:
            self.solutions_md.content = '\n'.join(rows)
            self.legend_md.content = self._legend(preview.joint_names)
        self.warning_md.content = ' '.join(f'⚠ {w}' for w in preview.warnings)

    def _show_choice(self, options, shown) -> None:
        wanted = options or [NONE]
        if tuple(self.solution_dd.options) != tuple(wanted):
            self.solution_dd.options = wanted
        self.solution_dd.value = shown if shown in wanted else wanted[0]
        for handle in (self.solution_dd, self.pin_btn, self.legend_folder):
            handle.visible = bool(options)

    @staticmethod
    def _legend(joint_names) -> str:
        order = ', '.join(name[:-len('_joint')] if name.endswith('_joint') else name for name in joint_names)
        return ('Each row is one way the arm can hold the tool at this pose. Rows without a problem come first, '
                'nearest the previous waypoint first. This order is a guess, not a prediction.\n\n'
                f'- **Joints (°)**, in this order: {order}.\n'
                '- **State**: *free* = inside the joint limits and no collision.\n'
                '- **Closest links**: the nearest pair within 5 cm; a negative distance means they overlap.\n'
                '- **Usable copies**: a joint that turns more than one revolution reaches the same arm shape at '
                'angle ± 360°. Shown: how many of these copies are free / how many exist.')

    @staticmethod
    def _help(info, kind: Optional[str]) -> str:
        tips = '\n'.join(f'- {tip}' for tip in info.tips)
        text = f'**{info.name}**: {info.summary}.\n\n**Cartesian waypoints:** {info.cartesian_help}\n\n'
        if kind == 'joint':
            text += f'**This waypoint:** {planner_help.PINNED_HELP}\n\n'
        return text + (tips + '\n\n' if tips else '') + (
            '*Giving TrajOpt a starting guess (seed) for a Cartesian waypoint is not available yet. Pin instead.*')
