"""Planned position, velocity and acceleration of one joint of the shown plan, with the joint
limits loaded in Tesseract when it was planned. The values are those of the trajectory the planning
server returned; the plot joins the states with straight lines."""

from typing import Callable

import numpy as np
from viser import uplot

LINE = '#1f6fd1'
LIMIT = '#d9480f'
# title, unit, PlanResult attribute, limits of a JointLimit
QUANTITIES = (
    ('position', 'rad', 'points', lambda limit: (limit.lower, limit.upper)),
    ('velocity', 'rad/s', 'velocities', lambda limit: (-limit.velocity, limit.velocity)),
    ('acceleration', 'rad/s²', 'accelerations', lambda limit: (-limit.acceleration, limit.acceleration)),
)


def series_of(result, joint: str, attribute: str) -> np.ndarray:
    """The joint's column of ``result.<attribute>``, empty when the trajectory has none."""
    rows = getattr(result, attribute)
    column = result.joint_names.index(joint)
    if len(rows) != len(result.times) or any(len(row) <= column for row in rows):
        return np.array([])
    return np.array([row[column] for row in rows], dtype=float)


class JointPlots:
    def __init__(self, server, session, post: Callable, guarded: Callable):
        """Draws into the current GUI container."""
        self._gui = server.gui
        self._session = session
        self._shown = None
        self._plots = []
        self.folder = self._gui.add_folder('Joint plots', visible=False)
        with self.folder:
            self.joint_dd = self._gui.add_dropdown('Joint', ['—'])
            self.limits_cb = self._gui.add_checkbox('Show limits', True,
                                                    hint='The joint limits loaded in Tesseract. Without them '
                                                         'the axis fits the planned values.')
            self.note_md = self._gui.add_markdown('')

        @self.joint_dd.on_update
        def _(event):
            if event.client is not None:
                post(lambda: guarded(self._draw))

        self.limits_cb.on_update(lambda _event: post(lambda: guarded(self._draw)))

    def refresh(self) -> None:
        record = self._session.shown_plan
        result = record.result if record is not None and record.result.successful else None
        if result is self._shown:
            return
        self._shown = result
        self.folder.visible = result is not None and bool(result.joint_names)
        if not self.folder.visible:
            self._clear()
            return
        names = list(result.joint_names)
        value = self.joint_dd.value if self.joint_dd.value in names else names[0]
        if tuple(self.joint_dd.options) != tuple(names):
            self.joint_dd.options = names
        self.joint_dd.value = value
        self._draw()

    def _clear(self) -> None:
        for plot in self._plots:
            plot.remove()
        self._plots = []

    def _draw(self) -> None:
        self._clear()
        record, result = self._session.shown_plan, self._shown
        if record is None or result is None or self.joint_dd.value not in result.joint_names:
            return
        joint = self.joint_dd.value
        limit = record.view.limits.get(joint)
        times = np.array(result.times, dtype=float)
        notes = []
        if limit is None:
            notes.append('The limits of this joint were not available when this was planned.')
        with self.folder:
            for title, unit, attribute, bounds in QUANTITIES:
                values = series_of(result, joint, attribute)
                if not len(values):
                    notes.append(f'The trajectory has no {title}.')
                    continue
                data = [times, values]
                series = [uplot.Series(label='t (s)'), uplot.Series(label=title, stroke=LINE, width=2)]
                heading = f'{title} ({unit})'
                if limit is not None:
                    low, high = bounds(limit)
                    heading += f', limits {low:.3f} … {high:.3f}'
                    if self.limits_cb.value:
                        for name, value in (('lower limit', low), ('upper limit', high)):
                            data.append(np.full(len(times), value))
                            series.append(uplot.Series(label=name, stroke=LIMIT, width=1, dash=(6, 4),
                                                       points=uplot.Series_Points(show=False)))
                self._plots.append(self._gui.add_uplot(
                    tuple(data), tuple(series), title=heading, aspect=1.7,
                    scales={'x': uplot.Scale(time=False)}))
        self.note_md.content = '  \n'.join(notes)
