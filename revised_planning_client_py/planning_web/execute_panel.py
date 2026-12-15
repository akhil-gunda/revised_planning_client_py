"""Execute the shown plan on the robot: why it is possible or not, the confirmation, progress and
Cancel execution. Execution is ros2_control (the trajectory executor), not Tesseract."""

import time
from typing import Callable

from revised_planning_client_py.execution_checks import start_distance
from revised_planning_client_py.planning_ui.plan_history import PlanRecord

OUTCOMES = {'succeeded': ('Executed', 'green'), 'canceled': ('Execution cancelled', 'yellow'),
            'refused': ('Not executed', 'red'), 'failed': ('Execution failed', 'red'),
            'unknown': ('Robot state unknown', 'red')}
CANCEL_HINT = 'Cancels the motion at the trajectory controller. It is not an emergency stop.'


def hardware_text(values) -> str:
    plugins = values.get('hardware_plugins', '') or 'unknown'
    if values.get('mock') == 'true':
        return f'`{plugins}` (ros2_control mock)'
    return f'`{plugins}`: **not the mock, it may be a real robot**'


def confirmation(record: PlanRecord, state, joints) -> str:
    """What is about to run, as markdown."""
    result = record.view.result
    distance, joint = start_distance(result.points[0], result.joint_names, joints)
    rows = [('Hardware', hardware_text(state.values)),
            ('Controller', f'`{state.values.get("controller", "?")}`'),
            ('Motion', f'{len(result.points)} states, {record.duration:.2f} s as planned'),
            ('Planned', f'{record.time} with {record.sent.pipeline}'),
            ('Start difference', f'{distance:.4f} rad ({joint}); the executor allows {state.start_tolerance} rad'
             if distance is not None else 'unknown')]
    if state.values.get('speed_scaling'):
        rows.append(('Speed scaling', f'{state.values["speed_scaling"]} %'))
    for key, label in (('robot_mode', 'Robot mode'), ('safety_mode', 'Safety mode')):
        if state.values.get(key):
            rows.append((label, state.values[key]))
    text = '| | |\n|---|---|\n' + '\n'.join(f'| {name} | {value} |' for name, value in rows)
    if not record.current:
        text += '\n\n⚠ **The program or its settings changed since this plan.** The robot does what was planned then.'
    return text + ('\n\n**The robot will move.** *Cancel execution* is not an emergency stop: keep the '
                   'robot\'s own stop within reach.')


class ExecutePanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable,
                 show: Callable[[], None]):
        """Draws into the current GUI container. ``show()``: open what it is in."""
        gui = server.gui
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._show = show
        self.execute_btn = gui.add_button('Execute', color='orange', disabled=True,
                                          hint='Runs the shown plan on the robot, after a confirmation')
        self.cancel_btn = gui.add_button('Cancel execution', color='red', visible=False, hint=CANCEL_HINT)
        self.md = gui.add_markdown('')

        @self.execute_btn.on_click
        def _(event):
            if event.client is not None:
                post(lambda: guarded(lambda: self.confirm(event.client)))

        self.cancel_btn.on_click(lambda _e: post(lambda: guarded(session.cancel_execution)))

    def refresh(self) -> None:
        s = self._session
        record, state, running = s.shown_plan, s.executor.state(), s.execution
        blocker = s.execution_blocker(record)
        if running is not None:
            what = 'Cancel requested' if running.cancelling else 'Executing'
            text = (f'⏳ **{what}, plan #{running.number}:** {time.monotonic() - running.started:.0f} s '
                    f'(planned {running.duration:.1f} s)')
            if state is not None and state.values.get('speed_scaling'):
                text += f', speed scaling {state.values["speed_scaling"]} %'
        elif state is not None and state.executing:
            text = (f'**The executor has a motion this page is not following** ({state.message}). '
                    '*Cancel execution* cancels it.')
        elif blocker:
            text = f'Execute is disabled: {blocker}.'
        else:
            text = f'Plan #{record.number} can be executed on `{state.values.get("controller", "?")}`.'
        if state is not None:
            text += f'\n\nHardware: {hardware_text(state.values)}'
        if self.md.content != text:
            self.md.content = text
        disabled = bool(blocker) or running is not None
        if self.execute_btn.disabled != disabled:
            self.execute_btn.disabled = disabled
        # Whenever there may be a motion, also one this page did not start; never greyed out, so
        # that a cancel that got lost can be sent again.
        visible = running is not None or (state is not None and state.executing)
        if self.cancel_btn.visible != visible:
            self.cancel_btn.visible = visible
            if visible:  # a motion started: Cancel execution must not be in a closed bar
                self._show()

    def confirm(self, client) -> None:
        """Ask the user who pressed Execute; only their confirmation starts the motion."""
        s = self._session
        record, state = s.shown_plan, s.executor.state()
        blocker = s.execution_blocker(record)
        if blocker or state is None:
            self._notify('Not executed', blocker or 'the executor is gone', 'red')
            return
        number = record.number
        with client.gui.add_modal(f'Execute plan #{number}?') as modal:
            client.gui.add_markdown(confirmation(record, state, s.joints))
            go = client.gui.add_button('Execute', color='orange')
            back = client.gui.add_button('Back', color='gray')
        pressed = []

        @go.on_click
        def _(_event):
            if not pressed:  # a double click sends one motion
                pressed.append(True)
                modal.close()
                self._post(lambda: self._guarded(lambda: s.execute(number)))

        back.on_click(lambda _event: modal.close())

    def finished(self) -> None:
        outcome, text = self._session.execution_outcome
        title, color = OUTCOMES.get(outcome, ('Execution', 'yellow'))
        self._notify(title, text, color)
        self.refresh()
