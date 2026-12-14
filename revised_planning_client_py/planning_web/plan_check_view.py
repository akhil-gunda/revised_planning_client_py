"""Plan check: Tesseract's checkTrajectory on the shown plan, in the scene as it is now. Its
settings, its contacts, and for a chosen contact the robot and the closest points in 3D."""

from typing import Callable

import numpy as np

from revised_planning_client_py.planning_ui import plan_check

NONE = '—'
POINT_COLOR = (230, 40, 40)


def result_text(check, plan_scene, now_stamp) -> str:
    """Markdown of one finished check (a PlanCheck of the session)."""
    if check.error:
        return f'**The check failed:** {check.error}'
    response = check.response
    text = (f'Checked with `{check.settings.check_type}` in the scene as it was then (revision '
            f'{response.revision}).')
    notes = plan_check.scene_notes(response, check.stamp, plan_scene, now_stamp)
    if notes:
        text += ' ' + ' '.join(notes)
    shown = len(response.contacts)
    text += f'\n\n**{response.total_contacts} contact(s)** reported by Tesseract'
    if shown < response.total_contacts:
        text += f'; the {shown} closest are listed'
    summary = '\n'.join(plan_check.summary_lines(response.summary))
    return text + f'.\n\n```\n{summary}\n```'


def contact_text(contact) -> str:
    points = ' and '.join(f'({p.x:.3f}, {p.y:.3f}, {p.z:.3f})' for p in contact.nearest_points)
    normal = contact.normal
    text = (f'**{contact.link_names[0]} – {contact.link_names[1]}**, distance {contact.distance:.4f} m '
            f'at step {plan_check.step_text(contact)}\n\nClosest points {points} m, normal '
            f'({normal.x:.2f}, {normal.y:.2f}, {normal.z:.2f}).')
    if any(t >= 0 for t in contact.cc_time):
        text += (f' Continuous check: cc_time {contact.cc_time[0]:.2f}, {contact.cc_time[1]:.2f} between the two '
                 'states; the pose drawn there is interpolated.')
    return text


class PlanCheckView:
    def __init__(self, server, session, post: Callable, guarded: Callable):
        """Draws into the current GUI container."""
        gui = server.gui
        self._server = server
        self._session = session
        self._markers = []
        self._form_of = None       # the plan record the settings boxes are filled for
        self._result_of = None     # the check whose contacts are listed
        self.folder = gui.add_folder('Plan check', visible=False)
        with self.folder:
            self.type_dd = gui.add_dropdown('type', list(plan_check.CHECK_TYPES), initial_value='LVS_DISCRETE')
            self.margin_nr = gui.add_number('default_margin', 0.0, step=0.001,
                                            hint='m. Links closer than this are reported as contacts')
            self.segment_nr = gui.add_number('longest_valid_segment_length', 0.05, min=0.001, step=0.001,
                                             hint='LVS types: how finely a segment is divided')
            self.exit_dd = gui.add_dropdown('exit_condition', list(plan_check.EXIT_CONDITIONS),
                                            initial_value='FIRST', hint='FIRST stops at the first contact')
            self.settings_md = gui.add_markdown('')
            self.run_btn = gui.add_button('Run check', hint="Tesseract's checkTrajectory on this plan. It "
                                          'changes nothing, and settings changed here are not saved.')
            self.result_md = gui.add_markdown('')
            self.contact_dd = gui.add_dropdown('Contact', [NONE], visible=False)
            self.contact_md = gui.add_markdown('')

        self.run_btn.on_click(lambda _e: post(lambda: guarded(self.run)))

        @self.contact_dd.on_update
        def _(event):
            if event.client is not None:
                post(lambda: guarded(self.show_contact))

    def run(self) -> None:
        record = self._session.shown_plan
        if record is not None and record.view.check_base is None:
            self._session.retry_check_settings(record.number)
            return
        if record is None or self._form_of is not record:
            return
        settings = plan_check.CheckSettings(self.type_dd.value, float(self.segment_nr.value),
                                            float(self.margin_nr.value), self.exit_dd.value)
        self._session.run_check(record.number, settings)

    def refresh(self) -> None:
        record = self._session.shown_plan
        usable = record is not None and record.result.successful
        self.folder.visible = usable
        if not usable:
            self._form_of = None
            self._show_check(None, None)
            return
        view = record.view
        if view.check_base is None:
            self._session.load_check_settings(record.number)  # a 'check' event follows
        if view.check_base is not None and self._form_of is not record:
            self._form_of = record
            used = view.check.settings if view.check is not None else plan_check.settings_of(view.check_base)
            self.type_dd.value = used.check_type
            self.margin_nr.value = used.default_margin
            self.segment_nr.value = used.longest_valid_segment_length
            self.exit_dd.value = used.exit_condition
            pairs = plan_check.pair_margin_count(view.check_base)
            self.settings_md.content = (
                "Starts from the plan's contact check settings (program profile "
                f'**{record.sent.program_profile}**)' + (f', with its {pairs} pair margins' if pairs else '') + '.')
        elif view.check_base is None:
            self._form_of = None
            self.settings_md.content = view.check_error or "*Reading the plan's contact check settings…*"
        retry = view.check_base is None and bool(view.check_error)
        self.run_btn.disabled = (self._form_of is not record and not retry) or view.checking
        self.run_btn.label = 'Checking…' if view.checking else 'Run check'
        self._show_check(record, view.check)

    def refresh_notes(self) -> None:
        """The warnings about the scene follow it."""
        record = self._session.shown_plan
        if record is not None and record.view.check is not None:
            self._show_text(record, record.view.check)

    def _show_text(self, record, check) -> None:
        text = '' if record is None or check is None else result_text(
            check, record.view.scene, self._session.scene_stamp)
        if self.result_md.content != text:
            self.result_md.content = text

    def _show_check(self, record, check) -> None:
        self._show_text(record, check)
        if check is self._result_of:
            return
        self._result_of = check
        self._clear_contact()
        contacts = check.response.contacts if check is not None and check.response is not None else []
        options = [NONE] + [plan_check.contact_option(i, c) for i, c in enumerate(contacts, 1)]
        self.contact_dd.options = options
        self.contact_dd.value = NONE
        self.contact_dd.visible = bool(contacts)

    def show_contact(self) -> None:
        self._clear_contact()
        check = self._result_of
        if check is None or check.response is None or self.contact_dd.value == NONE:
            return
        contact = check.response.contacts[int(self.contact_dd.value.split('.', 1)[0]) - 1]
        self.contact_md.content = contact_text(contact)
        self._session.show_contact_pose(check.joint_names, plan_check.contact_pose(contact))
        points = np.array([[p.x, p.y, p.z] for p in contact.nearest_points], dtype=np.float32)
        for number, point in enumerate(points):
            self._markers.append(self._server.scene.add_icosphere(
                f'/plan_check/point_{number}', radius=0.012, color=POINT_COLOR, position=tuple(point)))
        self._markers.append(self._server.scene.add_line_segments(
            '/plan_check/line', points[None, :, :], POINT_COLOR, line_width=4.0))

    def _clear_contact(self) -> None:
        for marker in self._markers:
            marker.remove()
        self._markers = []
        self.contact_md.content = ''
        self._session.hide_contact_pose()
