"""Publish Plan: publish the shown plan on a topic as a trajectory_msgs/JointTrajectory. The topic,
why it is possible or not, the confirmation and what happened. A plain ROS publish: the receiver
decides what to do with it."""

import time
from typing import Callable, List, Sequence, Tuple

from revised_planning_client_py.planning_ui.plan_history import PlanRecord
from revised_planning_client_py.planning_ui.ros.trajectory_sender import full_name

NO_TOPIC = '— none —'
OUTCOMES = {'sent': ('Published', 'green'), 'unconfirmed': ('Delivery not confirmed', 'yellow'),
            'refused': ('Not published', 'red')}
ABOUT = ("""Publishes the shown plan **once** on the topic you choose. It does not move the robot itself:
the receiver decides what to do.

**Message type:** `trajectory_msgs/msg/JointTrajectory`

<small>It holds the joint names and one point per state: positions, velocities, accelerations and
`time_from_start`. `header.frame_id` is the working frame; the time stamp is zero. QoS: reliable,
volatile, depth 1, so a subscriber that starts later gets nothing.</small>""")


def topic_options(topics: Sequence[str], *keep: str) -> Tuple[str, ...]:
    """The entries of the topic list. ``keep``: chosen topics, listed also while nobody else has
    them: Viser would otherwise switch to another entry on its own."""
    missing = [name for name in dict.fromkeys(keep) if name and name != NO_TOPIC and name not in topics]
    return (NO_TOPIC, *missing, *topics)


def confirmation(record: PlanRecord, topic: str, subscribers: int, warnings: List[str]) -> str:
    """What is about to be sent, as markdown."""
    rows = [('Topic', f'`{topic}`'),
            ('Message', '`trajectory_msgs/JointTrajectory`'),
            ('Subscribers', str(subscribers)),
            ('Motion', f'{len(record.view.result.points)} states, {record.duration:.2f} s as planned'),
            ('Planned', f'{record.time} with {record.sent.pipeline}')]
    text = '| | |\n|---|---|\n' + '\n'.join(f'| {name} | {value} |' for name, value in rows)
    for warning in warnings:
        text += f'\n\n⚠ **{warning[:1].upper()}{warning[1:]}.**'
    return text + ('\n\n**The receiver decides what happens, and a robot may move at once.** It must check '
                   'the trajectory and where the robot is. Publishing cannot be undone from this page.')


class SendPanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable):
        """Draws into the current GUI container."""
        gui = server.gui
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        chosen = session.sender.requested or NO_TOPIC
        gui.add_markdown(ABOUT)
        self.topic_dd = gui.add_dropdown('Topic', topic_options(session.sender.topics, chosen),
                                         initial_value=chosen,
                                         hint='Where the plan is published. To search, press Ctrl+A in the box '
                                              'and type. JointTrajectory topics are listed first.')
        self.send_btn = gui.add_button('Publish Plan', color='blue', disabled=True,
                                       hint='Publishes the shown plan on the topic, after a confirmation')
        self.md = gui.add_markdown('')

        @self.send_btn.on_click
        def _(event):
            if event.client is not None:
                post(lambda: guarded(lambda: self.confirm(event.client)))

    def _choose(self) -> None:
        """Brings the list up to date and hands the chosen topic to the sender."""
        sender = self._session.sender
        value = self.topic_dd.value
        options = topic_options(sender.topics, value)
        if tuple(self.topic_dd.options) != options:
            self.topic_dd.options = options
        sender.set_topic('' if self.topic_dd.value == NO_TOPIC else self.topic_dd.value)

    def refresh(self) -> None:
        s = self._session
        self._choose()
        record, topic = s.shown_plan, s.sender.state
        blocker = s.send_blocker(record)
        if s.sending is not None:
            text = f'⏳ Publishing plan #{s.sending}…'
        elif blocker:
            text = f'Publish Plan is disabled: {blocker}.'
        else:
            count = topic.subscribers
            text = f'{count} subscriber{"s" if count != 1 else ""} on `{topic.topic}`.'
        if s.last_sent:
            text += f'\n\nLast published: {s.last_sent}.'
        if self.md.content != text:
            self.md.content = text
        label = f'Publish Plan #{record.number}' if record is not None else 'Publish Plan'
        if self.send_btn.label != label:
            self.send_btn.label = label
        if self.send_btn.disabled != bool(blocker):
            self.send_btn.disabled = bool(blocker)

    def confirm(self, client) -> None:
        """Ask the user who pressed Publish Plan; only their confirmation publishes."""
        s = self._session
        record = s.shown_plan
        self._choose()
        blocker = s.send_blocker(record)
        if blocker:
            self._notify('Not published', blocker, 'red')
            return
        # What the dialog shows is what is sent, whatever the page shows by then.
        number, topic = record.number, s.sender.state.topic
        with client.gui.add_modal(f'Publish plan #{number}?') as modal:
            client.gui.add_markdown(confirmation(record, topic, s.sender.state.subscribers,
                                                 s.send_warnings(record)))
            go = client.gui.add_button('Publish', color='blue')
            back = client.gui.add_button('Back', color='gray')
        pressed = []

        @go.on_click
        def _(_event):
            if not pressed:  # a double click sends once
                pressed.append(True)
                modal.close()
                self._post(lambda: self._guarded(lambda: s.send(number, topic)))

        back.on_click(lambda _event: modal.close())

    def finished(self) -> None:
        outcome, text = self._session.send_outcome
        title, color = OUTCOMES[outcome]
        self._notify(title, text, color)
        self.refresh()
