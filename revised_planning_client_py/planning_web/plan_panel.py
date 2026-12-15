"""Planning and its feedback and playing the shown plan (both in the floating box), choosing one of
the plans of this session, its tool path (and that of a plan compared with it) and what it was
(the Results panel), executing and publishing it (their floating bars) and its analysis (the
Plan Result Analysis panel)."""

import math
import time
from typing import Callable, List, Optional

import numpy as np

from revised_planning_client_py.planning_ui.plan_history import PlanRecord
from revised_planning_client_py.planning_ui.ros.geometry import compose
from revised_planning_client_py.planning_web.execute_panel import ExecutePanel
from revised_planning_client_py.planning_web.joint_plots import JointPlots
from revised_planning_client_py.planning_web.plan_info import MARKS, PlanInfo
from revised_planning_client_py.planning_web.plan_check_view import PlanCheckView
from revised_planning_client_py.planning_web.playback import Playback
from revised_planning_client_py.planning_web.send_panel import SendPanel
from revised_planning_client_py.planning_web.task_graph_view import TaskGraphView

PLAY_PERIOD = 0.05    # s between drawn poses when playing
PLAY_TIMEOUT = 1.0    # s after which a pose that was not drawn is given up
PROGRESS_PERIOD = 0.5  # s between updates of the elapsed time
EXECUTE_PERIOD = 0.3  # s between looks at whether plans can be executed
START_TOLERANCE = math.radians(0.5)  # farther from a plan's start than this is worth a warning
SPEEDS = {'0.1×': 0.1, '0.25×': 0.25, '0.5×': 0.5, '1× (planned time)': 1.0, '2×': 2.0}
PATH_COLOR = (60, 130, 255)           # blue as the plan's ghost
COMPARED_PATH_COLOR = (255, 140, 0)   # orange
OLDER, NEWER = '‹ Older', 'Newer ›'
NONE_SHOWN = '— none shown —'


def plan_option(record: PlanRecord, executable: bool = False) -> str:
    """One line of the plan list."""
    text = f'#{record.number} {MARKS.get(record.outcome, "?")} {record.time} · ' \
           f'{record.sent.pipeline.replace("Pipeline", "")}'
    text += f' · {record.duration:.1f} s' if record.result.successful else ''
    return text + (' · can execute' if executable else '')


def neighbour(numbers: int, shown: Optional[int], newer: bool) -> int:
    """The plan one step from the shown one (1 ... numbers); with none shown, the latest."""
    if shown is None:
        return numbers
    return min(numbers, shown + 1) if newer else max(1, shown - 1)


class PlanPanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable,
                 frame_pose: Callable, blocked: Callable[[], str], results, analysis, execution, publishing,
                 show_execution: Callable[[], None]):
        """Plan and the playback go into the current GUI container, the plans into ``results``,
        Execute into ``execution``, publishing into ``publishing``, and the checks, plots and task
        graph into ``analysis``. ``blocked()``: why planning may not start, or ''.
        ``show_execution()``: open what ``execution`` is in."""
        self._server = server
        self._gui = server.gui
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._frame_pose = frame_pose
        self._blocked = blocked
        self._progress_notes: List[object] = []
        self._shown_planning = ''
        self._last_progress = 0.0
        self.playback: Optional[Playback] = None
        self._played_result = None
        self._paths: List[object] = []
        self._paths_of = ()
        self._last_play = 0.0
        self._drawing_since: Optional[float] = None
        self._executable: frozenset = frozenset()
        self._last_execute = 0.0
        self._build(results, analysis, execution, publishing, show_execution)

    def _build(self, results, analysis, execution, publishing, show_execution) -> None:
        gui = self._gui
        self.plan_btn = gui.add_button('Plan', color='green', hint='Plans only: nothing is executed')
        self.cancel_btn = gui.add_button('Cancel planning', color='red', visible=False)
        # Shown once there is a motion to play.
        self.play_btn = gui.add_button('▶ Play', disabled=True, visible=False)
        self.state_slider = gui.add_slider('Trajectory state', 0, 1, 1, 0, disabled=True, visible=False)
        self.time_md = gui.add_markdown('')
        self.options_folder = gui.add_folder('Playback options', visible=False, expand_by_default=False)
        with self.options_folder:
            self.speed_dd = gui.add_dropdown('Play speed', list(SPEEDS), initial_value='1× (planned time)')
            self.loop_cb = gui.add_checkbox('Loop', False)
            self.path_cb = gui.add_checkbox('Tool path', True,
                                            hint='The tool positions of the states, joined by straight lines')
        with execution:
            self.executor_md = gui.add_markdown('')
            self.execute = ExecutePanel(self._server, self._session, self._post, self._guarded, self._notify,
                                        show_execution)
        with publishing:
            self.send = SendPanel(self._server, self._session, self._post, self._guarded, self._notify)
        with results:
            self.plan_md = gui.add_markdown('Nothing planned yet.')
            self.choose_dd = gui.add_dropdown('Plan', [NONE_SHOWN], visible=False,
                                              hint='Every plan of this session, newest first')
            self.step_bg = gui.add_button_group('Step', (OLDER, NEWER), visible=False)
            self.info = PlanInfo(self._server, self._session, self._post, self._guarded, self._draw_paths)
        with analysis:
            self.empty_analysis_md = gui.add_markdown('Plan first. The checks, plots and task graph of the\n'
                                                      'shown plan appear here.')
            self.checks = PlanCheckView(self._server, self._session, self._post, self._guarded)
            self.plots = JointPlots(self._server, self._session, self._post, self._guarded)
            self.graph_view = TaskGraphView(self._server, self._session, self._post, self._guarded)

        @self.choose_dd.on_update
        def _(event):
            if event.client is not None and self.choose_dd.value != NONE_SHOWN:
                number = int(self.choose_dd.value.split()[0][1:])
                self._post(lambda: self._guarded(lambda: self.show(number)))

        @self.step_bg.on_click
        def _(event):
            newer = event.target.value == NEWER
            self._post(lambda: self._guarded(lambda: self.step(newer)))

        self.plan_btn.on_click(lambda _e: self._post(lambda: self._guarded(self.plan)))
        self.cancel_btn.on_click(lambda _e: self._post(lambda: self._guarded(self.cancel)))
        self.play_btn.on_click(lambda _e: self._post(lambda: self._guarded(self.toggle_play)))

        @self.state_slider.on_update
        def _(event):
            if event.client is not None:
                value = int(self.state_slider.value)
                self._post(lambda: self._guarded(lambda: self._scrub(value)))

        self.path_cb.on_update(lambda _e: self._post(lambda: self._guarded(self._draw_paths)))

    # ------------------------------------------------------------------
    # Planning
    # ------------------------------------------------------------------

    def plan(self) -> None:
        s = self._session
        if s.planning:
            return
        reason = self._blocked()
        if reason:
            self._notify('Not planned', reason, 'yellow')
            return
        self.pause()
        s.plan()
        if not s.planning:  # refused before anything was sent
            self._notify('Not planned', s.status, 'red')

    def cancel(self) -> None:
        self._session.cancel_plan()
        if self._session.planning != 'cancelling':
            self._notify('Not cancelled', self._session.status, 'yellow')

    def refresh_planning(self) -> None:
        """Planning started, progressed or ended."""
        s = self._session
        self.plan_btn.disabled = bool(s.planning)
        self.plan_btn.label = 'Planning…' if s.planning else 'Plan'
        self.cancel_btn.visible = bool(s.planning)
        self.cancel_btn.disabled = s.planning != 'planning'
        if s.planning:
            if s.planning != self._shown_planning:  # started, or cancel requested
                self._shown_planning = s.planning
                self._clear_progress_notes()
                title, body = (('Planning…', s.program.pipeline) if s.planning == 'planning' else
                               ('Cancelling…', 'The server finishes its current run, then drops the result.'))
                self._progress_notes = [client.add_notification(title, body, loading=True,
                                                                with_close_button=False)
                                        for client in self._server.get_clients().values()]
            self._show_progress()
            return
        self._shown_planning = ''
        self._clear_progress_notes()
        outcome, text = s.plan_outcome
        title, color = {'planned': ('Planned', 'green'), 'failed': ('Planning failed', 'red'),
                        'cancelled': ('Planning cancelled', 'yellow'),
                        'stale': ('Planned an earlier version', 'yellow')}[outcome]
        self._notify(title, text, color)
        self.refresh()

    def _show_progress(self) -> None:
        s = self._session
        elapsed = time.monotonic() - s.planning_since
        if s.planning == 'cancelling':
            text = ('**Cancel requested.** The server cannot stop a planning run: it finishes, '
                    'then drops the result.')
        else:
            stage = s.planning_stage.partition(': ')[2]  # the server's current stage
            text = f'**Planning** with {s.program.pipeline}' + (f', server stage: {stage}' if stage else '')
        self.plan_md.content = f'⏳ {text} ({elapsed:.0f} s)'

    def _clear_progress_notes(self) -> None:
        for note in self._progress_notes:
            note.remove()
        self._progress_notes = []

    # ------------------------------------------------------------------
    # What is shown
    # ------------------------------------------------------------------

    def refresh(self) -> None:
        record = self._session.shown_plan
        if not self._session.planning:
            self.plan_md.content = self._summary(record)
        self._refresh_choice()
        self._refresh_playback(record)
        if self.playback is None:
            self.time_md.content = self._why_nothing_to_play(record)
        self.info.refresh()
        self.execute.refresh()
        self.send.refresh()
        self.checks.refresh()
        self.plots.refresh()
        self.graph_view.refresh()
        self.empty_analysis_md.visible = not any(
            view.folder.visible for view in (self.checks, self.plots, self.graph_view))
        self._draw_paths()

    def _summary(self, record: Optional[PlanRecord]) -> str:
        records = self._session.history.records
        if record is None:
            if records:
                return 'The program changed: no plan is shown. Choose one below or plan again.'
            return 'Nothing planned yet.'
        text = f'**Showing plan #{record.number}** {MARKS.get(record.outcome, "?")} {record.result.message}'
        if not record.current:
            text += '\n\n⚠ The program or its settings changed since this plan.'
        stamp = self._session.scene_stamp
        if record.view.scene is not None and stamp is not None and record.view.scene != stamp:
            text += '\n\n⚠ The scene or the planning server changed since this plan.'
        distance = self._session.distance_from_start(record)
        if distance is not None and distance > START_TOLERANCE:
            text += (f'\n\n⚠ The arm is not where this plan starts: a joint is '
                     f'{math.degrees(distance):.0f}° away.')
        latest = records[-1]
        if latest is not record:
            text += f'\n\nThe latest is #{latest.number} {MARKS.get(latest.outcome, "?")}.'
        return text

    @staticmethod
    def _why_nothing_to_play(record: Optional[PlanRecord]) -> str:
        if record is None:
            return ''
        if record.result.successful:
            return '*Preparing the preview…*'
        return ('*Nothing to play: this plan produced no motion. The guide has a section "When planning '
                'fails".*')

    def _refresh_choice(self) -> None:
        history = self._session.history
        shown = self._session.shown_plan
        self._executable = self._can_execute()
        options = [plan_option(r, r.number in self._executable) for r in reversed(history.records)]
        value = plan_option(shown, shown.number in self._executable) if shown is not None else NONE_SHOWN
        if shown is None:
            options = [NONE_SHOWN] + options
        if tuple(self.choose_dd.options) != tuple(options):
            self.choose_dd.options = options
        self.choose_dd.value = value
        self.choose_dd.visible = bool(history.records)
        self.step_bg.visible = len(history.records) > 1
        held = history.last_published()
        self.executor_md.content = '' if held is None else (
            f'The executor\'s `~/execute` service would run **#{held.number}** (the last one it was given), '
            'whichever you preview. **Execute** runs the shown plan.')

    def _can_execute(self) -> frozenset:
        """The numbers of the plans that could be executed now."""
        return frozenset(r.number for r in self._session.history.records
                         if not self._session.execution_blocker(r))

    def refresh_execution(self) -> None:
        self.execute.refresh()
        self.send.refresh()
        self.checks.refresh_notes()
        # Not while planning: the button is then the planning's.
        if not self._session.planning:
            self.plan_btn.disabled = self._session.robot_moving()
        if self._can_execute() != self._executable:
            self._refresh_choice()

    def show(self, number: int) -> None:
        self.pause()
        self._session.show_record(number)

    def step(self, newer: bool) -> None:
        records = self._session.history.records
        if records:
            shown = self._session.shown_plan
            self.show(neighbour(len(records), shown.number if shown else None, newer))

    # --- tool paths -------------------------------------------------------

    def _draw_paths(self) -> None:
        """The tool path of the shown plan, and of the plan compared with it when asked for."""
        wanted = []
        record = self._session.shown_plan
        if record is not None and record.playable and self.path_cb.value:
            wanted.append((record, PATH_COLOR))
        other = self.info.compared()
        if other is not None and other.playable and self.info.compare_path_cb.value:
            wanted.append((other, COMPARED_PATH_COLOR))
        key = tuple((r.number, color, sum(p is not None for p in r.view.tcp)) for r, color in wanted)
        if key == self._paths_of:
            return
        for line in self._paths:
            line.remove()
        self._paths = []
        self._paths_of = ()
        for number, (plan, color) in enumerate(wanted):
            base = self._frame_pose(plan.sent.working_frame)
            if base is None:
                return  # no scene yet: drawn at the next refresh
            points = np.array([compose(base, pose).position for pose in plan.view.tcp if pose is not None],
                              dtype=np.float32)
            if len(points) > 1:
                segments = np.stack([points[:-1], points[1:]], axis=1)
                self._paths.append(self._server.scene.add_line_segments(
                    f'/plan_path_{number}', segments, color, line_width=3.0))
        self._paths_of = key

    # --- playback ---------------------------------------------------------

    def _refresh_playback(self, record: Optional[PlanRecord]) -> None:
        if record is None or not record.playable:
            self._set_playback(None)
        elif record.result is not self._played_result:
            self._set_playback(Playback(record.result.times, record.view.points))
            self._played_result = record.result

    def tick(self, now: float) -> None:
        if now - self._last_execute > EXECUTE_PERIOD:
            self._last_execute = now
            self.refresh_execution()
        if self._session.planning and now - self._last_progress > PROGRESS_PERIOD:
            self._last_progress = now
            self._show_progress()
        playback = self.playback
        if playback is None or not playback.playing or now - self._last_play < PLAY_PERIOD:
            return
        if self._drawing_since is not None and now - self._drawing_since < PLAY_TIMEOUT:
            return  # one pose at a time; the time passed is made up in the next step
        playback.advance(now - self._last_play, SPEEDS[self.speed_dd.value], self.loop_cb.value)
        self._last_play = now
        self._draw_playback()
        self._refresh_play_controls()

    def _draw_playback(self) -> None:
        self._drawing_since = time.monotonic()

        def drawn():
            self._drawing_since = None
        self._session.show_planned_joints(self.playback.positions(), drawn)

    def _set_playback(self, playback: Optional[Playback]) -> None:
        if playback is None and self.playback is None:
            return
        self.playback = playback
        self._drawing_since = None
        if playback is None:
            self._played_result = None
        else:
            self.state_slider.max = len(playback.points) - 1
            self.state_slider.value = 0
        self.play_btn.disabled = self.state_slider.disabled = playback is None
        self.play_btn.visible = self.state_slider.visible = playback is not None
        self.options_folder.visible = playback is not None
        self._refresh_play_controls()

    def _refresh_play_controls(self) -> None:
        playback = self.playback
        label = '⏸ Pause' if playback is not None and playback.playing else '▶ Play'
        if self.play_btn.label != label:
            self.play_btn.label = label
        if playback is None:
            self.time_md.content = ''
            return
        if self.state_slider.value != playback.state:
            self.state_slider.value = playback.state
        self.time_md.content = (f't = {playback.time:.2f} of {playback.end:.2f} s of planned time · '
                                f'state {playback.state} of {len(playback.points) - 1}')

    def toggle_play(self) -> None:
        if self.playback is None:
            return
        if self.playback.playing:
            self.playback.pause()
        else:
            self.playback.play()
            self._last_play = time.monotonic()
        self._refresh_play_controls()

    def pause(self) -> None:
        if self.playback is not None and self.playback.playing:
            self.playback.pause()
            self._refresh_play_controls()

    def _scrub(self, index: int) -> None:
        if self.playback is None:
            return
        self.playback.pause()
        self.playback.seek_state(index)
        self._draw_playback()
        self._refresh_play_controls()
