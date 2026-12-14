"""The Task Composer graph of the shown plan: the steps that ran as a table, and the whole graph."""

from typing import Callable

from revised_planning_client_py.planning_ui import task_graph

MARKS = {'green': '✔', 'red': '✘'}


def steps_table(graph: task_graph.TaskGraph) -> str:
    """Markdown: the steps that ran, in order; steps of a sub-pipeline are indented."""
    rows = ['| Step | Time (s) | Status message |', '|---|---|---|']
    for step in graph.steps():
        node = step.node
        indent = '· ' * step.depth
        seconds = '' if node.seconds is None else f'{node.seconds:.3f}'
        rows.append(f'| {indent}{MARKS.get(node.color, node.color)} {node.name} | {seconds} | '
                    f'{node.message.replace("|", "/")} |')
    return '\n'.join(rows)


class TaskGraphView:
    def __init__(self, server, session, post: Callable, guarded: Callable):
        """Draws into the current GUI container."""
        gui = server.gui
        self._session = session
        self._shown = None   # the plan result in the table
        self._graph = task_graph.TaskGraph()
        self.folder = gui.add_folder('Task graph', visible=False)
        with self.folder:
            self.open_btn = gui.add_button('Open task graph',
                                           hint='Every step of the pipeline and the edges between them')
            self.steps_md = gui.add_markdown('')

        @self.open_btn.on_click
        def _(event):
            if event.client is not None:
                post(lambda: guarded(lambda: self.open(event.client)))

    def refresh(self) -> None:
        record = self._session.shown_plan
        result = record.result if record is not None else None
        if result is self._shown:
            return
        self._shown = result
        self._graph = task_graph.parse(result.dotgraph if result is not None else '')
        self.folder.visible = bool(self._graph)
        self.steps_md.content = steps_table(self._graph) if self._graph else ''

    def open(self, client) -> None:
        record = self._session.shown_plan
        if record is None or not self._graph:
            return
        try:
            # The marker class widens this dialog (style.py); the drawing is scaled down to fit.
            svg = task_graph.render_svg(self._graph.compact_dot()).replace(
                '<svg ', '<svg style="max-width:100%;max-height:75vh;height:auto" ', 1)
            content = f'<div class="wide-dialog" style="background:white;text-align:center">{svg}</div>'
        except RuntimeError as error:
            content = str(error)
        with client.gui.add_modal(f'Task graph of plan #{record.number}') as modal:
            client.gui.add_html(content)
            close = client.gui.add_button('Close')
            close.on_click(lambda _event: modal.close())
