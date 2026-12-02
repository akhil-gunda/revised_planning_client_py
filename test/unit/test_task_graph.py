import pathlib

from revised_planning_client_py.planning_ui import task_graph

DATA = pathlib.Path(__file__).resolve().parents[1] / 'data'


def test_steps_run_in_edge_order_with_sub_pipelines_in_place():
    graph = task_graph.parse((DATA / 'ompl_contact_check_failed.dot').read_text())

    steps = [(s.depth, s.node.name, s.node.color) for s in graph.steps()]

    assert steps == [
        (0, 'ProcessInputTask', 'green'),
        (0, 'FormatInputTask', 'green'),
        (0, 'MotionPlanningTask', 'red'),
        (1, 'MinLengthTask', 'green'),
        (1, 'OMPLMotionPlannerTask', 'green'),
        (1, 'DiscreteContactCheckTask', 'red'),
        (1, 'ErrorTask', 'red'),
    ]
    contact = graph.steps()[-2].node
    assert contact.message == 'Contact(s) found: Step 11.1: [egp64_right_finger, table] @ -0.0013'


def test_compact_graph_keeps_nodes_edges_and_colours():
    graph = task_graph.parse((DATA / 'trajopt_ok.dot').read_text())

    compact = graph.compact_dot()

    assert compact.count(' -> ') == sum(len(c.edges) for c in graph.clusters) > 0
    assert task_graph.SHADES['green'] in compact and 'UUID' not in compact


def test_unreadable_text_gives_an_empty_graph():
    assert not task_graph.parse('not a graph')
    assert task_graph.parse('').steps() == []
