"""The guide's pages about the pipelines. Background: tesseract-guide.md.

The steps and the profiles of each pipeline come from the table the Profiles tab uses.
"""

from dataclasses import dataclass

from revised_planning_client_py.planning_ui import planner_help
from revised_planning_client_py.planning_ui.profile_groups import MOVE, groups_for


@dataclass(frozen=True)
class Card:
    use_when: str
    linear: str
    repeatable: str
    watch_out: str


_RANDOM = 'No: OMPL samples at random.'
_SAME = 'Yes in a test: three runs of the same program gave the same trajectory.'
# "In a test": simple_ur_cell, two LINEAR moves of 0.3 and 0.2 m, Tesseract default profiles,
# three runs per pipeline.
_LINE_KEPT = ('MinLengthTask adds Cartesian waypoints on the straight line and {} holds the tool on it '
              'there. In a test the tool stayed within 3 mm of the line, between the waypoints too.')
_LINE_OMPL = ('Not recommended: OMPL does not keep the tool on the line between the added waypoints. In a test '
              'all runs with LINEAR moves failed (some with FREESPACE moves failed too).')

CARDS = {
    'TrajOptPipeline': Card(
        'The way is mostly clear and you want a smooth motion.',
        '⚠ **Check the playback.** The tool is on the line at the added waypoints, but TrajOpt can change '
        'to another joint solution between two of them. In a test the arm swung round and the tool was '
        '0.7 m off the line, and the contact check passed. CartesianPipeline kept to the line.', _SAME,
        'It only improves the first path from MinLengthTask. It cannot change which side of an obstacle '
        'that path passes; it then ends in OPT_PENALTY_ITERATION_LIMIT or fails the contact check.'),
    'OMPLPipeline': Card(
        'You want to see the OMPL path by itself.', _LINE_OMPL, _RANDOM,
        'No smoothing after it: expect detours.'),
    'FreespacePipeline': Card(
        'Obstacles are in the way. The general-purpose choice: OMPL finds a path, TrajOpt smooths it.',
        _LINE_OMPL, _RANDOM,
        'A profile name needs entries in both namespaces; a missing one gets Tesseract defaults.'),
    'CartesianPipeline': Card(
        'Tool paths: Descartes chooses the joint solutions along the whole program, TrajOpt refines them.',
        _LINE_KEPT.format('Descartes, then TrajOpt,'), _SAME,
        'Descartes does not search for a way around obstacles.'),
    'DescartesFPipeline': Card(
        'Choosing joint solutions with the least joint travel matters more than the motion in between.',
        _LINE_KEPT.format('Descartes'), _SAME,
        'No optimizer and no smoothing. Waypoint tolerances are not used; sample the pose with '
        'target_pose_sample_* instead.'),
}

CHOOSE = """| You want | Pipeline |
|---|---|
| A smooth motion, the way mostly clear | `TrajOptPipeline` |
| A way around obstacles | `FreespacePipeline` |
| The OMPL path by itself | `OMPLPipeline` |
| A tool path, `LINEAR` moves | `CartesianPipeline` |
| Joint solutions with the least travel | `DescartesFPipeline` |"""

STEPS = """In the order they run. If one fails, the plan fails.

- **MinLengthTask:** adds waypoints between yours until there are `min_length` (10). Straight in joint
  space for `FREESPACE`; for `LINEAR` the tool pose is also placed on the straight line. No collision
  check and no optimisation.
- **…MotionPlannerTask:** the planner (OMPL, TrajOpt, TrajOpt IFOPT or Descartes). `FreespacePipeline`
  and `CartesianPipeline` run two in turn.
- **DiscreteContactCheckTask:** checks the finished path and changes nothing. A contact fails the plan.
- **IterativeSplineParameterizationTask:** adds times, velocities and accelerations within the joint
  limits."""

VARIANTS = """- **`…IfoptPipeline`:** TrajOpt IFOPT in place of TrajOpt, with its own namespace and `trajopt_ifopt_*` profiles.
- **`DescartesD…`:** the double version of Descartes; it reads the `…_double` profiles, `F` the `…_float` ones.
- **`…NPC…`** (`FreespaceNPCPipeline`, `CartesianNPCPipeline`, `DescartesFNPCPipeline`,
  `DescartesDNPCPipeline`): no DiscreteContactCheckTask. Nothing checks the finished path.
- **Raster pipelines:** need nested programs, which this page cannot build."""


def card(name: str) -> str:
    """Markdown about one pipeline."""
    info, text, groups = planner_help.pipeline(name), CARDS[card_name(name)], groups_for(name)
    steps = list(dict.fromkeys(group.namespace for group in groups))
    reads = []
    for namespace in steps:
        types = [group for group in groups if group.namespace == namespace]
        parts = [f'`{g.profile_type}` ({"move" if g.scope == MOVE else "program"})' for g in types]
        reads.append(f'- **{namespace}:** {", ".join(parts)}')
    return '\n\n'.join([
        ' → '.join(f'**{step}**' if step.endswith('MotionPlannerTask') else step for step in steps),
        f'**Use it when:** {text.use_when}',
        f'**Cartesian waypoint:** {info.cartesian_help}',
        f'**LINEAR move:** {text.linear}',
        f'**Same result every run:** {text.repeatable}',
        f'**Watch out:** {text.watch_out}',
        '**Profiles it reads** (move: by the waypoint\'s profile name; program: by the program\'s)',
        '\n'.join(reads),
    ])


def card_name(pipeline: str) -> str:
    """The card that describes ``pipeline``: variants share the one of their base."""
    if pipeline in CARDS:
        return pipeline
    if pipeline.startswith('Descartes'):
        return 'DescartesFPipeline'
    return pipeline.replace('Ifopt', '').replace('NPC', '')


def selected_card(pipeline: str) -> str:
    base = card_name(pipeline)
    note = '' if base == pipeline else (f'*Text of {base}, and so are its test results; see Variants '
                                        'below.*\n\n')
    return note + card(pipeline)
