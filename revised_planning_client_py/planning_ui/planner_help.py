"""What each typed pipeline does with a Cartesian waypoint, and what the UI should say about it.

From the Tesseract 0.35 sources:
* TrajOpt (and IFOPT) seed every Cartesian waypoint with the start state; no IK is used, so the
  result is the optimum near the start.
* OMPL turns a Cartesian goal into all IK solutions of the solver (seed zero), keeps the
  collision-free ones, and adds their +-2 pi copies: any of them can be reached.
* Descartes samples the pose about the tool z axis (its profile can also change the IK solver) and
  picks the cheapest path through the candidates.
No pipeline here has a Simple-planner seeding step. Raster pipelines need nested programs, so the
typed interface cannot use them.
"""

from dataclasses import dataclass
from typing import Tuple

# How a pipeline turns a Cartesian waypoint into a joint pose.
SEED_FROM_START = 'seed_from_start'  # optimisation from the start state, no IK
ANY_IK_GOAL = 'any_ik_goal'          # every collision-free IK solution is a goal
SAMPLED_IK = 'sampled_ik'            # IK of sampled poses, cheapest path


@dataclass(frozen=True)
class PipelineInfo:
    name: str
    resolution: str            # one of the constants above
    contact_check: bool        # ends with the discrete contact check
    summary: str               # one line for the pipeline list
    cartesian_help: str        # what happens to an unpinned Cartesian waypoint
    tips: Tuple[str, ...]      # quirks worth knowing


_TRAJOPT_HELP = (
    'TrajOpt does not use IK: every Cartesian waypoint starts from the start pose and the optimiser '
    'moves it to the closest local solution. The joint pose it ends in is the one "near the start", '
    'which may not be any of the solutions listed, or may fail to converge from a poor start '
    '(e.g. a singular one). Pin a solution to choose the configuration.'
)
_OMPL_HELP = (
    'OMPL makes every collision-free IK solution of the solver (with its +-2 pi copies) a goal and '
    'stops at whichever its random search reaches first: run it twice and the configuration can '
    'differ. If no solution is collision-free, planning fails before it starts. Pin a solution to '
    'leave exactly one goal.'
)
_DESCARTES_HELP = (
    'Descartes samples the pose about the tool z axis (target_pose_sample_* in its profile; fixed by '
    'default) and solves IK for each sample, possibly with the IK solver of its profile. It picks the '
    'cheapest path through the candidates of all waypoints. The solutions listed are those of the '
    'exact pose with the selected solver.'
)

PIPELINES = {
    info.name: info
    for info in (
        PipelineInfo('TrajOptPipeline', SEED_FROM_START, True,
                     'TrajOpt optimisation, then contact check',
                     _TRAJOPT_HELP,
                     ('Smooth, deterministic; needs a good start.',
                      'Collision avoidance comes from the TrajOpt profile (cost or constraint, margins).',
                      'LINEAR moves: check the playback. The joint solution can change between two states, '
                      'and the tool then leaves the line.')),
        PipelineInfo('TrajOptIfoptPipeline', SEED_FROM_START, True,
                     'TrajOpt (IFOPT/OSQP formulation), then contact check',
                     _TRAJOPT_HELP,
                     ('Same seeding as TrajOptPipeline; its own profiles (TrajOptIfopt*).',)),
        PipelineInfo('OMPLPipeline', ANY_IK_GOAL, True,
                     'OMPL sampling planner, then contact check',
                     _OMPL_HELP,
                     ('Random: results vary between runs.',
                      'The path is not smoothed: expect detours.',
                      'LINEAR moves are interpolated, not planned by OMPL.')),
        PipelineInfo('FreespacePipeline', ANY_IK_GOAL, True,
                     'OMPL, then TrajOpt smoothing, then contact check',
                     _OMPL_HELP,
                     ('OMPL picks the configuration, TrajOpt only smooths the path.',)),
        PipelineInfo('FreespaceNPCPipeline', ANY_IK_GOAL, False,
                     'OMPL, then TrajOpt smoothing, no contact check afterwards',
                     _OMPL_HELP, ('No final contact check: check the preview yourself.',)),
        PipelineInfo('FreespaceIfoptPipeline', ANY_IK_GOAL, True,
                     'OMPL, then TrajOpt IFOPT smoothing, then contact check',
                     _OMPL_HELP,
                     ('OMPL picks the configuration, TrajOpt IFOPT only smooths the path.',)),
        PipelineInfo('CartesianPipeline', SAMPLED_IK, True,
                     'Descartes (float), then TrajOpt, then contact check',
                     _DESCARTES_HELP,
                     ('Best for LINEAR moves and tool paths.',)),
        PipelineInfo('CartesianNPCPipeline', SAMPLED_IK, False,
                     'Descartes (float), then TrajOpt, no contact check afterwards',
                     _DESCARTES_HELP, ('No final contact check: check the preview yourself.',)),
        PipelineInfo('DescartesFPipeline', SAMPLED_IK, True,
                     'Descartes (float), then contact check',
                     _DESCARTES_HELP, ()),
        PipelineInfo('DescartesDPipeline', SAMPLED_IK, True,
                     'Descartes (double), then contact check',
                     _DESCARTES_HELP, ('Reads the double Descartes profile, not the float one.',)),
        PipelineInfo('DescartesFNPCPipeline', SAMPLED_IK, False,
                     'Descartes (float), no contact check afterwards',
                     _DESCARTES_HELP, ('No final contact check: check the preview yourself.',)),
        PipelineInfo('DescartesDNPCPipeline', SAMPLED_IK, False,
                     'Descartes (double), no contact check afterwards',
                     _DESCARTES_HELP, ('No final contact check: check the preview yourself.',)),
    )
}

PIPELINE_NAMES = tuple(PIPELINES)

PINNED_HELP = 'Pinned: a joint target, so every pipeline must reach exactly this pose.'
GUESS_LABEL = 'Guess before planning: the planner may reach another solution.'


def pipeline(name: str) -> PipelineInfo:
    try:
        return PIPELINES[name]
    except KeyError:
        raise ValueError(f'unknown pipeline {name!r}; one of {", ".join(PIPELINE_NAMES)}') from None


def ik_seed_for(name: str, start, previous):
    """The IK seed that shows what the pipeline would consider (``start``/``previous``: joint lists).

    OMPL solves with a zero seed; for the others the IK list is a guess and the previous waypoint's
    pose (or the start) gives the most useful ordering.
    """
    if pipeline(name).resolution == ANY_IK_GOAL:
        return []  # zeros, as OMPL
    return list(previous if previous is not None else start)


def warnings_for(name: str, free_solutions: int, total_solutions: int):
    """Warnings for an unpinned Cartesian waypoint, given the IK result."""
    info = pipeline(name)
    out = []
    if total_solutions == 0:
        out.append('No IK solution: the pose is out of reach for this solver.')
    elif free_solutions == 0:
        if info.resolution == ANY_IK_GOAL:
            out.append('No collision-free IK solution: OMPL has no goal and will fail.')
        else:
            out.append('Every IK solution collides: the planner will most likely fail here.')
    if not info.contact_check:
        out.append('This pipeline has no final contact check.')
    return out
