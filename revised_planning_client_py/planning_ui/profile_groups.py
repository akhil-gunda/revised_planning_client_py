"""Which profile settings a pipeline reads, and under which name. No ROS.

From the Tesseract 0.35 sources (task_composer_plugins.yaml and the ``getProfile`` calls):

* A task looks settings up by (task, profile type, name). The name is the **move's** profile for
  per-waypoint settings and the **program's** profile for everything else.
* A name without an entry gets Tesseract's built-in defaults. It does not fall back to the
  ``DEFAULT`` entry of a profiles file; that entry applies to the name ``DEFAULT`` only.
* No typed pipeline runs the Simple planner as a step (MinLength uses its own settings of it), so
  the ``simple_*`` types are not listed.
"""

from dataclasses import dataclass
from typing import Tuple

MOVE = 'move'        # looked up by the profile of each move
PROGRAM = 'program'  # looked up by the profile of the program


@dataclass(frozen=True)
class Group:
    namespace: str     # the task that reads it
    profile_type: str  # the ProfilePoly field
    scope: str         # MOVE or PROGRAM


def _ompl() -> Tuple[Group, ...]:
    return (Group('OMPLMotionPlannerTask', 'ompl_real_vector_move', MOVE),)


def _trajopt() -> Tuple[Group, ...]:
    namespace = 'TrajOptMotionPlannerTask'
    return (
        Group(namespace, 'trajopt_default_move', MOVE),
        Group(namespace, 'trajopt_default_composite', PROGRAM),
        Group(namespace, 'trajopt_osqp_solver', PROGRAM),
    )


def _trajopt_ifopt() -> Tuple[Group, ...]:
    namespace = 'TrajOptIfoptMotionPlannerTask'
    return (
        Group(namespace, 'trajopt_ifopt_default_move', MOVE),
        Group(namespace, 'trajopt_ifopt_default_composite', PROGRAM),
        Group(namespace, 'trajopt_ifopt_osqp_solver', PROGRAM),
    )


def _descartes(precision: str) -> Tuple[Group, ...]:
    namespace = 'DescartesMotionPlannerTask'
    return (
        Group(namespace, f'descartes_default_move_{precision}', MOVE),
        Group(namespace, f'descartes_ladder_graph_solver_{precision}', PROGRAM),
    )


_MIN_LENGTH = Group('MinLengthTask', 'min_length', PROGRAM)
_CONTACT_CHECK = Group('DiscreteContactCheckTask', 'contact_check', PROGRAM)
_TIMING = (
    Group('IterativeSplineParameterizationTask', 'iterative_spline_composite', PROGRAM),
    Group('IterativeSplineParameterizationTask', 'iterative_spline_move', MOVE),
)

_PLANNERS = {
    'TrajOptPipeline': _trajopt(),
    'TrajOptIfoptPipeline': _trajopt_ifopt(),
    'OMPLPipeline': _ompl(),
    'FreespacePipeline': _ompl() + _trajopt(),
    'FreespaceNPCPipeline': _ompl() + _trajopt(),
    'FreespaceIfoptPipeline': _ompl() + _trajopt_ifopt(),
    'CartesianPipeline': _descartes('float') + _trajopt(),
    'CartesianNPCPipeline': _descartes('float') + _trajopt(),
    'DescartesFPipeline': _descartes('float'),
    'DescartesDPipeline': _descartes('double'),
    'DescartesFNPCPipeline': _descartes('float'),
    'DescartesDNPCPipeline': _descartes('double'),
}


def groups_for(pipeline: str) -> Tuple[Group, ...]:
    """The groups ``pipeline`` reads, in the order its tasks run."""
    if pipeline not in _PLANNERS:
        raise ValueError(f'unknown pipeline {pipeline!r}')
    check = () if pipeline.endswith('NPCPipeline') else (_CONTACT_CHECK,)
    return (_MIN_LENGTH,) + _PLANNERS[pipeline] + check + _TIMING
