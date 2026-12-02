"""Every option of a profile type, laid out as the profiles YAML nests it, which options have no
effect at present, and where ``pair_margins`` are edited. No ROS, no UI."""

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

from revised_planning_client_py.planning_ui import profile_fields as fields
from revised_planning_client_py.planning_ui.pair_margins import MarginConfig

Path = Tuple[str, ...]
CARTESIAN = 'cartesian'
JOINT = 'joint'
SOFT_EXTRA = 0.02  # m: the editor suggests this much more for collision_cost_config than the constraint

# composite option -> the switch without which it does nothing
_COEFF_SWITCH = {'velocity_coeff': 'smooth_velocities', 'acceleration_coeff': 'smooth_accelerations',
                 'jerk_coeff': 'smooth_jerks', 'avoid_singularity_coeff': 'avoid_singularity'}


@dataclass(frozen=True)
class Row:
    path: Path
    field: fields.Field


@dataclass(frozen=True)
class Section:
    title: str  # the YAML key of a block of the profile; '' for options at its top level
    rows: Tuple[Row, ...]


def sections(profile_type: str) -> Tuple[Section, ...]:
    """All options in the order of the message: each block, and the runs of options between."""
    out: List[Section] = []
    flat: List[Row] = []
    for field in fields.describe(fields.profile_class(profile_type)):
        if field.kind != fields.BLOCK:
            flat.append(Row((field.name,), field))
            continue
        if flat:
            out.append(Section('', tuple(flat)))
            flat = []
        out.append(Section(field.name, tuple(_rows(field.message, (field.name,)))))
    if flat:
        out.append(Section('', tuple(flat)))
    return tuple(out)


def _rows(message: type, prefix: Path) -> List[Row]:
    """A block's own options first, then those of its sub-blocks, so that a sub-heading never
    seems to cover an option that is not under it."""
    described = fields.describe(message)
    out = [Row(prefix + (f.name,), f) for f in described if f.kind != fields.BLOCK]
    for field in described:
        if field.kind == fields.BLOCK:
            out += _rows(field.message, prefix + (field.name,))
    return out


def value_at(settings: Dict[str, Any], path: Path) -> Any:
    node: Any = settings
    for key in path:
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node


def _gates(profile_type: str, path: Path) -> List[Tuple[Path, bool]]:
    """``(setting, value)``: the option at ``path`` does something only while each holds."""
    out = [(path[:depth] + ('enabled',), True) for depth in range(1, len(path))
           if path[:depth] + ('enabled',) != path]
    leaf = path[-1]
    if leaf in ('lower_tolerance', 'upper_tolerance'):
        out.append((path[:-1] + ('use_tolerance_override',), True))
    if profile_type.endswith('_composite') and leaf in _COEFF_SWITCH:
        out.append(((_COEFF_SWITCH[leaf],), True))
    if profile_type == 'ompl_real_vector_move' and path == ('solver_config', 'max_solutions'):
        out.append((('solver_config', 'optimize'), True))
    if profile_type.startswith('descartes_default_move'):
        if leaf.startswith('target_pose_sample_'):
            out.append((('target_pose_fixed',), False))
        if path[0].startswith('vertex_'):
            out.append((('enable_collision',), True))
        if path[0].startswith('edge_'):
            out.append((('enable_edge_collision',), True))
    if profile_type == 'iterative_spline_composite' and leaf.startswith(('velocity_limits', 'acceleration_limits')):
        out.append((('override_limits',), True))
    return out


def inactive_reason(profile_type: str, path: Path, effective: Dict[str, Any]) -> str:
    """Why the option has no effect with these effective settings; '' when it has one."""
    for gate, needed in _gates(profile_type, path):
        value = value_at(effective, gate)
        if value is not None and value != needed:
            return f'No effect while {".".join(gate)} is {fields.format_value(value)}.'
    return ''


def combined_margins(profile_type: str) -> Tuple[MarginConfig, ...]:
    """The configs one pair table shows side by side; () when each has its own."""
    if profile_type not in ('trajopt_default_composite', 'trajopt_ifopt_default_composite'):
        return ()
    return tuple(
        MarginConfig((name, 'contact_manager_config'), extra, (name, 'enabled'))
        for name, extra in (('collision_constraint_config', 0.0), ('collision_cost_config', SOFT_EXTRA)))


def own_margins(profile_type: str, path: Path) -> Optional[MarginConfig]:
    """The config whose own pair table is at ``path``."""
    if path[-1] != 'pair_margins' or combined_margins(profile_type):
        return None
    return MarginConfig(path[:-1])
