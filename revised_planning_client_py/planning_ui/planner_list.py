"""Editing OMPL's ``planners`` list. No ROS, no UI.

An entry is ``{planner type: parameters}``. Only the parameters a profile sets are written, so that
the others stay Tesseract's defaults.
"""

from typing import Any, Dict, List, Optional, Sequence, Tuple

Entry = Tuple[str, Dict[str, Any]]  # (planner type, the parameters that are set)


def entries(written: Optional[Sequence[Dict]], in_effect: Sequence[str]) -> List[Entry]:
    """The list to edit: the one written, else the types in effect with nothing set."""
    if not written:
        return [(kind, {}) for kind in in_effect]
    return [(kind, dict(parameters or {})) for kind, parameters in (next(iter(e.items())) for e in written)]


def with_types(old: Sequence[Entry], chosen: Sequence[Optional[str]]) -> List[Dict]:
    """``chosen``: the type per place, None for none; places after ``old`` are new. A planner keeps
    its parameters while the type in its place stays."""
    return [{kind: dict(old[place][1]) if place < len(old) and old[place][0] == kind else {}}
            for place, kind in enumerate(chosen) if kind is not None]


def with_parameter(old: Sequence[Entry], place: int, kind: str, name: str, value: Any) -> Optional[List[Dict]]:
    """The list with one parameter set, or unset when ``value`` is None. None: nothing to change,
    also when the planner in ``place`` is no longer a ``kind``."""
    if place >= len(old) or old[place][0] != kind or old[place][1].get(name) == value:
        return None
    parameters = dict(old[place][1])
    if value is None:
        del parameters[name]
    else:
        parameters[name] = value
    return [{k: parameters if number == place else dict(p)} for number, (k, p) in enumerate(old)]
