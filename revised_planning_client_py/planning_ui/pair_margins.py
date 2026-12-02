"""``pair_margins`` as a table of link pairs. No ROS, no UI.

A pair is unordered: ``a – b`` and ``b – a`` are the same one. Several ``contact_manager_config``
blocks can be edited side by side: TrajOpt has one in the constraint and one in the cost config.
"""

from dataclasses import dataclass
from typing import Any, Collection, Dict, List, Optional, Sequence, Tuple

Path = Tuple[str, ...]


@dataclass(frozen=True)
class MarginConfig:
    """One ``contact_manager_config`` with ``pair_margins``."""

    prefix: Path             # its path in the profile
    extra: float = 0.0       # m the editor suggests on top of the first config's margin
    enabled: Path = ()       # the setting that switches the config off, if there is one

    @property
    def name(self) -> str:
        return self.prefix[0]


def _get(settings: Dict[str, Any], path: Path) -> Any:
    node: Any = settings
    for key in path:
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node


def _pairs(settings: Dict[str, Any], config: MarginConfig) -> List[Dict[str, Any]]:
    return [dict(pair) for pair in _get(settings, config.prefix + ('pair_margins',)) or []]


def _key(pair: Dict[str, Any]) -> frozenset:
    return frozenset((pair.get('first_link', ''), pair.get('second_link', '')))


def table(settings: Dict[str, Any], configs: Sequence[MarginConfig],
          moving: Collection[str]) -> List[Tuple[str, str, Dict[str, float]]]:
    """Every pair written in ``configs``, once: ``(first, second, {config name: margin})``, sorted.
    A link that does not move with the group is put first."""
    margins: Dict[frozenset, Dict[str, float]] = {}
    order: Dict[frozenset, Tuple[str, str]] = {}
    for config in configs:
        for pair in _pairs(settings, config):
            first, second = pair.get('first_link', ''), pair.get('second_link', '')
            if first in moving and second not in moving:
                first, second = second, first
            order.setdefault(_key(pair), (first, second))
            margins.setdefault(_key(pair), {})[config.name] = float(pair['margin'])
    return sorted((first, second, margins[key]) for key, (first, second) in order.items())


def margins_of(settings: Dict[str, Any], configs: Sequence[MarginConfig], first: str,
               seconds: Sequence[str]) -> Dict[str, Optional[float]]:
    """Per config, the margin that every pair of ``first`` with ``seconds`` has; None when one of
    them has none or they differ."""
    out: Dict[str, Optional[float]] = {}
    for config in configs:
        written = {_key(pair): float(pair['margin']) for pair in _pairs(settings, config)}
        values = {written.get(frozenset((first, second))) for second in seconds}
        out[config.name] = values.pop() if len(values) == 1 else None
    return out


def changes(settings: Dict[str, Any], effective: Dict[str, Any], configs: Sequence[MarginConfig],
            first: str, seconds: Sequence[str], margins: Dict[str, Optional[float]],
            reset: Any) -> Dict[Path, Any]:
    """Set or remove the pairs of ``first`` with each of ``seconds``.

    ``margins``: config name -> margin, or None to take the pairs out of it. A config that is not
    named stays as it is, and so does every other pair; a pair that is changed keeps its place.
    ``reset``: the value that unsets a setting. Returns {path: value}, empty when nothing differs.
    """
    wanted = {frozenset((first, second)): second for second in seconds}
    out: Dict[Path, Any] = {}
    for config in configs:
        if config.name not in margins:
            continue
        margin = margins[config.name]
        before = _pairs(settings, config)
        after, present = [], set()
        for pair in before:
            if _key(pair) not in wanted:
                after.append(pair)
            elif margin is not None and _key(pair) not in present:
                after.append({**pair, 'margin': margin})
                present.add(_key(pair))
        if margin is not None:
            after += [{'first_link': first, 'second_link': second, 'margin': margin}
                      for key, second in wanted.items() if key not in present]
        if after == before:
            continue
        pairs, kind = config.prefix + ('pair_margins',), config.prefix + ('pair_margin_override_type',)
        if after:
            out[pairs] = after
            # The server refuses pairs with the type NONE.
            if _get(effective, kind) in (None, 'NONE') or _get(settings, kind) in (None, 'NONE'):
                out[kind] = 'MODIFY'
        else:
            out[pairs] = reset
            out[kind] = reset
    return out


def margin_for(contact_manager_config: Optional[Dict[str, Any]], first: str, second: str) -> float:
    """The margin a config gives a pair: its own pair entry, else default_margin, else 0."""
    config = contact_manager_config or {}
    for pair in config.get('pair_margins') or []:
        if {pair.get('first_link'), pair.get('second_link')} == {first, second}:
            return float(pair['margin'])
    return float(config.get('default_margin') or 0.0)
