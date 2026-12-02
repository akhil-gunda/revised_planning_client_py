"""Show and change one profile entry through the server's own converters. No rclpy, no UI.

What the server uses is asked for (``resolve``), never derived here: in some profiles a nested block
that is set in part keeps the profile's other values, in others it replaces the whole block. The
rule of this editor is that only what the user changes changes: when a neighbour would change too,
its previous value is written out as well, and the user is told.
"""

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence

from revised_planning_client_py.planning_ui import profile_fields
from revised_planning_client_py.planning_ui.profile_fields import Path, format_value, leaves
from revised_planning_client_py.planning_ui.profile_set import ProfileSet, unshared

RESET = object()  # a change that goes back to the default

# resolve(profile_type, [settings, ...], done): done(effective plain settings in the same order, error)
Resolve = Callable[[str, Sequence[Dict[str, Any]], Callable], None]


@dataclass
class EntryView:
    """One entry: what is written, what the server will use, and what it uses without settings."""

    settings: Dict[str, Any]
    effective: Dict[str, Any]
    default: Dict[str, Any]
    exists: bool
    implicit: List[str] = field(default_factory=list)  # differ from the default although not written
    planner_defaults: Dict[str, Dict[str, Any]] = field(default_factory=dict)  # OMPL: by planner type


@dataclass
class ApplyReport:
    kept: List[str] = field(default_factory=list)    # written to stop the server changing them
    notes: List[str] = field(default_factory=list)   # changed anyway
    inactive: List[str] = field(default_factory=list)  # blocks that are switched off and were edited
    made_from: str = ''  # the edit went to a new profile name, copied from this one
    unused: bool = False  # ... which nothing took: another name was chosen meanwhile


def set_path(settings: Dict[str, Any], path: Path, value: Any) -> None:
    node = settings
    for key in path[:-1]:
        if not isinstance(node.get(key), dict):
            node[key] = {}
        node = node[key]
    node[path[-1]] = unshared(value)


def remove_path(settings: Dict[str, Any], path: Path) -> None:
    """Remove a value, and the blocks that become empty with it."""
    parents = [settings]
    for key in path[:-1]:
        child = parents[-1].get(key)
        if not isinstance(child, dict):
            return
        parents.append(child)
    parents[-1].pop(path[-1], None)
    for depth in range(len(path) - 1, 0, -1):
        if not parents[depth]:
            del parents[depth - 1][path[depth - 1]]


def written(settings: Dict[str, Any], message: type) -> Dict[Path, Any]:
    return leaves(settings, message)


def _planner_types() -> List[str]:
    solver = {f.name: f for f in profile_fields.describe(profile_fields.profile_class('ompl_real_vector_move'))}
    planners = {f.name: f for f in profile_fields.describe(solver['solver_config'].message)}['planners']
    return [f.name for f in profile_fields.describe(planners.message)]


class ProfileEditor:
    def __init__(self, resolve: Resolve):
        self._resolve = resolve

    def view(self, profiles: ProfileSet, namespace: str, name: str, profile_type: str,
             done: Callable[[Optional[EntryView], Optional[str]], None]) -> None:
        settings = profiles.entry(namespace, name, profile_type)
        exists = profiles.has_entry(namespace, name, profile_type)
        message = profile_fields.profile_class(profile_type)

        # What each OMPL planner type uses when nothing is set: asked for, like every default.
        types = _planner_types() if profile_type == 'ompl_real_vector_move' else []
        every = [{'solver_config': {'planners': [{kind: {}} for kind in types]}}] if types else []

        def reply(results, error):
            if error:
                done(None, error)
                return
            effective, default = results[:2]
            result = EntryView(settings, effective, default, exists)
            if every:
                for entry in (results[2].get('solver_config') or {}).get('planners') or []:
                    kind, parameters = next(iter(entry.items()))
                    result.planner_defaults[kind] = parameters or {}
            mine, defaults = written(settings, message), leaves(default, message)
            for path, value in leaves(effective, message).items():
                if path not in mine and path in defaults and defaults[path] != value:
                    result.implicit.append(f'{".".join(path)} is {format_value(value)}, '
                                           f'the default is {format_value(defaults[path])}')
            done(result, None)

        self._resolve(profile_type, [settings, {}] + every, reply)

    def apply(self, profiles: ProfileSet, namespace: str, name: str, profile_type: str,
              changes: Dict[Path, Any], done: Callable[[Optional[ApplyReport], Optional[str]], None]) -> None:
        """``changes``: path -> new value or ``RESET``. Nothing changes when the server rejects them."""
        before = profiles.entry(namespace, name, profile_type)
        candidate = unshared(before)
        for path, value in changes.items():
            if value is RESET:
                remove_path(candidate, path)
            else:
                set_path(candidate, path, value)
        message = profile_fields.profile_class(profile_type)

        def commit(settings, report):
            profiles.set_entry(namespace, name, profile_type, settings)
            done(report, None)

        def first(results, error):
            if error:
                done(None, error)
                return
            old, new, default = (leaves(r, message) for r in results)
            wanted = dict(old)
            for path, value in changes.items():
                if value is RESET:
                    if path in default:
                        wanted[path] = default[path]
                    else:
                        wanted.pop(path, None)
            asked = {path for path, value in changes.items() if value is not RESET}
            report = ApplyReport()
            report.inactive = self._switched_off(asked, {**wanted, **{p: new[p] for p in asked if p in new}})
            fixed = unshared(candidate)
            for path in sorted(set(wanted) | set(new)):
                if path in asked or new.get(path) == wanted.get(path):
                    continue
                if path in wanted:
                    set_path(fixed, path, wanted[path])
                    report.kept.append(f'{".".join(path)} = {format_value(wanted[path])}')
                else:
                    report.notes.append(f'{".".join(path)} is now {format_value(new[path])}')
            # Only what had to be written here is tidied away: what the profile already said stays,
            # also where it equals the default.
            tidy = self._without_default_blocks(fixed, changes, default, message) if report.kept else fixed
            if tidy != fixed:
                verify(tidy, fixed, wanted, asked, report)
            elif report.kept:
                verify(fixed, None, wanted, asked, report)
            else:
                commit(fixed, report)

        def verify(settings, fallback, wanted, asked, report):
            """The server must now give what is wanted; else try ``fallback``."""
            def reply(results, error):
                if error:
                    done(None, error)
                    return
                got = leaves(results[0], message)
                same = all(got.get(path) == value for path, value in wanted.items() if path not in asked)
                if not same and fallback is not None:
                    verify(fallback, None, wanted, asked, report)
                    return
                if fallback is not None:  # the tidy form does the same
                    mine = written(settings, message)
                    report.kept = [line for line in report.kept if tuple(line.split(' = ')[0].split('.')) in mine]
                commit(settings, report)

            self._resolve(profile_type, [settings], reply)

        self._resolve(profile_type, [before, candidate, {}], first)

    @staticmethod
    def _switched_off(asked, values) -> List[str]:
        """Blocks with ``enabled: false`` that hold a changed setting: it has no effect."""
        out = set()
        for path in asked:
            for depth in range(1, len(path)):
                if path[-1] != 'enabled' and values.get(path[:depth] + ('enabled',)) is False:
                    out.add('.'.join(path[:depth]))
        return sorted(out)

    @staticmethod
    def _without_default_blocks(settings, changes, default, message) -> Dict[str, Any]:
        """After a reset, drop a block that only says what the default says."""
        tidy = unshared(settings)
        for block in {path[0] for path, value in changes.items() if value is RESET and len(path) > 1}:
            inside = {p: v for p, v in written(tidy, message).items() if p[0] == block}
            if inside and all(default.get(path, RESET) == value for path, value in inside.items()):
                del tidy[block]
        return tidy
