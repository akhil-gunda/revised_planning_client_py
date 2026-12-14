"""The profile files of a session: loaded, edited, saved. Runs on the UI thread; no rclpy.

Edits stay with their file until it is saved or reverted, also while another file is selected.

Editing never changes ``DEFAULT`` or a profile the user knows by name. Unless the name was made
here (``CUSTOM_<n>``) and nothing else uses it, an edit goes to a new such name:

* **a waypoint's move profile:** a copy of the old name's move profiles, for that waypoint only;
* **the program profile:** a copy of every entry of the old name. The move profiles come too,
  because the program's start state is looked up by the program's name.

Either way the server must treat everything that was not edited as before. That needs care with
``iterative_spline_move``: an entry replaces both speed factors of the composite, and the server has
its own entry (factors 1) under ``DEFAULT``.
"""

from collections import deque
import os
import re
from typing import Any, Callable, Dict, List, Sequence

from revised_planning_client_py.planning_ui import paths, profile_fields
from revised_planning_client_py.planning_ui.profile_editor import ProfileEditor, RESET
from revised_planning_client_py.planning_ui.profile_groups import Group
from revised_planning_client_py.planning_ui.profile_set import ProfileSet
from revised_planning_client_py.planning_ui.program_file import check_module_name
from revised_planning_client_py.profiles import profile_dictionary

SAVE_FOLDER = 'profiles'
AUTO_PREFIX = 'CUSTOM_'
PLANNER_SUFFIX = 'MotionPlannerTask'
DEFAULT = 'DEFAULT'
SPLINE_TASK = 'IterativeSplineParameterizationTask'
SPLINE_MOVE = 'iterative_spline_move'
SPLINE_COMPOSITE = 'iterative_spline_composite'
SPEED_FACTORS = ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor')


def is_auto(name: str) -> bool:
    return re.fullmatch(AUTO_PREFIX + r'\d+', name) is not None


def speed_overrides(program, profiles: ProfileSet) -> tuple:
    """``((composite factors), [(who, profile name, factors, the server's own entry)])``: what runs
    with a larger speed factor than the program's ``iterative_spline_composite`` says, because an
    ``iterative_spline_move`` entry replaces it. Factors in the order of ``SPEED_FACTORS``. The
    start state is looked up by the program's profile name."""
    def factors(settings) -> tuple:
        return tuple(float(settings.get(factor, 1.0)) for factor in SPEED_FACTORS)

    limit = factors(profiles.entry(SPLINE_TASK, program.profile, SPLINE_COMPOSITE))
    users = [('start state', program.profile)]
    users += [(f'waypoint {number}', move.profile) for number, move in enumerate(program.moves, 1)]
    faster = []
    for who, name in users:
        written = profiles.has_entry(SPLINE_TASK, name, SPLINE_MOVE)
        if not written and name != DEFAULT:
            continue  # the composite applies
        own = factors(profiles.entry(SPLINE_TASK, name, SPLINE_MOVE))
        if any(value > most for value, most in zip(own, limit)):
            faster.append((who, name, own, not written))
    return limit, faster


def is_move_type(profile_type: str) -> bool:
    """Looked up by a move's profile name."""
    return '_move' in profile_type or profile_type.startswith('simple_')


class ProfileWorkspace:
    def __init__(self, program: Callable, resolve_message: Callable, post: Callable,
                 changed: Callable[[], None]):
        """``program()``: the session's program. ``resolve_message(dictionary, done)``: the
        server's effective profiles (done on any thread). ``changed()``: the settings changed."""
        self._program = program
        self._resolve_message = resolve_message
        self._post = post
        self._changed = changed
        self._sets: Dict[str, ProfileSet] = {}
        self.editor = ProfileEditor(self._resolve)
        self._queue: deque = deque()
        self._applying = False
        self._origins: Dict[str, str] = {}  # name made here -> the one it was copied from
        self._handed: List[tuple] = []      # (waypoint, saved name it was given, name it had)

    @property
    def busy(self) -> bool:
        """Edits are waiting for the server."""
        return self._applying or bool(self._queue)

    @property
    def file(self) -> str:
        return self._program().profiles_file

    def current(self) -> ProfileSet:
        """The set of the program's profiles file; raises when the file cannot be read."""
        key = self.file
        known = self._sets.get(key)
        if known is not None and (known.dirty or not known.stale()):
            return known
        loaded = ProfileSet.load(paths.resolve_package_path(key)) if key else ProfileSet()
        self._sets[key] = loaded
        return loaded

    def dirty_files(self) -> List[str]:
        return [name or '(no file)' for name, profiles in self._sets.items() if profiles.dirty]

    def names(self) -> List[str]:
        try:
            return self.current().names()
        except (OSError, ValueError):
            return ['DEFAULT']

    def moves_using(self, name: str) -> List[int]:
        return [i for i, move in enumerate(self._program().moves) if move.profile == name]

    def planners_with(self, name: str, move: bool) -> List[str]:
        """The planners that have a move (else a program) profile under ``name``."""
        try:
            entries = self.current().entries_of(name)
        except (OSError, ValueError):
            return []
        return sorted({task[:-len(PLANNER_SUFFIX)] for task, kind in entries
                       if task.endswith(PLANNER_SUFFIX) and is_move_type(kind) == move})

    def only_user(self, move) -> bool:
        """Nothing but ``move`` looks its profile name up."""
        program = self._program()
        users = [other for other in program.moves if other.profile == move.profile]
        return len(users) == 1 and users[0] is move and program.profile != move.profile

    # ------------------------------------------------------------------
    # Editing
    # ------------------------------------------------------------------

    def view(self, group: Group, name: str, done: Callable) -> None:
        self.editor.view(self.current(), group.namespace, name, group.profile_type, done)

    def edit(self, group: Group, move, changes: Callable[[Dict, ProfileSet], Dict], done: Callable) -> None:
        """Change settings for the waypoint ``move`` (None: of the program profile).

        Edits are applied one after the other. ``changes(settings, profiles)``: path -> value or
        ``RESET``, computed from the entry as it is when its turn comes.
        ``done(name, report, error)``; nothing changes on an error."""
        self._queue.append((group, move, changes, done))
        self._next()

    def when_idle(self, action: Callable[[], None]) -> None:
        """Run ``action`` after the edits made before it: choosing another profile name must not
        overtake an edit that is still being checked."""
        self._queue.append(action)
        self._next()

    def _next(self) -> None:
        while not self._applying and self._queue:
            item = self._queue.popleft()
            if callable(item):
                item()
            else:
                self._apply(*item)

    def _apply(self, group: Group, move, make: Callable, done: Callable) -> None:
        self._applying = True
        program = self._program()
        holder = program if move is None else move  # whose ``profile`` names what is edited
        name = fork = source = ''
        also: List[str] = []

        def finished(report, error):
            self._applying = False
            if error and fork:
                profiles.remove_name(fork)
            elif not error:
                if not profiles.entries_of(name):
                    # The program must find the name. An empty min_length changes nothing.
                    profiles.define('MinLengthTask', name, 'min_length')
                report.kept += also
                if fork:
                    self._origins[fork] = source
                    report.made_from = source
                    if holder.profile == source:
                        holder.profile = fork
                    else:
                        report.unused = True
                self._changed()
            done(name, report, error)
            self._next()

        try:
            profiles = self.current()
            name = source = holder.profile
            alone = is_auto(source) and (move is None or self.only_user(move))
            if not alone:
                name = fork = self._free_name(profiles)
                profiles.copy_types(source, fork, is_move_type if move is not None else lambda _kind: True)
                if source == DEFAULT and not profiles.has_entry(SPLINE_TASK, DEFAULT, SPLINE_MOVE):
                    profiles.set_entry(SPLINE_TASK, fork, SPLINE_MOVE, dict.fromkeys(SPEED_FACTORS, 1.0))
                    also.append(f'{SPLINE_MOVE} with both factors 1: the server has this entry under '
                                f'{DEFAULT}, so the speed stays as it was')
            changes = make(profiles.entry(group.namespace, name, group.profile_type), profiles)
            if not changes:
                if fork:
                    profiles.remove_name(fork)
                self._applying = False
                return
            if group.profile_type == SPLINE_MOVE and not profiles.has_entry(SPLINE_TASK, name, SPLINE_MOVE):
                changes, kept = self._keep_speed(profiles, changes)
                also += kept
            self.editor.apply(profiles, group.namespace, name, group.profile_type, changes, finished)
        except (OSError, ValueError) as error:
            finished(None, str(error))

    def _keep_speed(self, profiles: ProfileSet, changes: Dict) -> tuple:
        """A new move entry replaces both of the composite's factors: write the one not edited
        with the composite's value, where that is not the entry's own default of 1."""
        if all(value is RESET for value in changes.values()):
            return changes, []
        composite = profiles.entry(SPLINE_TASK, self._program().profile, SPLINE_COMPOSITE)
        out, kept = dict(changes), []
        for factor in SPEED_FACTORS:
            value = composite.get(factor)
            if (factor,) not in out and value is not None and value != 1.0:
                out[(factor,)] = value
                kept.append(f'{factor} = {value:g}, as in {SPLINE_COMPOSITE}: an entry replaces both factors, '
                            'and this waypoint no longer follows the composite')
        return out, kept

    def _free_name(self, profiles: ProfileSet) -> str:
        taken = set(profiles.names()) | {move.profile for move in self._program().moves}
        taken.add(self._program().profile)
        number = 1
        while f'{AUTO_PREFIX}{number}' in taken:
            number += 1
        return f'{AUTO_PREFIX}{number}'

    def save_profile(self, source: str, target: str, every_waypoint: bool) -> List[tuple]:
        """Give the profile made here the user's name; what used it follows.

        ``every_waypoint``: it is a waypoint's move profile, and every other waypoint gets it too.
        Returns ``(number, previous name)`` of the waypoints that had another profile."""
        if is_auto(target):
            raise ValueError(f'{AUTO_PREFIX}<number> names are given automatically: choose another name')
        profiles = self.current()
        profiles.rename_name(source, target)
        program = self._program()
        if program.profile == source:
            program.profile = target
        others = []
        for number, move in enumerate(program.moves, 1):
            if move.profile == source:
                move.profile = target
            elif every_waypoint:
                others.append((number, move.profile))
                self._handed.append((move, target, move.profile))
                move.profile = target
        if source in self._origins:  # for revert, while the new name is not saved
            self._origins[target] = self._origins.pop(source)
        self._changed()
        return others

    def revert(self) -> None:
        """Back to the file. What uses a name that is gone goes back to the one it had or came
        from."""
        profiles = self.current()
        profiles.revert()
        defined = set(profiles.names())
        for move, saved, previous in reversed(self._handed):
            if move.profile == saved and saved not in defined:
                move.profile = previous
        self._handed = []
        program = self._program()
        for holder in [program] + program.moves:
            while holder.profile not in defined and holder.profile in self._origins:
                holder.profile = self._origins[holder.profile]
        self._changed()

    def save(self, name: str) -> str:
        """Save as ``profiles/<name>_profile.yaml`` in the source directory and use that file.
        Returns the path as the program refers to it."""
        name = name[:-len('_profile')] if name.endswith('_profile') else name
        check_module_name(name)
        relative = f'{SAVE_FOLDER}/{name}_profile.yaml'
        profiles = self.current()
        old = self.file
        profiles.save(os.path.join(paths.source_dir(), relative))
        self._sets.pop(old, None)
        self._sets[relative] = profiles
        self._program().profiles_file = relative
        return relative

    # ------------------------------------------------------------------

    def _resolve(self, profile_type: str, settings: Sequence[Dict[str, Any]], done: Callable) -> None:
        try:
            message = profile_dictionary(
                {'editor': {f'entry{i}': {profile_type: one} for i, one in enumerate(settings)}})
        except (ValueError, TypeError, AssertionError, OverflowError) as error:
            done(None, str(error))
            return

        def reply(effective, error):
            def deliver():
                if error:
                    done(None, error.replace('editor/entry1: ', '').replace('editor/entry0: ', ''))
                    return
                done([profile_fields.to_plain(getattr(entry.profile, profile_type)[0])
                      for entry in effective.entries], None)
            self._post(deliver)

        self._resolve_message(message, reply)
