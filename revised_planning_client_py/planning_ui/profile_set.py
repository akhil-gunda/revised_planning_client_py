"""The profiles a program is planned with, as editable plain settings. No ROS.

Shape as in the profiles YAML: ``{task: {name: {profile type: settings}}}``. Edits live here until
they are saved; planning sends what is here.
"""

import os
from typing import Any, Dict, List, Optional

import yaml

from revised_planning_client_py.planning_ui.program_file import UI_MARKER, may_overwrite

Spec = Dict[str, Dict[str, Dict[str, Any]]]
_ABSENT = object()


def unshared(value: Any) -> Any:
    """A copy without shared parts. A YAML anchor makes two entries the *same* object; editing one
    would silently edit the other (``copy.deepcopy`` keeps that sharing)."""
    if isinstance(value, dict):
        return {key: unshared(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [unshared(item) for item in value]
    return value


class ProfileSet:
    def __init__(self, spec: Optional[Spec] = None, path: str = ''):
        self.path = path
        self.spec: Spec = unshared(spec or {})
        self._original: Spec = unshared(self.spec)
        self.modified_on_disk = os.path.getmtime(path) if path and os.path.exists(path) else 0.0

    @classmethod
    def load(cls, path: str) -> 'ProfileSet':
        with open(path, encoding='utf-8') as source:
            data = yaml.safe_load(source) or {}
        if not isinstance(data.get('profiles'), dict):
            raise ValueError(f"{path}: expected a top-level 'profiles' mapping")
        return cls(data['profiles'], path)

    @property
    def dirty(self) -> bool:
        return self.spec != self._original

    def stale(self) -> bool:
        """The file changed on disk since it was read."""
        return bool(self.path) and os.path.exists(self.path) and os.path.getmtime(self.path) != self.modified_on_disk

    def names(self) -> List[str]:
        names = {'DEFAULT'}
        for entries in self.spec.values():
            names.update(entries or {})
        return sorted(names, key=lambda n: (n != 'DEFAULT', n))

    def has_entry(self, namespace: str, name: str, profile_type: str) -> bool:
        return profile_type in ((self.spec.get(namespace) or {}).get(name) or {})

    def entry(self, namespace: str, name: str, profile_type: str) -> Dict[str, Any]:
        """A copy of the settings; {} for an empty or a missing entry (see ``has_entry``)."""
        if not self.has_entry(namespace, name, profile_type):
            return {}
        return unshared(self.spec[namespace][name][profile_type] or {})

    def set_entry(self, namespace: str, name: str, profile_type: str, settings: Dict[str, Any]) -> None:
        """Replace the settings of one entry. An entry that did not exist in the file and has no
        settings is removed again."""
        in_file = profile_type in ((self._original.get(namespace) or {}).get(name) or {})
        if not settings and not in_file:
            self._remove(namespace, name, profile_type)
            return
        names = self.spec.setdefault(namespace, {})
        if names.get(name) is None:
            names[name] = {}
        if not settings and in_file:
            original = self._original[namespace][name][profile_type]
            names[name][profile_type] = None if original is None else {}
            return
        names[name][profile_type] = unshared(settings)

    def _remove(self, namespace: str, name: str, profile_type: str) -> None:
        names = self.spec.get(namespace) or {}
        types = names.get(name) or {}
        types.pop(profile_type, None)
        if name in names and not names[name]:
            del names[name]
        if namespace in self.spec and not self.spec[namespace]:
            del self.spec[namespace]

    def entries_of(self, name: str) -> List[tuple]:
        """``(task, profile type)`` of every entry under ``name``."""
        return [(task, kind) for task, names in self.spec.items() for kind in ((names or {}).get(name) or {})]

    def copy_types(self, source: str, target: str, wanted) -> None:
        """Copy the entries of ``source`` whose profile type ``wanted`` accepts to ``target``."""
        for task, kind in self.entries_of(source):
            if wanted(kind):
                names = self.spec[task]
                if names.get(target) is None:
                    names[target] = {}
                names[target][kind] = unshared(names[source][kind])

    def define(self, task: str, name: str, profile_type: str) -> None:
        """An entry without settings, so that the program may name ``name``."""
        names = self.spec.setdefault(task, {})
        if names.get(name) is None:
            names[name] = {}
        names[name].setdefault(profile_type, {})

    def remove_name(self, name: str) -> None:
        for task, kind in self.entries_of(name):
            self._remove(task, name, kind)

    def rename_name(self, source: str, target: str) -> None:
        self.check_new_name(target)
        for names in self.spec.values():
            if names and source in names:
                names[target] = names.pop(source)

    def check_new_name(self, name: str) -> None:
        if not name or name != name.strip() or ' ' in name:
            raise ValueError('a profile name needs at least one character and no spaces')
        if name in self.names():
            raise ValueError(f'the profile name {name!r} is taken')

    def revert(self) -> None:
        self.spec = unshared(self._original)

    def message_spec(self) -> Spec:
        """What to send: tasks without entries left out."""
        return {task: entries for task, entries in unshared(self.spec).items() if entries}

    def save(self, path: str) -> None:
        if not may_overwrite(path):
            raise PermissionError(f'{path} was not written by the planning UI; save under another name')
        text = (f'{UI_MARKER}\n'
                '# Shape: task -> profile name -> profile type -> settings. Left out = Tesseract default.\n'
                + dump({'profiles': self.message_spec()}))
        temporary = path + '.tmp'
        with open(temporary, 'w', encoding='utf-8') as out:
            out.write(text)
        os.replace(temporary, path)
        self.path = path
        self._original = unshared(self.spec)
        self.modified_on_disk = os.path.getmtime(path)


class _NoAliases(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def dump(data: Any) -> str:
    return yaml.dump(unshared(data), Dumper=_NoAliases, sort_keys=False, default_flow_style=None, width=100)


def differences(before: Any, after: Any, path: str = '') -> List[str]:
    """``['a.b: 1 → 2', 'a.c: (not set) → true']`` for two nested settings."""
    if isinstance(before, dict) or isinstance(after, dict):
        left = before if isinstance(before, dict) else {}
        right = after if isinstance(after, dict) else {}
        out = []
        for key in list(left) + [k for k in right if k not in left]:
            out += differences(left.get(key, _ABSENT), right.get(key, _ABSENT),
                               f'{path}.{key}' if path else str(key))
        if not out and (before is _ABSENT) != (after is _ABSENT):
            out.append(f'{path}: {"added" if before is _ABSENT else "removed"}')
        return out
    if before == after:
        return []
    return [f'{path}: {_show(before)} → {_show(after)}']


def _show(value: Any) -> str:
    if value is _ABSENT or value is None:
        return '(not set)'
    if isinstance(value, bool):
        return 'true' if value else 'false'
    text = str(value)
    return text if len(text) <= 60 else text[:57] + '…'
