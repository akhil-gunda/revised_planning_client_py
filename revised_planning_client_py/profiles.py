"""Load planner profiles from YAML into a ``ProfileDictionary`` message.

The YAML has the shape of the message, so the profile message definitions
in ``tesseract_planning_profile_msgs`` are its documentation::

    profiles:                          # ProfileDictionary
      OMPLMotionPlannerTask:           # ProfileEntry.profile_namespace
        DEFAULT:                       # ProfileEntry.profile_name
          ompl_real_vector_move:       # a ProfilePoly field
            solver_config:             # OMPLRealVectorMoveProfile fields ...
              planning_time: 5.0
              planners:                # OMPLPlannerConfiguratorPoly[]
                - rrt_connect: {range: 0.0}

Each profile type under a name becomes one ``ProfileEntry``. Values are
assigned field by field onto the messages, so:

* omitted fields keep the Tesseract C++ default: every setting is an optional
  field (a sequence of at most one element) that the server leaves alone when
  it is empty, so a field you leave out is never reset to anything else;
* a misspelt field raises ``ValueError`` listing the valid field names;
* a plain value or mapping is accepted where a ``[<=1]`` sequence is expected
  (``planning_time: 5.0`` for ``float64[<=1]``, ``rrt_connect: {range: 0.0}``
  for ``RRTConnectConfigurator[<=1]``);
* enum fields take the constant's name, e.g. ``evaluator_type: LVS_DISCRETE``.
"""

import importlib
from typing import Any, Dict, Set

from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_profile_msgs.msg import (
    ProfileDictionary,
    ProfileEntry,
    ProfilePoly,
)
import yaml

DEFAULT_PROFILE = 'DEFAULT'

# Enum-valued fields: field name -> prefix of its constants on the message
# (evaluator_type: LVS_DISCRETE -> EVALUATOR_LVS_DISCRETE).
ENUM_PREFIXES = {
    'evaluator_type': 'EVALUATOR_',
    'check_program_mode': 'PROGRAM_',
    'exit_condition': 'EXIT_',
    'test_type': 'TEST_',
    'pair_margin_override_type': 'PAIR_MARGIN_',
    'acm_override_type': 'ACM_',
}


def load_profiles(path: str) -> ProfileDictionary:
    """Read ``path`` (see module docs) into a ``ProfileDictionary``."""
    with open(path, 'r', encoding='utf-8') as config_file:
        spec = yaml.safe_load(config_file) or {}
    try:
        return profile_dictionary(spec.get('profiles'))
    except ValueError as error:
        raise ValueError(f'{path}: {error}') from error


def profile_dictionary(profiles: Dict[str, Any]) -> ProfileDictionary:
    """``{namespace: {name: {profile type: fields}}}`` -> ``ProfileDictionary``."""
    if not isinstance(profiles, dict):
        raise ValueError("expected a top-level 'profiles' mapping")
    dictionary = ProfileDictionary()
    for namespace, names in profiles.items():
        if not isinstance(names, dict):
            raise ValueError(f'profiles.{namespace}: expected profile names')
        for name, types in names.items():
            if not isinstance(types, dict) or not types:
                raise ValueError(
                    f'profiles.{namespace}.{name}: expected one or more '
                    f'profile types ({", ".join(_fields(ProfilePoly()))})'
                )
            for profile_type, fields in types.items():
                poly = fill_message(
                    ProfilePoly(),
                    {profile_type: fields},
                    f'profiles.{namespace}.{name}',
                )
                dictionary.entries.append(
                    ProfileEntry(
                        profile_namespace=namespace,
                        profile_name=name,
                        profile=poly,
                    )
                )
    return dictionary


def profile_names_used(program: CompositeInstruction) -> Set[str]:
    """The profile names a program refers to."""
    names = {program.profile}
    names.update(move.profile for move in program.instructions)
    return {name for name in names if name}


def check_profile_names(
    program: CompositeInstruction, profiles: ProfileDictionary
) -> None:
    """Raise ``ValueError`` if the program names a profile nobody defines.

    The server would otherwise silently plan that move with its default
    settings.
    """
    defined = {entry.profile_name for entry in profiles.entries}
    unknown = sorted(profile_names_used(program) - defined - {DEFAULT_PROFILE})
    if unknown:
        raise ValueError(
            f'the program uses undefined profile(s) {", ".join(unknown)}; '
            f'defined: {", ".join(sorted(defined)) or "(none)"}'
        )


def fill_message(msg: Any, spec: Any, path: str = '') -> Any:
    """Assign the values in ``spec`` onto the fields of ``msg``; return it."""
    if spec is None:
        spec = {}
    if not isinstance(spec, dict):
        raise ValueError(f'{path or "profile"}: expected a mapping, got {spec!r}')

    field_types = msg.get_fields_and_field_types()
    for key, value in spec.items():
        where = f'{path}.{key}' if path else key
        if key not in field_types:
            raise ValueError(
                f'{where}: {type(msg).__name__} has no field {key!r}; '
                f'fields: {", ".join(field_types)}'
            )
        field_type = field_types[key]
        current = getattr(msg, key)

        if _is_message(current):
            fill_message(current, value, where)
        elif field_type.startswith('sequence<') and '/' in field_type:
            element_cls = message_class(field_type)
            items = value if isinstance(value, list) else [value]
            setattr(msg, key, [
                fill_message(element_cls(), item, f'{where}[{i}]')
                for i, item in enumerate(items)
            ])
        elif key in ENUM_PREFIXES and isinstance(value, str):
            constant = ENUM_PREFIXES[key] + value.upper()
            if not hasattr(msg, constant):
                choices = [
                    name[len(ENUM_PREFIXES[key]):] for name in dir(msg)
                    if name.startswith(ENUM_PREFIXES[key])
                ]
                raise ValueError(
                    f'{where}: unknown value {value!r}; one of {", ".join(choices)}'
                )
            number = getattr(msg, constant)
            # An optional enum is a sequence of at most one element.
            setattr(msg, key, [number] if field_type.startswith('sequence<') else number)
        elif field_type.startswith('sequence<') or '[' in field_type:
            items = list(value) if isinstance(value, (list, tuple)) else [value]
            convert = _element_converter(field_type)
            setattr(msg, key, [convert(item) for item in items])
        elif isinstance(current, bool):
            setattr(msg, key, bool(value))
        elif isinstance(current, int):
            setattr(msg, key, int(value))
        elif isinstance(current, float):
            setattr(msg, key, float(value))
        else:
            setattr(msg, key, value)
    return msg


def _element_converter(field_type: str):
    """The Python type of a primitive sequence's elements: 'sequence<double, 1>' -> float.

    YAML writes 10 for an integer and 10.0 for a float, but a float sequence only
    accepts floats, so ``planning_time: 10`` would otherwise be rejected.
    """
    element = field_type[len('sequence<'):-1].split(',')[0].strip() if field_type.startswith('sequence<') else ''
    if element in ('double', 'float'):
        return float
    if element == 'boolean':
        return bool
    if element == 'string':
        return str
    if element:
        return int
    return lambda item: item


def _is_message(value: Any) -> bool:
    return hasattr(value, 'get_fields_and_field_types')


def _fields(msg: Any):
    return list(msg.get_fields_and_field_types())


def message_class(field_type: str):
    """'sequence<pkg/Name, 1>' -> the message class pkg.msg.Name."""
    type_name = field_type[len('sequence<'):-1].split(',')[0].strip()
    package, name = type_name.split('/')
    return getattr(importlib.import_module(f'{package}.msg'), name)
