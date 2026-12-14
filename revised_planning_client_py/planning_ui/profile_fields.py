"""The settings of a profile type, read from its message definition. No rclpy, no UI.

"Plain" settings are nested dicts as in the profiles YAML: only what is set, enums by name.
"""

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

from tesseract_planning_profile_msgs.msg import ProfilePoly

from revised_planning_client_py.profiles import ENUM_PREFIXES, message_class

BLOCK = 'block'        # nested settings
BLOCKS = 'blocks'      # a list of messages (pair margins, ...)
PLANNERS = 'planners'  # the OMPL planner list
BOOL = 'bool'
INT = 'int'
FLOAT = 'float'
STRING = 'string'
ENUM = 'enum'
NUMBERS = 'numbers'    # a list of numbers (tolerances, coefficients)

PLANNER_MESSAGE = 'OMPLPlannerConfiguratorPoly'

Path = Tuple[str, ...]


@dataclass(frozen=True)
class Field:
    name: str
    kind: str
    choices: Tuple[str, ...] = ()
    message: Optional[type] = None  # BLOCK, BLOCKS, PLANNERS


def profile_class(profile_type: str) -> type:
    """The message class of a ``ProfilePoly`` field, e.g. 'contact_check'."""
    types = ProfilePoly().get_fields_and_field_types()
    if profile_type not in types:
        raise ValueError(f'unknown profile type {profile_type!r}')
    return message_class(types[profile_type])


def describe(message: type) -> List[Field]:
    instance = message()
    out = []
    for name, field_type in instance.get_fields_and_field_types().items():
        inner = field_type[len('sequence<'):-1] if field_type.startswith('sequence<') else field_type
        element = inner.split(',')[0].strip()
        optional = inner.endswith(', 1')
        if '/' in element:
            cls = message_class(field_type) if field_type.startswith('sequence<') else type(getattr(instance, name))
            if optional or not field_type.startswith('sequence<'):
                out.append(Field(name, BLOCK, message=cls))
            else:
                kind = PLANNERS if cls.__name__ == PLANNER_MESSAGE else BLOCKS
                out.append(Field(name, kind, message=cls))
        elif name in ENUM_PREFIXES:
            prefix = ENUM_PREFIXES[name]
            constants = sorted((getattr(message, c), c[len(prefix):]) for c in dir(message) if c.startswith(prefix))
            out.append(Field(name, ENUM, tuple(label for _, label in constants)))
        elif field_type.startswith('sequence<') and not optional:
            out.append(Field(name, NUMBERS))
        elif element == 'boolean':
            out.append(Field(name, BOOL))
        elif element in ('double', 'float'):
            out.append(Field(name, FLOAT))
        elif element == 'string':
            out.append(Field(name, STRING))
        else:
            out.append(Field(name, INT))
    return out


def to_plain(msg: Any) -> Dict[str, Any]:
    """The settings a message carries, as the YAML writes them (empty fields left out)."""
    out: Dict[str, Any] = {}
    types = msg.get_fields_and_field_types()
    for field in describe(type(msg)):
        value = getattr(msg, field.name)
        is_sequence = types[field.name].startswith('sequence<')
        if is_sequence:
            if len(value) == 0:
                continue
            if field.kind == BLOCK:
                out[field.name] = to_plain(value[0])
            elif field.kind in (BLOCKS, PLANNERS):
                out[field.name] = [to_plain(item) for item in value]
            elif field.kind == NUMBERS:
                out[field.name] = [float(v) for v in value]
            else:
                out[field.name] = _scalar(type(msg), field, value[0])
        elif field.kind == BLOCK:
            out[field.name] = to_plain(value)
        else:
            out[field.name] = _scalar(type(msg), field, value)
    return out


def _scalar(message: type, field: Field, value: Any) -> Any:
    if field.kind == ENUM:
        prefix = ENUM_PREFIXES[field.name]
        for choice in field.choices:
            if getattr(message, prefix + choice) == int(value):
                return choice
        return int(value)
    if field.kind == BOOL:
        return bool(value)
    if field.kind == INT:
        return int(value)
    if field.kind == FLOAT:
        return float(value)
    return str(value)


def leaves(plain: Dict[str, Any], message: type, prefix: Path = ()) -> Dict[Path, Any]:
    """Every value by its path; nested blocks are walked, lists are values."""
    out: Dict[Path, Any] = {}
    for field in describe(message):
        if field.name not in plain:
            continue
        if field.kind == BLOCK:
            out.update(leaves(plain[field.name] or {}, field.message, prefix + (field.name,)))
        else:
            out[prefix + (field.name,)] = plain[field.name]
    return out


def format_value(value: Any) -> str:
    """A value as text for a field; '' for not set."""
    if value is None:
        return ''
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return f'{value:.10g}'
    if isinstance(value, (list, tuple)):
        return ', '.join(format_value(v) for v in value)
    return str(value)


def parse_value(kind: str, text: str) -> Any:
    """The value typed into a field of ``kind``. Raises ValueError with a readable message."""
    text = text.strip()
    try:
        if kind == INT:
            return int(text)
        if kind == FLOAT:
            return float(text)
        if kind == NUMBERS:
            return [float(part) for part in text.replace(';', ',').split(',') if part.strip()]
    except ValueError:
        wanted = {INT: 'a whole number', FLOAT: 'a number', NUMBERS: 'numbers separated by commas'}[kind]
        raise ValueError(f'{text!r} is not {wanted}') from None
    if kind == BOOL:
        if text.lower() not in ('true', 'false'):
            raise ValueError(f'{text!r} is not true or false')
        return text.lower() == 'true'
    return text
