"""Find, load and save program files: Python files with a ``build_program()``.

Loading runs the file, as the command-line client does. Only files found by the search can be
loaded: those under the workspace's ``src`` that define ``build_program`` at the top level.
"""

import ast
from dataclasses import dataclass, field
import importlib.util
import os
from typing import Dict, List, Optional, Sequence

from tesseract_planning_instruction_msgs.msg import CompositeInstruction, ManipulatorInfo

import revised_planning_client_py.programs as programs_package
from revised_planning_client_py.planning_ui import paths, program_file
from revised_planning_client_py.planning_ui.model import JointTarget, Program
from revised_planning_client_py.planning_ui.ros.messages import from_composite, manipulator_info, to_composite

# Not programs: helpers the client uses itself.
_SKIP = {'start_to_target'}
_IGNORED_FOLDERS = {'__pycache__', 'build', 'install', 'log', 'node_modules', 'test'}
DEFAULT_PROFILES = 'config/planner_profiles.yaml'

_found: Optional[Dict[str, str]] = None  # reference -> path


@dataclass
class Loaded:
    program: Program
    declares_pipeline: bool
    not_kept: List[str] = field(default_factory=list)  # what planning here would send differently


def programs_dir() -> str:
    """The source directory of the programs (a symlink install points there)."""
    return os.path.dirname(os.path.realpath(programs_package.__file__))


def _source_tree() -> str:
    """The workspace's ``src`` folder, or the package itself outside a workspace."""
    package = paths.source_dir()
    head, separator, _ = package.partition(f'{os.sep}src{os.sep}')
    return os.path.join(head, 'src') if separator else package


def defines_build_program(path: str) -> bool:
    try:
        with open(path, encoding='utf-8') as source:
            text = source.read()
        if 'def build_program(' not in text:
            return False
        return any(isinstance(node, ast.FunctionDef) and node.name == 'build_program'
                   for node in ast.parse(text).body)
    except (OSError, SyntaxError, UnicodeDecodeError, ValueError):
        return False


def discover(root: str, own: str) -> Dict[str, str]:
    """Reference -> path. Files in ``own`` (the programs folder) are referred to by name, which is
    what the command-line client takes; others by their path from the workspace."""
    found = {}
    for folder, folders, files in os.walk(root):
        folders[:] = [f for f in folders if f not in _IGNORED_FOLDERS and not f.startswith('.')]
        for name in files:
            path = os.path.join(folder, name)
            stem, extension = os.path.splitext(name)
            if extension != '.py' or not defines_build_program(path):
                continue
            if os.path.realpath(folder) == os.path.realpath(own):
                if stem not in _SKIP:
                    found[stem] = path
            else:
                found[os.path.relpath(path, os.path.dirname(root))] = path
    return found


def available(refresh: bool = False) -> List[str]:
    """The programs of the programs folder first, then the files found elsewhere."""
    global _found
    if _found is None or refresh:
        _found = discover(_source_tree(), programs_dir())
        for stem in os.listdir(programs_dir()):  # also when the folder is outside the tree
            path = os.path.join(programs_dir(), stem)
            if stem.endswith('.py') and stem[:-3] not in _SKIP and defines_build_program(path):
                _found.setdefault(stem[:-3], path)
    return sorted(_found, key=lambda ref: (os.sep in ref, ref))


def path_of(name: str) -> str:
    """Where a program of the programs folder is (or will be saved)."""
    program_file.check_module_name(name)
    return os.path.join(programs_dir(), name + '.py')


def load(ref: str, joint_names: Sequence[str], start_positions: Sequence[float],
         info: ManipulatorInfo) -> Loaded:
    """Run the file's build_program() from this start and read the moves back."""
    if ref not in available() or not os.path.exists(_found[ref]):
        available(refresh=True)
    if ref not in _found:
        raise ValueError(f'{ref} is not a program file of the workspace')
    stem = os.path.splitext(os.path.basename(_found[ref]))[0]
    spec = importlib.util.spec_from_file_location(f'planning_ui_program_{stem}', _found[ref])
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        composite = module.build_program(list(joint_names), list(start_positions), info)
    except (Exception, SystemExit) as error:  # noqa: BLE001  the file is the user's code
        raise ValueError(f'the file failed while building the program for this robot ({type(error).__name__}: '
                         f'{error}). Is it written for another robot?') from error
    program = from_composite(composite)
    for number, move in enumerate(program.moves, 1):
        if isinstance(move.target, JointTarget) and set(move.target.joint_names) != set(joint_names):
            raise ValueError(f'waypoint {number} is for other joints ({", ".join(move.target.joint_names)}): '
                             'the program was written for another robot or group')
    declared = getattr(module, 'PIPELINE', None)
    if declared:
        program.pipeline = declared
    program.profiles_file = getattr(module, 'PROFILES_FILE', None) or _profiles_for(stem)
    # Compared with what the UI will send: its own manipulator settings, not the file's.
    sent = manipulator_info(program, info.manipulator, info.working_frame, info.tcp_frame)
    not_kept = differences(composite, to_composite(program, joint_names, start_positions, sent))
    if not getattr(module, 'IK_SOLVER', None) and \
            composite.manipulator_info.manipulator_ik_solver == info.manipulator_ik_solver:
        program.ik_solver = ''  # it only repeated the robot file's solver
    return Loaded(program, bool(declared), not_kept)


def _profiles_for(stem: str) -> str:
    """The convention of the command-line examples: profiles/<program>_profile.yaml if it exists."""
    own = f'profiles/{stem}_profile.yaml'
    return own if os.path.exists(paths.resolve_package_path(own)) else DEFAULT_PROFILES


def differences(original: CompositeInstruction, rebuilt: CompositeInstruction) -> List[str]:
    """What the UI would send differently from the file."""
    out = []
    if original.manipulator_info != rebuilt.manipulator_info or original.profile != rebuilt.profile:
        out.append('the settings of the program as a whole')
    if len(original.instructions) != len(rebuilt.instructions):
        return out + [f'the number of instructions ({len(original.instructions)} in the file)']
    for number, (old, new) in enumerate(zip(original.instructions, rebuilt.instructions)):
        name = f'waypoint {number}' if number else 'the start'
        parts = []
        if old.move_type != new.move_type:
            parts.append('move type')
        if (old.profile or 'DEFAULT') != new.profile:
            parts.append('profile')
        if old.manipulator_info != new.manipulator_info:
            parts.append('its own manipulator settings')
        if old.waypoint != new.waypoint:
            parts.append('details of the waypoint' if number else 'the start waypoint (the UI always starts '
                         "at the arm's pose)")
        if parts:
            out.append(f'{name}: {", ".join(parts)}')
    return out


def save(program: Program, name: str, description: str = '') -> str:
    path = path_of(name)
    program_file.write(program, path, description)
    available(refresh=True)
    return path


def written_by_ui(ref: str) -> bool:
    """A program of the programs folder that saving may overwrite."""
    if os.sep in ref:
        return False
    path = path_of(ref)
    return os.path.exists(path) and program_file.may_overwrite(path)
