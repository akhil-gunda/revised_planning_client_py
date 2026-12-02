"""Where the package's files are."""

import os

from ament_index_python.packages import get_package_share_directory

import revised_planning_client_py.programs as programs_package

PACKAGE = 'revised_planning_client_py'


def source_dir() -> str:
    """The package's source directory (a symlink install points the programs there)."""
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(programs_package.__file__))))


def resolve_package_path(path: str) -> str:
    """Relative paths are relative to the package share directory, as in the client. A file added
    since the last build is only in the source directory."""
    if os.path.isabs(path):
        return path
    installed = os.path.join(get_package_share_directory(PACKAGE), path)
    if os.path.exists(installed):
        return installed
    in_source = os.path.join(source_dir(), path)
    return in_source if os.path.exists(in_source) else installed
