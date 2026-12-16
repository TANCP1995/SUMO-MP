"""Command-line checks and error messages. No simulator dependency.

The checks run before SUMO starts, so common setup mistakes (a missing file, no
SUMO executable, a missing optional dependency) are reported in one line with a
suggested fix instead of a traceback from a later stage.
"""
import importlib.util
import os
import shutil
import sys
from pathlib import Path

from .simulation import simulation_command

EXTRAS = {
    'traci': 'pip install "sumo-mp[traci]"',
    'libsumo': 'pip install "sumo-mp[libsumo]"',
    'libtraci': 'libtraci ships with SUMO in $SUMO_HOME/tools; set SUMO_HOME to your SUMO installation',
    'sumolib': 'pip install "sumo-mp[traci]"',
    'scipy': 'pip install "sumo-mp[vt]" (SciPy is required for --timescale variable)',
}


class UsageError(Exception):
    """A setup problem found before the simulation starts."""

    def __init__(self, message, hint=None):
        super().__init__(message)
        self.hint = hint


def split_sumo_args(argv):
    """Split argv at the first standalone '--'; the rest is passed to SUMO."""
    argv = list(argv)
    if '--' not in argv:
        return argv, []
    i = argv.index('--')
    return argv[:i], argv[i + 1:]


def require_module(name, environ=None):
    if importlib.util.find_spec(name) is not None:
        return
    # libtraci is not on PyPI for current SUMO releases; it is imported from $SUMO_HOME/tools.
    home = (os.environ if environ is None else environ).get('SUMO_HOME')
    if name == 'libtraci' and home and (Path(home) / 'tools' / 'libtraci').is_dir():
        return
    raise UsageError(f"Python module '{name}' is not installed", EXTRAS.get(name))


def require_file(path, what):
    if path is None:
        return
    p = Path(path)
    if not p.is_file():
        raise UsageError(f'{what} not found: {p}' if not p.exists() else f'{what} is not a file: {p}')


def resolve_binary(binary, *, gui=False, backend='traci', environ=None, which=shutil.which):
    """Return the SUMO executable to use, or raise UsageError.

    A name without a directory is looked up on PATH and then in $SUMO_HOME/bin.
    The returned value is the original argument unless the $SUMO_HOME fallback
    was needed. libsumo runs in-process and needs no executable.
    """
    if backend == 'libsumo':
        return binary
    environ = os.environ if environ is None else environ
    executable, _ = simulation_command(binary, gui=gui, backend=backend)
    path = Path(executable)
    if path.parent != Path('.'):
        if path.is_file():
            return binary
        raise UsageError(f'SUMO executable not found: {executable}',
                         'check --binary; it should point to sumo or sumo-gui in the SUMO bin directory')
    if which(executable):
        return binary
    home = environ.get('SUMO_HOME')
    if home:
        for name in (executable, executable + '.exe'):
            candidate = Path(home) / 'bin' / name
            if candidate.is_file():
                return str(candidate)
    raise UsageError(
        f"SUMO executable '{executable}' was not found on PATH" + (' or in $SUMO_HOME/bin' if home else ''),
        'install SUMO, add its bin directory to PATH, '
        'set SUMO_HOME, or pass --binary /path/to/sumo')


def check_display(gui, environ=None, platform=None):
    environ = os.environ if environ is None else environ
    platform = sys.platform if platform is None else platform
    if gui and platform.startswith('linux') and not (environ.get('DISPLAY') or environ.get('WAYLAND_DISPLAY')):
        raise UsageError('--gui needs a graphical display, but DISPLAY is not set',
                         'run without --gui, or start a virtual display (for example xvfb-run sumo-mp ...)')


def preflight(*, sumocfg, backend='traci', binary='sumo', gui=False, timescale='fixed', net_file=None):
    """Check files, modules and the SUMO executable; return the binary to use."""
    require_file(sumocfg, 'SUMO configuration')
    require_file(net_file, 'Network file')
    require_module(backend)
    if timescale == 'variable':
        require_module('scipy')
    check_display(gui)
    return resolve_binary(binary, gui=gui, backend=backend)


def explain(exc):
    """Return (message, hint, exit_code) for an expected error, or None for a bug."""
    name = type(exc).__name__
    if isinstance(exc, UsageError):
        return str(exc), exc.hint, 2
    if isinstance(exc, ModuleNotFoundError) and exc.name in EXTRAS:
        return f"Python module '{exc.name}' is not installed", EXTRAS[exc.name], 2
    if isinstance(exc, FileNotFoundError):
        return f'file not found: {exc.filename or exc}', None, 2
    if name in ('FatalTraCIError', 'TraCIException'):
        return (f'SUMO stopped or rejected a command ({exc})',
                "see SUMO's own messages above, for example an unreadable network or route file", 1)
    if isinstance(exc, ValueError):
        return str(exc), None, 2
    if isinstance(exc, RuntimeError):
        return str(exc), None, 1
    return None


def format_summary(summary, wall_seconds):
    """One-line run summary for the command line, plus a warning when nothing was controlled."""
    start, end = summary.get('start_time'), summary.get('end_time')
    span = '' if start is None or end is None else f'; simulation time {start:g}-{end:g} s'
    lines = [f"SUMO-MP: {summary['traffic_lights']} traffic lights, {summary['decisions']} decisions, "
             f"{summary['phase_changes']} phase changes{span}; wall time {wall_seconds:.1f} s"]
    if summary['decisions'] == 0:
        lines.append('SUMO-MP warning: no control decisions were made. The simulation ended before control '
                     'started; check that the scenario has demand, and --end-time and --control-start.')
    return lines
