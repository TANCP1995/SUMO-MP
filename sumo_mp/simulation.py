"""SUMO executable, simulator interface and GUI lifecycle options (no simulator dependency)."""
import importlib
import os
import sys
from math import isfinite
from pathlib import Path

# Interfaces that start SUMO as a separate process and talk TraCI to it. libtraci is
# SUMO's C++ TraCI client with the traci API; libsumo runs SUMO in-process.
SOCKET_BACKENDS = ('traci', 'libtraci')
BACKENDS = ('traci', 'libtraci', 'libsumo')


def import_backend(name, environ=None):
    """Import a simulator interface. libtraci ships with SUMO in $SUMO_HOME/tools."""
    try:
        return importlib.import_module(name)
    except ModuleNotFoundError as exc:
        home = (os.environ if environ is None else environ).get('SUMO_HOME')
        if name != 'libtraci' or exc.name != 'libtraci' or not home:
            raise
        tools = str(Path(home) / 'tools')
        if tools not in sys.path:
            sys.path.append(tools)
        return importlib.import_module(name)


def simulation_command(binary="sumo", *, gui=False, gui_delay=0, backend="traci", sumo_args=()):
    """Return executable and extra options; GUI starts and exits automatically.

    gui_delay is in wall-clock milliseconds per step. A custom SUMO executable
    path is supported: sumo[.exe] maps to the sibling sumo-gui[.exe].
    """
    delay = float(gui_delay)
    if not isfinite(delay) or delay < 0:
        raise ValueError("gui_delay must be finite and nonnegative")
    args = list(sumo_args)
    if not gui:
        if delay != 0:
            raise ValueError("gui_delay requires gui=True")
        return str(binary), args
    if backend not in SOCKET_BACKENDS:
        raise ValueError("GUI mode requires backend='traci' or 'libtraci'")
    path = Path(binary)
    if path.name.lower() in ("sumo", "sumo.exe"):
        path = path.with_name("sumo-gui" + path.suffix)
    elif path.name.lower() not in ("sumo-gui", "sumo-gui.exe"):
        raise ValueError("GUI mode requires a sumo or sumo-gui executable name/path")
    managed = {"--start", "-S", "--quit-on-end", "-Q", "--delay", "-d"}
    if any(str(arg).split("=", 1)[0] in managed for arg in args):
        raise ValueError("GUI start, quit and delay options are managed by gui=True")
    return str(path), [*args, "--start", "true", "--quit-on-end", "true", "--delay", str(delay)]
