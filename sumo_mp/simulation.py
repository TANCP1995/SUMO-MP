"""SUMO executable and GUI lifecycle options (no simulator dependency)."""
from math import isfinite
from pathlib import Path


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
    if backend != "traci":
        raise ValueError("GUI mode requires backend='traci'")
    path = Path(binary)
    if path.name.lower() in ("sumo", "sumo.exe"):
        path = path.with_name("sumo-gui" + path.suffix)
    elif path.name.lower() not in ("sumo-gui", "sumo-gui.exe"):
        raise ValueError("GUI mode requires a sumo or sumo-gui executable name/path")
    managed = {"--start", "-S", "--quit-on-end", "-Q", "--delay", "-d"}
    if any(str(arg).split("=", 1)[0] in managed for arg in args):
        raise ValueError("GUI start, quit and delay options are managed by gui=True")
    return str(path), [*args, "--start", "true", "--quit-on-end", "true", "--delay", str(delay)]
