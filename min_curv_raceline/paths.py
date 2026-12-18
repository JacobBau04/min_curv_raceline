"""Path helpers shared by the command line tool and Raceline Studio."""
import os
from pathlib import Path


def expand_path(path):
    """~ -> home. Presets written on the car hold absolute /home/<user>/... paths; on a
    machine without that user (a laptop, Windows) they map to the same place under this
    home, so a repo cloned to the same folder layout runs unchanged."""
    path = str(path)
    parts = path.replace('\\', '/').split('/')
    if len(parts) > 3 and parts[0] == '' and parts[1] == 'home' and \
            not os.path.isdir(f'/home/{parts[2]}'):
        path = os.path.join('~', *parts[3:])
    return os.path.expanduser(path)


def tilde(path):
    """Paths under $HOME as ~/..., always with '/' (also on Windows), for display and for
    the YAML files, so they work on every machine with the same layout under its home."""
    home = Path(os.path.expanduser('~')).resolve()
    p = Path(path)
    try:
        return '~/' + p.resolve().relative_to(home).as_posix()
    except (ValueError, OSError):
        return p.as_posix()
