from copy import deepcopy
from importlib import import_module
from types import SimpleNamespace

from . import default

REQUIRED_SETTINGS = frozenset(key for key in vars(default) if key.isupper())


def load(name="default", **overrides):
    """
    Load a complete config and apply optional overrides for one run.

    name: Config module name without the .py extension.
    overrides: Setting names and values to use for this run.

    Returns: An independent namespace containing the settings.
    """
    if not name.isidentifier():
        raise ValueError(f"Expected a config name, got {name!r}")
    try:
        preset = import_module(f".{name}", __name__)
    except ModuleNotFoundError as exc:
        if exc.name != f"{__name__}.{name}":
            raise
        raise ValueError(f"No config named {name!r} in quadrotor/configs/") from exc

    values = {key: value for key, value in vars(preset).items() if key.isupper()}
    missing = REQUIRED_SETTINGS - values.keys()
    if missing:
        raise ValueError(f"Config {name!r} is missing: {', '.join(sorted(missing))}")
    values.update(overrides)
    return SimpleNamespace(**deepcopy(values))
