"""What every device of this package shares."""
import os
from pathlib import Path

from robonix_api import Primitive

ROOT = Path(__file__).resolve().parents[1]
WAIT = 90.  # seconds for the first message of a sensor


def device(name):
    """The provider of one device. A deployment may run several of a kind, each under its own name."""
    return Primitive(id=os.environ.get("RBNX_INSTANCE_NAME", name), namespace=f"robonix/primitive/{name}",
                     pkg_root=ROOT/"devices"/name)


def read(config, **defaults):
    """Fill in the defaults, and refuse settings that do not exist or have the wrong type."""
    config = dict(config or {})
    for name, value in config.items():
        if name not in defaults:
            raise ValueError(f"Unknown setting {name}. This device takes {', '.join(defaults) or 'none'}")
        default = defaults[name]
        if isinstance(default, float) and isinstance(value, int):
            config[name] = float(value)
        elif not isinstance(value, type(default)):
            raise ValueError(f"{name} has to be of type {type(default).__name__}, not {value!r}")
    return {**defaults, **config}


def await_topic(provider, topic, kind, seconds):
    if not provider.wait_for_topic(topic, kind, seconds):
        raise ValueError(f"No {kind} on {topic} within {seconds:g} s. Is the simulation running?")
