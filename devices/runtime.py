"""What every device of this package shares."""
import os
from pathlib import Path

from mcp.server.fastmcp import FastMCP
from robonix_api import Primitive

ROOT = Path(__file__).resolve().parents[1]
WAIT = 90.  # seconds for the first message of a sensor


class PlainAnswers(FastMCP):
    """Answer with JSON text only.

    The library would add the answer a second time, wrapped in "result". The arm manipulation service reads that one
    first and expects it unwrapped.
    """

    def add_tool(self, fn, **options):
        super().add_tool(fn, **{**options, "structured_output": False})


def device(name):
    """The provider of one device. A deployment may run several of a kind, each under its own name."""
    provider = Primitive(id=os.environ.get("RBNX_INSTANCE_NAME", name), namespace=f"robonix/primitive/{name}",
                         pkg_root=ROOT/"devices"/name)
    provider.use_mcp_app(PlainAnswers(provider.id, host=os.environ.get("ROBONIX_PROVIDER_BIND_HOST", "0.0.0.0")))
    return provider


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
