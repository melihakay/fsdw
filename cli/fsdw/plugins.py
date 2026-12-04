"""Generic plugin loaders for team controllers (RL/classical) and team ECU simulators.

Enables external team repositories (such as ``wheelie``) to keep all team-specific
autonomy, RL policies, and ECU firmware outside ``fsdw`` while still executing
in-process on the simulator machine for fast iteration or over TCP/LAN for CIL.

Spec formats:
  - Controller plugin: ``pkg.module:factory`` or ``pkg.module:factory?k=v&k2=v2``
  - ECU link:
      * ``tcp://host:port`` (connects to an out-of-process team ECU daemon, e.g. ``wheelie-ecu``)
      * ``pkg.module:factory`` or ``pkg.module:PluginClass`` (loads in-process ``EcuEmulatorPlugin``
        or ``EcuPlantLink``)
"""

from __future__ import annotations

import importlib
import inspect
from pathlib import Path
from typing import Any, Callable, Protocol, runtime_checkable
from urllib.parse import parse_qsl, urlparse

from fsdw.ecu import (
    DbcDatabase,
    EcuEmulatorPlugin,
    EcuPlantLink,
    InProcessEcuPlantLink,
    TcpEcuPlantClient,
)


@runtime_checkable
class ControllerPlugin(Protocol):
    """Protocol implemented by pluggable team controllers (RL policies or classical stacks)."""

    def __call__(self, orch: Any, last_step: Any) -> tuple[float, float]: ...


def _coerce_value(val: str) -> Any:
    low = val.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    try:
        return int(val)
    except ValueError:
        pass
    try:
        return float(val)
    except ValueError:
        return val


def parse_plugin_spec(spec: str, extra_args: list[str] | None = None) -> tuple[str, dict[str, Any]]:
    """Split ``module:attr?k=v`` + repeated ``k=v`` CLI overrides into ``(target, kwargs)``."""
    target = spec
    kwargs: dict[str, Any] = {}
    if "?" in spec:
        target, query = spec.split("?", 1)
        for k, v in parse_qsl(query, keep_blank_values=True):
            kwargs[k] = _coerce_value(v)
    for item in extra_args or []:
        if "=" not in item:
            raise ValueError(f"Expected key=value argument, got {item!r}")
        k, v = item.split("=", 1)
        kwargs[k.strip()] = _coerce_value(v.strip())
    return target.strip(), kwargs


def load_symbol(target: str) -> Any:
    """Import ``pkg.module:symbol`` (supports dotted attribute access on the right side)."""
    if ":" not in target:
        raise ValueError(f"Plugin spec must use 'module:symbol' format, got {target!r}")
    mod_name, attr_path = target.split(":", 1)
    mod = importlib.import_module(mod_name)
    obj: Any = mod
    for part in attr_path.split("."):
        obj = getattr(obj, part)
    return obj


def _is_controller_instance(obj: Any) -> bool:
    """Return True if ``obj`` is an already-instantiated ``(orch, last_step)`` callable."""
    if inspect.isclass(obj):
        return False
    if not callable(obj):
        return False
    try:
        sig = inspect.signature(obj)
    except (TypeError, ValueError):
        return False
    params = list(sig.parameters.values())
    pos = [
        p
        for p in params
        if p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD)
    ]
    return len(pos) == 2 and pos[0].name in ("orch", "orchestrator", "env")


def load_controller_plugin(
    spec: str,
    extra_args: list[str] | None = None,
) -> tuple[Callable[[Any, Any], tuple[float, float]], str]:
    """Load an external team controller / RL policy plugin for ``fsdw run`` and ``fsdw bench``."""
    target, kwargs = parse_plugin_spec(spec, extra_args=extra_args)
    symbol = load_symbol(target)

    if not kwargs and _is_controller_instance(symbol):
        ctrl = symbol
    else:
        ctrl = symbol(**kwargs)

    if not callable(ctrl):
        raise TypeError(f"Controller plugin {target!r} did not produce a callable (got {type(ctrl).__name__})")

    stack_name = str(getattr(ctrl, "stack_name", None) or target.split(":")[0].replace(".", "-"))
    return ctrl, stack_name


def load_ecu_link(
    spec: str,
    extra_args: list[str] | None = None,
    default_dbc_path: Path | None = None,
) -> tuple[EcuPlantLink, DbcDatabase | None]:
    """Load an ECU-to-plant link from ``tcp://host:port`` or ``pkg.module:factory``."""
    if spec.startswith("tcp://"):
        parsed = urlparse(spec)
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or 9700
        _, kwargs = parse_plugin_spec(spec, extra_args=extra_args)
        timeout_s = float(kwargs.get("timeout", 2.0))
        dbc_override = kwargs.get("dbc")
        dbc_path = Path(str(dbc_override)) if dbc_override else default_dbc_path
        dbc = DbcDatabase.load(dbc_path) if dbc_path and dbc_path.exists() else None
        return TcpEcuPlantClient(host=host, port=port, timeout_s=timeout_s), dbc

    target, kwargs = parse_plugin_spec(spec, extra_args=extra_args)
    symbol = load_symbol(target)
    obj = symbol(**kwargs) if callable(symbol) else symbol

    if isinstance(obj, EcuPlantLink):
        dbc = getattr(getattr(obj, "plugin", None), "dbc", None)
        if dbc is None and default_dbc_path and default_dbc_path.exists():
            dbc = DbcDatabase.load(default_dbc_path)
        return obj, dbc

    if isinstance(obj, EcuEmulatorPlugin):
        dbc = getattr(obj, "dbc", None)
        if dbc is None and default_dbc_path and default_dbc_path.exists():
            dbc = DbcDatabase.load(default_dbc_path)
        return InProcessEcuPlantLink(obj), dbc

    raise TypeError(
        f"ECU plugin {target!r} must return an EcuPlantLink or EcuEmulatorPlugin (got {type(obj).__name__})"
    )
