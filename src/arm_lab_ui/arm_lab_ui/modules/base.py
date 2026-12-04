"""The module (plugin) contract.

A *module* wraps one rover subsystem (arm, drill, ...) behind a uniform interface so that
the API, the web UI and the experiment runner never need subsystem-specific code:

* ``describe()``  - static info for the UI (joints, limits, named poses, ...)
* ``actions()``   - the commands it accepts, with parameter schemas
* ``execute()``   - run one command (async; used by both the API and experiments)
* ``status()``    - health/readiness checks + a coarse state string
* ``telemetry()`` - a flat ``{key: number}`` snapshot (streamed to the UI, recorded to CSV)
* ``stop()``      - stop all motion as fast as possible (the global STOP button)

To add a subsystem: subclass :class:`Module`, register it in ``modules/__init__.py`` and
enable it in ``config/lab_ui.yaml``. See README.md, "Code layout and adding a module".
"""

from __future__ import annotations

import abc
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional

from rclpy.node import Node

from ..events import EventBus


class ModuleError(Exception):
    """Raised by modules for expected, user-facing failures (bad args, not ready, ...)."""


@dataclass
class Param:
    type: str                     # "number" | "integer" | "string" | "boolean" | "object" | "enum"
    description: str = ""
    default: Any = None
    required: bool = False
    choices: Optional[List[Any]] = None
    minimum: Optional[float] = None
    maximum: Optional[float] = None
    unit: str = ""


@dataclass
class ActionSpec:
    name: str
    description: str
    params: Dict[str, Param] = field(default_factory=dict)
    moves_hardware: bool = True   # UI shows these as "motion" commands

    def to_dict(self) -> dict:
        d = asdict(self)
        return d


# Coarse states shared by all modules (the UI colours them).
STATE_UNAVAILABLE = "unavailable"   # dependencies (ROS nodes, drivers) not up yet
STATE_READY = "ready"
STATE_BUSY = "busy"                 # executing a command
STATE_FAULT = "fault"


class Module(abc.ABC):
    type_name: str = "base"

    def __init__(self, name: str, node: Node, events: EventBus, params: Optional[dict] = None):
        self.name = name
        self.node = node
        self.events = events
        self.params = params or {}

    # -- lifecycle -------------------------------------------------------------------
    @abc.abstractmethod
    def start(self) -> None:
        """Create ROS subscriptions/clients. Called once, before the executor spins."""

    # -- static info -----------------------------------------------------------------
    def describe(self) -> dict:
        return {}

    @abc.abstractmethod
    def actions(self) -> List[ActionSpec]:
        ...

    # -- dynamic info ----------------------------------------------------------------
    @abc.abstractmethod
    def status(self) -> dict:
        """Return ``{"state": str, "ready": bool, "message": str, "checks": {name: bool}}``."""

    @abc.abstractmethod
    def telemetry(self) -> Dict[str, float]:
        ...

    # -- commands --------------------------------------------------------------------
    @abc.abstractmethod
    async def execute(self, action: str, args: Dict[str, Any]) -> dict:
        ...

    @abc.abstractmethod
    async def stop(self) -> None:
        ...

    # -- helpers ---------------------------------------------------------------------
    def log(self, message: str, level: str = "info", **data: Any) -> None:
        self.events.emit(self.name, message, level, data)
        logger = self.node.get_logger()
        text = f"[{self.name}] {message}"
        # rclpy forbids changing severity between calls from one call site -> separate lines.
        if level == "error":
            logger.error(text)
        elif level == "warn":
            logger.warning(text)
        else:
            logger.info(text)

    def validate_args(self, action: str, args: Dict[str, Any]) -> Dict[str, Any]:
        """Fill defaults and check required/limits against the ActionSpec."""
        specs = {a.name: a for a in self.actions()}
        if action not in specs:
            raise ModuleError(f"unknown action '{action}' for module '{self.name}'")
        out: Dict[str, Any] = {}
        for pname, p in specs[action].params.items():
            if pname in args and args[pname] is not None:
                value = args[pname]
            elif p.required:
                raise ModuleError(f"{self.name}.{action}: missing required parameter '{pname}'")
            else:
                value = p.default
            if value is not None and p.type in ("number", "integer"):
                try:
                    value = float(value) if p.type == "number" else int(value)
                except (TypeError, ValueError):
                    raise ModuleError(f"{self.name}.{action}: '{pname}' must be a {p.type}")
                if p.minimum is not None and value < p.minimum:
                    raise ModuleError(f"{self.name}.{action}: '{pname}'={value} < min {p.minimum}")
                if p.maximum is not None and value > p.maximum:
                    raise ModuleError(f"{self.name}.{action}: '{pname}'={value} > max {p.maximum}")
            if value is not None and p.choices and value not in p.choices:
                raise ModuleError(f"{self.name}.{action}: '{pname}' must be one of {p.choices}")
            out[pname] = value
        unknown = set(args) - set(specs[action].params)
        if unknown:
            raise ModuleError(f"{self.name}.{action}: unknown parameter(s) {sorted(unknown)}")
        return out
