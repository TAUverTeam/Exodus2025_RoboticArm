"""Module registry. Add new subsystem types here (and enable them in the config YAML)."""

from __future__ import annotations

import importlib
from typing import Dict, Type

from .base import Module

# type name (used in config) -> "python.module:ClassName". Imported lazily so that a
# module whose ROS interfaces are not installed (e.g. drill msgs) cannot break the others.
MODULE_TYPES: Dict[str, str] = {
    "launcher": "arm_lab_ui.modules.launcher:LauncherModule",
    "arm": "arm_lab_ui.modules.arm:ArmModule",
    "drill": "arm_lab_ui.modules.drill:DrillModule",
}


def load_module_class(type_name: str) -> Type[Module]:
    if type_name not in MODULE_TYPES:
        raise KeyError(f"unknown module type '{type_name}' (known: {sorted(MODULE_TYPES)})")
    mod_path, cls_name = MODULE_TYPES[type_name].split(":")
    return getattr(importlib.import_module(mod_path), cls_name)
