"""Launcher module: profiles start as their own process group, logs are captured, display check."""

import asyncio
import logging
import sys

import pytest

pytest.importorskip("rclpy")   # the module package imports rclpy (inside the image)

from arm_lab_ui.events import EventBus  # noqa: E402
from arm_lab_ui.modules.base import ModuleError  # noqa: E402
from arm_lab_ui.modules.launcher import LauncherModule  # noqa: E402


class FakeNode:
    def get_logger(self):
        return logging.getLogger("test")


PY = sys.executable


def make(**profiles):
    return LauncherModule("system", FakeNode(), EventBus(), {"profiles": profiles})


def run(coro):
    return asyncio.new_event_loop().run_until_complete(coro)


def test_start_captures_output_and_exit_code():
    m = make(hello={"command": f"{PY} -c \"print('hi from child')\""})
    run(m.execute("start", {"profile": "hello"}))
    for _ in range(50):
        if not m.status()["processes"]["hello"]["running"]:
            break
        run(asyncio.sleep(0.1))
    logs = run(m.execute("logs", {"profile": "hello"}))
    assert logs["lines"] == ["hi from child"] and logs["exit_code"] == 0


def test_stop_kills_the_whole_process_group():
    m = make(sleeper={"command": f"{PY} -c \"import time; time.sleep(60)\""})
    run(m.execute("start", {"profile": "sleeper"}))
    with pytest.raises(ModuleError, match="already running"):
        run(m.execute("start", {"profile": "sleeper"}))
    res = run(m.execute("stop", {"profile": "sleeper"}))
    assert res["was_running"] and not m.status()["processes"]["sleeper"]["running"]
    assert m.status()["processes"]["sleeper"]["stopped_by_user"]


def test_needs_display_refused_without_display(monkeypatch):
    monkeypatch.delenv("DISPLAY", raising=False)
    m = make(rviz={"command": "true", "needs_display": True})
    with pytest.raises(ModuleError, match="needs a display"):
        run(m.execute("start", {"profile": "rviz"}))
