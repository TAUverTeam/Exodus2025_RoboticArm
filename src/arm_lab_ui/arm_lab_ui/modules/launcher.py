"""Launcher module: start / stop the team's own launch files from the UI.

The lab UI is the entry point of the container. Instead of shipping its own copy of the
arm bringup, it runs the arm team's launch files (e.g. ``arm_moveit_config moveit.launch.py``)
as child processes, configured as *profiles* in ``config/lab_ui.yaml``::

    profiles:
      arm_sim:
        title: Arm simulation
        module: arm                        # the UI offers "Start" on that module's tab
        command: ros2 launch arm_moveit_config moveit.launch.py use_fake_hardware:=true ...
        rviz_args: use_rviz:=true rviz_config:={share:arm_lab_ui}/config/arm.rviz
        no_rviz_args: use_rviz:=false

``{share:<package>}`` expands to that package's share directory.

Each profile runs in its own process group, so stopping it (SIGINT, like Ctrl+C, then
SIGTERM / SIGKILL if it hangs) also stops every node it started. The global STOP button
does *not* kill processes: STOP means "halt motion", which the arm module does.
"""

from __future__ import annotations

import asyncio
import collections
import os
import re
import shlex
import signal
import subprocess
import threading
import time
from typing import Any, Deque, Dict, List, Optional

from ament_index_python.packages import get_package_share_directory

from .base import STATE_READY, ActionSpec, Module, ModuleError, Param

LOG_LINES = 2000
STOP_TIMEOUT_S = 15.0


def display_available() -> bool:
    """True if an X11 display is reachable (needed for RViz)."""
    disp = os.environ.get("DISPLAY", "")
    if not disp:
        return False
    m = re.match(r"^:(\d+)", disp)
    if m:   # local display -> its socket must exist (it is mounted into the container)
        return os.path.exists(f"/tmp/.X11-unix/X{m.group(1)}")
    return True


def expand(text: str) -> str:
    return re.sub(r"\{share:([A-Za-z0-9_]+)\}",
                  lambda m: get_package_share_directory(m.group(1)), text or "")


class _Proc:
    def __init__(self, popen: subprocess.Popen, command: List[str], rviz: bool) -> None:
        self.popen = popen
        self.command = command
        self.rviz = rviz
        self.started = time.time()
        self.ended: Optional[float] = None
        self.exit_code: Optional[int] = None
        self.stopping = False
        self.log: Deque[str] = collections.deque(maxlen=LOG_LINES)

    @property
    def running(self) -> bool:
        return self.exit_code is None


class LauncherModule(Module):
    type_name = "launcher"

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.profiles: Dict[str, dict] = self.params.get("profiles") or {}
        self._procs: Dict[str, _Proc] = {}
        self._lock = threading.Lock()

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        env = os.environ.get("LAB_UI_AUTOSTART", "").strip()
        autostart = [p.strip() for p in env.split(",") if p.strip()] if env else \
            list(self.params.get("autostart") or [])
        for pid in autostart:
            try:
                self._start(pid, None)
            except ModuleError as exc:
                self.log(f"autostart {pid}: {exc}", "error")

    def shutdown(self) -> None:
        """Synchronous stop of everything we started (called when the lab UI exits)."""
        for pid, p in list(self._procs.items()):
            if p.running:
                self._signal(p, signal.SIGINT)
        deadline = time.time() + STOP_TIMEOUT_S
        for p in self._procs.values():
            while p.running and time.time() < deadline:
                time.sleep(0.2)
            if p.running:
                self._signal(p, signal.SIGKILL)

    # ------------------------------------------------------------------ helpers
    def _rviz_default(self) -> bool:
        env = os.environ.get("LAB_UI_RVIZ", "auto").lower()
        if env in ("1", "true", "yes"):
            return True
        if env in ("0", "false", "no"):
            return False
        return display_available()

    def _command(self, pid: str, rviz: bool) -> List[str]:
        prof = self.profiles[pid]
        cmd = shlex.split(expand(prof["command"]))
        extra = prof.get("rviz_args" if rviz else "no_rviz_args")
        return cmd + shlex.split(expand(extra)) if extra else cmd

    def _start(self, pid: str, rviz: Optional[bool]) -> dict:
        if pid not in self.profiles:
            raise ModuleError(f"unknown launch profile '{pid}' (known: {sorted(self.profiles)})")
        with self._lock:
            cur = self._procs.get(pid)
            if cur and cur.running:
                raise ModuleError(f"'{pid}' is already running (pid {cur.popen.pid})")
            if self.profiles[pid].get("needs_display") and not display_available():
                raise ModuleError(f"'{pid}' needs a display (DISPLAY / X11 socket), none found")
            supports_rviz = "rviz_args" in self.profiles[pid]
            rviz = bool(supports_rviz and (self._rviz_default() if rviz is None else rviz))
            cmd = self._command(pid, rviz)
            popen = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, text=True, bufsize=1,
                                     start_new_session=True)   # own process group
            proc = _Proc(popen, cmd, rviz)
            self._procs[pid] = proc
        threading.Thread(target=self._reader, args=(pid, proc), daemon=True).start()
        self.log(f"started '{pid}' (pid {popen.pid}{', with RViz' if rviz else ''}): {' '.join(cmd)}")
        return {"profile": pid, "pid": popen.pid, "rviz": rviz, "command": " ".join(cmd)}

    def _reader(self, pid: str, proc: _Proc) -> None:
        assert proc.popen.stdout is not None
        for line in proc.popen.stdout:
            proc.log.append(line.rstrip("\n"))
        proc.exit_code = proc.popen.wait()
        proc.ended = time.time()
        if proc.stopping:
            self.log(f"'{pid}' stopped (exit code {proc.exit_code})")
        elif proc.exit_code == 0:   # e.g. the RViz window was closed
            self.log(f"'{pid}' exited (exit code 0)")
        else:
            self.log(f"'{pid}' exited on its own (exit code {proc.exit_code}); see its log", "error")

    @staticmethod
    def _signal(proc: _Proc, sig: int) -> None:
        try:
            os.killpg(proc.popen.pid, sig)
        except ProcessLookupError:
            pass

    async def _stop(self, pid: str) -> dict:
        proc = self._procs.get(pid)
        if not proc or not proc.running:
            return {"profile": pid, "was_running": False}
        proc.stopping = True
        for sig, wait in ((signal.SIGINT, STOP_TIMEOUT_S), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            self._signal(proc, sig)
            deadline = time.time() + wait
            while proc.running and time.time() < deadline:
                await asyncio.sleep(0.2)
            if not proc.running:
                break
            self.log(f"'{pid}' did not stop after {signal.Signals(sig).name}, escalating", "warn")
        return {"profile": pid, "was_running": True, "exit_code": proc.exit_code}

    # ------------------------------------------------------------------ module API
    def describe(self) -> dict:
        return {
            "display_available": display_available(),
            "rviz_default": self._rviz_default(),
            "profiles": [{
                "id": pid,
                "title": p.get("title", pid),
                "description": p.get("description", ""),
                "module": p.get("module"),
                "rviz_supported": "rviz_args" in p,
                "needs_display": bool(p.get("needs_display")),
                "command": p.get("command", ""),
            } for pid, p in self.profiles.items()],
        }

    def actions(self) -> List[ActionSpec]:
        ids = sorted(self.profiles) or ["-"]
        prof = Param("enum", "Launch profile", ids[0], required=True, choices=ids)
        rviz = Param("boolean", "Also open RViz (needs a display); default: if a display exists", None)
        return [
            ActionSpec("start", "Start a launch profile", {"profile": prof, "rviz": rviz},
                       moves_hardware=False),
            ActionSpec("stop", "Stop a launch profile (Ctrl+C, then kill if it hangs)",
                       {"profile": prof}, moves_hardware=False),
            ActionSpec("restart", "Stop, then start a launch profile", {"profile": prof, "rviz": rviz},
                       moves_hardware=False),
            ActionSpec("logs", "Last lines of a profile's output", {
                "profile": prof,
                "lines": Param("integer", "Number of lines", 200, minimum=1, maximum=LOG_LINES)},
                moves_hardware=False),
        ]

    def _info(self, pid: str) -> dict:
        p = self._procs.get(pid)
        if not p:
            return {"running": False, "pid": None, "exit_code": None, "rviz": None, "uptime_s": 0}
        return {"running": p.running, "pid": p.popen.pid, "exit_code": p.exit_code, "rviz": p.rviz,
                "stopped_by_user": p.stopping,
                "uptime_s": round((p.ended or time.time()) - p.started, 1)}

    def status(self) -> dict:
        running = [pid for pid in self.profiles if self._info(pid)["running"]]
        return {
            "state": STATE_READY,
            "ready": True,
            "message": ("running: " + ", ".join(running)) if running else "nothing running",
            "checks": {f"{pid} running": pid in running for pid in self.profiles},
            "processes": {pid: self._info(pid) for pid in self.profiles},
        }

    def telemetry(self) -> Dict[str, float]:
        return {f"{pid}.running": 1.0 if self._info(pid)["running"] else 0.0 for pid in self.profiles}

    async def execute(self, action: str, args: Dict[str, Any]) -> dict:
        a = self.validate_args(action, args)
        pid = a["profile"]
        if pid not in self.profiles:
            raise ModuleError(f"unknown launch profile '{pid}'")
        if action == "start":
            return self._start(pid, a.get("rviz"))
        if action == "stop":
            return await self._stop(pid)
        if action == "restart":
            await self._stop(pid)
            return self._start(pid, a.get("rviz"))
        if action == "logs":
            p = self._procs.get(pid)
            lines = list(p.log)[-a["lines"]:] if p else []
            return {"profile": pid, **self._info(pid), "lines": lines}
        raise ModuleError(f"unknown action '{action}'")

    async def stop(self) -> None:
        """Global STOP halts motion (arm/drill modules); launched processes keep running."""
