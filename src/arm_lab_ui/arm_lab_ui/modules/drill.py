"""Drill module: the drill arm (Y lift + drill motor), through the upstream ROS 2 bridge.

Talks ONLY to the ROS interfaces of the drill team's ``drill_arm_ros_bridge`` (separate
repository; real Teensy or a simulated one). Disabled by default in config/lab_ui.yaml:

=================================  ======================================================
``/drill_arm/status``  (String)    raw firmware STATUS line -> parsed telemetry
``/drill_arm/command`` (String)    whitelisted firmware commands (MOVE, DRILL, HOME, STATUS)
``/drill_arm/{stop,estop,clear_fault,tare,boot,set_home}``  std_srvs/Trigger
=================================  ======================================================

Why not the bridge's actions (/drill_arm/move_y, ...)? The upstream bridge spins a
single-threaded executor and its action callbacks block (busy-wait on serial status), so
while an action runs the bridge cannot process STOP/ESTOP services, cancel requests or
the command topic. Driving moves through the command topic keeps the bridge responsive,
so the STOP button always works (see ENGINEERING_DECISIONS.md, knowledge/drill/known-issues.md).
"""

from __future__ import annotations

import asyncio
import re
import time
from typing import Any, Dict, List, Optional

from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ..ros_runtime import await_ros_future
from .base import (
    STATE_BUSY,
    STATE_FAULT,
    STATE_READY,
    STATE_UNAVAILABLE,
    ActionSpec,
    Module,
    ModuleError,
    Param,
)

FAULTS = {
    0: "none", 1: "top limit while moving up", 2: "not homed", 3: "comms timeout",
    4: "bad command", 5: "E-STOP", 6: "force limit", 7: "homing timeout",
    8: "ToF clearance (too close to ground)", 9: "ground contact",
}
STATUS_RE = re.compile(r"(\w+)=([\-\d.]+)")

DEFAULTS = {
    "namespace": "/drill_arm",
    "status_poll_hz": 5.0,
    "status_timeout_s": 3.0,
    "y_max_mm": 480.0,
    "max_speed_mm_s": 10.0,
    "default_speed_mm_s": 2.0,
}


class DrillModule(Module):
    type_name = "drill"

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.cfg = {**DEFAULTS, **self.params}
        self._cb = ReentrantCallbackGroup()
        self._s: Dict[str, float] = {}
        self._s_stamp = 0.0
        self._busy: Optional[str] = None
        self._abort = False
        self._last_error = ""

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        ns = self.cfg["namespace"].rstrip("/")
        n = self.node
        n.create_subscription(String, f"{ns}/status", self._on_status, 20, callback_group=self._cb)
        self._cmd_pub = n.create_publisher(String, f"{ns}/command", 10)
        self._srv = {name: n.create_client(Trigger, f"{ns}/{name}", callback_group=self._cb)
                     for name in ("stop", "estop", "clear_fault", "tare", "boot", "set_home")}
        n.create_timer(1.0 / self.cfg["status_poll_hz"], self._poll, callback_group=self._cb)

    def _poll(self) -> None:
        # Ask for STATUS faster than the bridge's own 1 Hz poll (only if a bridge exists).
        if self._cmd_pub.get_subscription_count() > 0:
            self._send("STATUS")

    def _on_status(self, msg: String) -> None:
        parsed = {}
        for k, v in STATUS_RE.findall(msg.data):
            try:
                parsed[k] = float(v)
            except ValueError:
                pass
        self._s = parsed
        self._s_stamp = time.time()

    def _send(self, command: str) -> None:
        self._cmd_pub.publish(String(data=command))

    # ------------------------------------------------------------------ module API
    def describe(self) -> dict:
        return {
            "y_range_mm": [0.0, self.cfg["y_max_mm"]],
            "max_speed_mm_s": self.cfg["max_speed_mm_s"],
            "faults": FAULTS,
            "convention": "Y=0 at the top limit switch; positive Y = down",
        }

    def actions(self) -> List[ActionSpec]:
        speed = Param("number", "Y speed", self.cfg["default_speed_mm_s"], minimum=0.1,
                      maximum=self.cfg["max_speed_mm_s"], unit="mm/s")
        return [
            ActionSpec("boot", "Full start-up: home -> tare -> baseline force calibration", {}),
            ActionSpec("home", "Home the Y axis against the top limit switch (Y=0)", {}),
            ActionSpec("move_y", "Move to an absolute Y position", {
                "target_mm": Param("number", "Target Y (0 = top)", required=True, minimum=0.0,
                                   maximum=self.cfg["y_max_mm"], unit="mm"),
                "speed_mm_s": speed}),
            ActionSpec("move_rel", "Move Y relative to the current position (+ = down)", {
                "delta_mm": Param("number", "Relative move", required=True,
                                  minimum=-self.cfg["y_max_mm"], maximum=self.cfg["y_max_mm"], unit="mm"),
                "speed_mm_s": speed}),
            ActionSpec("set_drill", "Set drill motor power (signed %, ramped by firmware)", {
                "percent": Param("integer", "Drill power", 0, required=True, minimum=-100,
                                 maximum=100, unit="%")}),
            ActionSpec("drill_to_depth", "Spin the drill and descend to a depth, then stop the drill", {
                "depth_mm": Param("number", "Target Y", required=True, minimum=0.0,
                                  maximum=self.cfg["y_max_mm"], unit="mm"),
                "speed_mm_s": Param("number", "Descent speed", 0.75, minimum=0.1,
                                    maximum=self.cfg["max_speed_mm_s"], unit="mm/s"),
                "drill_percent": Param("integer", "Drill power", 60, minimum=-100, maximum=100,
                                       unit="%")}),
            ActionSpec("tare", "Zero the load cells", {}, moves_hardware=False),
            ActionSpec("set_home", "Declare the current position as Y=0 (no motion!)", {},
                       moves_hardware=False),
            ActionSpec("clear_fault", "Clear a latched fault", {}, moves_hardware=False),
            ActionSpec("estop", "Emergency stop (latches fault 5, disables stepper)", {},
                       moves_hardware=False),
            ActionSpec("stop", "Stop Y motion and the drill", {}, moves_hardware=False),
        ]

    def _fresh(self) -> bool:
        return (time.time() - self._s_stamp) < self.cfg["status_timeout_s"]

    def status(self) -> dict:
        fresh = self._fresh()
        checks = {"bridge_status": fresh, "homed": fresh and self._s.get("HOMED", 0) == 1}
        fault_active = fresh and self._s.get("FAULT_ACTIVE", 0) == 1
        if not fresh:
            state, msg = STATE_UNAVAILABLE, "no status from /drill_arm/status (bridge down?)"
        elif self._busy:
            state, msg = STATE_BUSY, self._busy
        elif fault_active:
            code = int(self._s.get("FAULT", 0))
            state, msg = STATE_FAULT, f"fault {code}: {FAULTS.get(code, '?')} (clear_fault to reset)"
        else:
            state = STATE_READY
            msg = self._last_error or ("ready" if checks["homed"] else "ready (not homed - run home/boot)")
        return {"state": state, "ready": fresh and not fault_active, "message": msg, "checks": checks}

    def telemetry(self) -> Dict[str, float]:
        if not self._s:
            return {}
        keys = {"Y": "y_mm", "TARGET": "target_mm", "SPEED": "speed_mm_s", "DRILL": "drill_pct",
                "FORCE_G": "force_g", "LOAD_G": "load_g", "TOF_MM": "tof_mm", "TOF_VALID": "tof_valid",
                "HOMED": "homed", "MOVING": "moving", "HOMING": "homing", "FAULT": "fault",
                "FAULT_ACTIVE": "fault_active", "CALIBRATING": "calibrating", "LIMIT_TOP": "limit_top",
                "FORCE_WARN": "force_warn"}
        return {v: self._s[k] for k, v in keys.items() if k in self._s}

    async def execute(self, action: str, args: Dict[str, Any]) -> dict:
        a = self.validate_args(action, args)
        if action in ("stop", "estop"):
            self._abort = True
            if action == "stop":
                await self.stop()
            else:
                await self._trigger("estop")
            return {"ok": True}
        if action in ("clear_fault", "tare", "set_home"):
            return {"ok": True, "message": await self._trigger(action)}
        if self._busy:
            raise ModuleError(f"drill is busy ({self._busy})")
        if not self._fresh():
            raise ModuleError("drill bridge not available")
        if self._s.get("FAULT_ACTIVE", 0) == 1:
            code = int(self._s.get("FAULT", 0))
            raise ModuleError(f"drill in fault {code} ({FAULTS.get(code)}); clear_fault first")
        self._abort = False
        self._busy = f"{action} {a}" if a else action
        self._last_error = ""
        self.log(f"start: {self._busy}")
        try:
            result = await self._run(action, a)
            self.log(f"done: {action}")
            return result
        except Exception as exc:
            self._last_error = str(exc) or type(exc).__name__
            self.log(f"failed: {action}: {type(exc).__name__}: {exc}", "error")
            raise
        finally:
            self._busy = None

    async def stop(self) -> None:
        self._abort = True
        self._send("STOP")  # belt and braces: also goes out if the service is unavailable
        try:
            await self._trigger("stop")
        except Exception as exc:  # timeout / service missing must not break the global STOP
            self.log(f"stop service failed ({type(exc).__name__}: {exc}); STOP sent on command topic", "error")

    # ------------------------------------------------------------------ internals
    async def _trigger(self, name: str) -> str:
        client = self._srv[name]
        if not client.service_is_ready():
            raise ModuleError(f"service {self.cfg['namespace']}/{name} not available")
        res = await await_ros_future(client.call_async(Trigger.Request()), timeout=5.0)
        self.log(f"{name}: {res.message}", "warn" if name in ("stop", "estop") else "info")
        return res.message

    async def _wait(self, done, timeout: float, allow_fault: Optional[int] = None) -> dict:
        """Wait (on fresh STATUS lines) until ``done(status)`` is true."""
        t_cmd = time.time()
        deadline = t_cmd + timeout
        while True:
            await asyncio.sleep(0.1)
            if self._abort:
                raise ModuleError("stopped by user")
            if time.time() > deadline:
                self._send("STOP")
                raise ModuleError(f"timeout after {timeout:.0f}s (STOP sent)")
            if self._s_stamp < t_cmd + 0.25:      # ignore STATUS older than the command
                continue
            s = dict(self._s)
            if s.get("FAULT_ACTIVE", 0) == 1:
                code = int(s.get("FAULT", 0))
                if allow_fault is not None and code == allow_fault:
                    return s
                raise ModuleError(f"fault {code}: {FAULTS.get(code, '?')}")
            if done(s):
                return s

    def _move_timeout(self, target: float, speed: float) -> float:
        dist = abs(target - self._s.get("Y", 0.0))
        return dist / max(speed, 0.1) * 1.5 + 15.0

    async def _run(self, action: str, a: Dict[str, Any]) -> dict:
        idle = lambda s: s.get("MOVING", 0) == 0 and s.get("HOMING", 0) == 0  # noqa: E731
        if action == "home":
            self._send("HOME")
            s = await self._wait(lambda s: idle(s) and s.get("HOMED", 0) == 1, 120.0)
            return {"ok": True, "y_mm": s.get("Y")}
        if action == "boot":
            await self._trigger("boot")
            s = await self._wait(lambda s: idle(s) and s.get("HOMED", 0) == 1
                                 and s.get("CALIBRATING", 0) == 0, 600.0)
            return {"ok": True, "y_mm": s.get("Y")}
        if action in ("move_y", "move_rel"):
            target = a["target_mm"] if action == "move_y" else self._s.get("Y", 0.0) + a["delta_mm"]
            target = min(max(target, 0.0), self.cfg["y_max_mm"])
            self._send(f"MOVE Y={target:.2f} SPEED={a['speed_mm_s']:.2f}")
            s = await self._wait(idle, self._move_timeout(target, a["speed_mm_s"]))
            return {"ok": True, "final_mm": s.get("Y"), "force_g": s.get("FORCE_G")}
        if action == "set_drill":
            self._send(f"DRILL PERCENT={int(a['percent'])}")
            s = await self._wait(lambda s: int(s.get("DRILL", 0)) == int(a["percent"]), 10.0)
            return {"ok": True, "drill_pct": s.get("DRILL")}
        if action == "drill_to_depth":
            self._send(f"DRILL PERCENT={int(a['drill_percent'])}")
            await asyncio.sleep(0.5)
            self._send(f"MOVE Y={a['depth_mm']:.2f} SPEED={a['speed_mm_s']:.2f}")
            try:
                s = await self._wait(idle, self._move_timeout(a["depth_mm"], a["speed_mm_s"]),
                                     allow_fault=9)
            finally:
                self._send("DRILL PERCENT=0")
            reason = "ground contact" if int(s.get("FAULT", 0)) == 9 else "depth reached"
            return {"ok": True, "reason": reason, "final_mm": s.get("Y"), "final_force_g": s.get("FORCE_G")}
        raise ModuleError(f"unknown action {action}")
