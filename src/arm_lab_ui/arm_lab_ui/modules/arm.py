"""Arm module: the Exodus 5-DOF arm + gripper, driven through MoveIt and ros2_control.

ROS interfaces used (all from the team's ``arm_moveit_config moveit.launch.py``):

=====================================================  ==========================================
Interface                                              Purpose
=====================================================  ==========================================
``/joint_states`` (sensor_msgs/JointState)              live joint feedback (joint_state_broadcaster)
``/robot_description`` (std_msgs/String, latched)       URDF -> joint limits for the UI
``/move_action`` (moveit_msgs/action/MoveGroup)         plan + execute joint-space goals
``/gripper_controller/follow_joint_trajectory``         open / close gripper
``/controller_manager/list_controllers`` (service)      controller health
``/trajectory_execution_event`` (std_msgs/String)       "stop" -> MoveIt halts execution
=====================================================  ==========================================

Robot data comes from the arm team's files, not from this package:
* arm joints, gripper joint and controller actions: ``arm_moveit_config/config/moveit_controllers.yaml``
* named poses and gripper open / close: the SRDF ``group_state`` entries (``home``, ``open``, ``close``)
* joint limits and the kinematic chain: ``/robot_description`` (the URDF)
* gripper heads and their finger gap in mm: ``arm_description/config/gripper_heads.yaml``

Design choices (see ENGINEERING_DECISIONS.md):
* Every arm motion goes through MoveIt (collision + joint-limit checked) - no raw joint
  streaming from the UI for now.
* Goals are joint-space only: the arm has 5 DOF, so arbitrary 6-DOF pose goals are
  generally unreachable with the KDL solver. Cartesian goals are a later decision.
"""

from __future__ import annotations

import asyncio
import math
import os
import time
import xml.etree.ElementTree as ET
from typing import Any, Dict, List, Optional

import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, DisplayRobotState, JointConstraint, MoveItErrorCodes,
                             ObjectColor)
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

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

MOVEIT_ERRORS = {
    v: k for k, v in vars(MoveItErrorCodes).items()
    if k.isupper() and isinstance(v, int)
}

DEFAULTS = {
    "planning_group": "arm",
    # Where the team's config lives. Joints/controllers/gripper states are read from these.
    "moveit_config_package": "arm_moveit_config",
    "controllers_file": "config/moveit_controllers.yaml",
    "srdf_file": "config/Arm_MoveIt_Assembly.SLDASM.srdf",
    "arm_controller": "arm_controller",
    "gripper_controller": "gripper_controller",
    "gripper_group": "gripper",
    "gripper_open_state": "open",      # SRDF group_state names
    "gripper_close_state": "close",
    "gripper_heads_package": "arm_description",
    "gripper_heads_file": "config/gripper_heads.yaml",
    # Optional explicit overrides (normally derived from the files above):
    # arm_joints, gripper_joint, gripper_action, gripper_open, gripper_closed
    "gripper_duration_s": 1.0,
    "joint_labels": {},              # {joint: "human name"} shown in the UI
    "required_controllers": ["joint_state_broadcaster", "arm_controller", "gripper_controller"],
    "move_group_action": "/move_action",
    "default_velocity_scaling": 0.3,
    "default_acceleration_scaling": 0.3,
    "joint_state_timeout_s": 1.0,
    "max_planning_time_s": 5.0,
    # Per-request goal tolerance sent with every joint goal (a request field, NOT MoveIt config).
    # 1e-4 rad (0.0057 deg) = MoveIt's own client default (MoveGroupInterface goal_joint_tolerance),
    # i.e. the same as RViz / standard MoveIt clients. A looser value makes small targets "miss".
    "goal_tolerance_rad": 1.0e-4,
    "settle_tolerance_rad": 0.001,   # after a move, wait until |pos - target| <= this ...
    "settle_timeout_s": 3.0,         # ... or this long (then warn, don't fail)
    "preview_topic": "/arm_lab_ui/preview_state",
    "preview_color": [0.24, 0.86, 0.47, 0.45],   # RGBA of the RViz preview ghost
}


def _share_file(package: str, rel: str) -> str:
    return os.path.join(get_package_share_directory(package), rel)


def read_team_config(cfg: dict) -> dict:
    """Derive joints, controller actions, named poses and gripper states from the team's files.

    Values already present in ``cfg`` (explicit overrides) win. Returns the completed cfg plus
    ``named_poses`` ({group: {name: {joint: value}}}) and ``gripper_default`` (mm calibration).
    """
    out = dict(cfg)
    pkg = cfg["moveit_config_package"]
    with open(_share_file(pkg, cfg["controllers_file"]), "r", encoding="utf-8") as f:
        ctrl = (yaml.safe_load(f) or {}).get("moveit_simple_controller_manager", {})

    def ctrl_info(name: str) -> dict:
        c = ctrl.get(name)
        if not c:
            raise ModuleError(f"controller '{name}' not found in {pkg}/{cfg['controllers_file']}")
        return c

    arm_c = ctrl_info(cfg["arm_controller"])
    grip_c = ctrl_info(cfg["gripper_controller"])
    out.setdefault("arm_joints", list(arm_c["joints"]))
    out.setdefault("gripper_joint", grip_c["joints"][0])
    out.setdefault("gripper_action",
                   f"/{cfg['gripper_controller']}/{grip_c.get('action_ns', 'follow_joint_trajectory')}")

    named: Dict[str, Dict[str, Dict[str, float]]] = {}
    root = ET.parse(_share_file(pkg, cfg["srdf_file"])).getroot()
    for gs in root.findall("group_state"):
        joints = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
        named.setdefault(gs.get("group", ""), {})[gs.get("name")] = joints
    states = named.get(cfg["gripper_group"], {})
    for key, state in (("gripper_open", cfg["gripper_open_state"]),
                       ("gripper_closed", cfg["gripper_close_state"])):
        if key not in out:
            if out["gripper_joint"] not in states.get(state, {}):
                raise ModuleError(f"SRDF has no group_state '{state}' for {out['gripper_joint']}")
            out[key] = states[state][out["gripper_joint"]]
    out["named_poses"] = named

    heads_path = _share_file(cfg["gripper_heads_package"], cfg["gripper_heads_file"])
    with open(heads_path, "r", encoding="utf-8") as f:
        heads_cfg = yaml.safe_load(f) or {}
    default = heads_cfg.get("default") or {}
    out["gripper_default"] = {"open_mm": default.get("open_mm"), "closed_mm": default.get("closed_mm")}
    out.setdefault("gripper_heads", list(heads_cfg.get("heads") or []))
    return out


def _pretty_error(code: int) -> str:
    return MOVEIT_ERRORS.get(code, f"error {code}")


class ArmModule(Module):
    type_name = "arm"

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.cfg = read_team_config({**DEFAULTS, **self.params})
        self._cb = ReentrantCallbackGroup()
        self._joint_pos: Dict[str, float] = {}
        self._joint_vel: Dict[str, float] = {}
        self._joint_eff: Dict[str, float] = {}
        self._joint_stamp = 0.0
        self._limits: Dict[str, Dict[str, float]] = {}
        self._chain: List[dict] = []
        self._head: Optional[dict] = None   # active gripper head (None = defaults)
        self._named_poses: Dict[str, Dict[str, Dict[str, float]]] = self.cfg["named_poses"]
        self._controllers: Dict[str, str] = {}
        self._controllers_stamp = 0.0
        self._list_ctrl_sent = 0.0
        self._busy: Optional[str] = None
        self._goal_handles: List[Any] = []
        self._last_error = ""
        self._stop_requested = False
        self._list_ctrl_inflight = False

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        n = self.node
        n.create_subscription(JointState, "/joint_states", self._on_joint_states, 50,
                              callback_group=self._cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(String, "/robot_description", self._on_robot_description, latched,
                              callback_group=self._cb)
        self._move_client = ActionClient(n, MoveGroup, self.cfg["move_group_action"],
                                         callback_group=self._cb)
        self._gripper_client = ActionClient(n, FollowJointTrajectory, self.cfg["gripper_action"],
                                            callback_group=self._cb)
        self._list_ctrl = n.create_client(ListControllers, "/controller_manager/list_controllers",
                                          callback_group=self._cb)
        self._exec_event_pub = n.create_publisher(String, "/trajectory_execution_event", 10)
        # Pending-target ghost for RViz ("moveit_rviz_plugin/RobotState" display in arm.rviz).
        self._preview_pub = n.create_publisher(DisplayRobotState, self.cfg["preview_topic"], latched)
        self._validity = n.create_client(GetStateValidity, "/check_state_validity",
                                         callback_group=self._cb)
        n.create_timer(1.0, self._poll_controllers, callback_group=self._cb)

    # ------------------------------------------------------------------ ROS callbacks
    def _on_joint_states(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self._joint_pos[name] = msg.position[i]
            if i < len(msg.velocity):
                self._joint_vel[name] = msg.velocity[i]
            if i < len(msg.effort):
                self._joint_eff[name] = msg.effort[i]
        self._joint_stamp = time.time()

    def _on_robot_description(self, msg: String) -> None:
        try:
            root = ET.fromstring(msg.data)
        except ET.ParseError:
            return
        limits = {}
        chain = []
        for j in root.findall("joint"):
            origin, axis, mimic = j.find("origin"), j.find("axis"), j.find("mimic")
            vec = lambda el, attr, default: [float(v) for v in (  # noqa: E731
                el.get(attr, default) if el is not None else default).split()]
            chain.append({
                "name": j.get("name"),
                "type": j.get("type"),
                "parent": j.find("parent").get("link"),
                "child": j.find("child").get("link"),
                "xyz": vec(origin, "xyz", "0 0 0"),
                "rpy": vec(origin, "rpy", "0 0 0"),
                "axis": vec(axis, "xyz", "1 0 0"),
                "mimic": None if mimic is None else {
                    "joint": mimic.get("joint"),
                    "multiplier": float(mimic.get("multiplier", "1")),
                    "offset": float(mimic.get("offset", "0"))},
            })
            lim = j.find("limit")
            if lim is None or j.get("type") in ("fixed",):
                continue
            limits[j.get("name")] = {
                "lower": float(lim.get("lower", "-inf")),
                "upper": float(lim.get("upper", "inf")),
                "velocity": float(lim.get("velocity", "0")),
                "type": j.get("type"),
            }
        self._limits = limits
        self._chain = chain

    def _poll_controllers(self) -> None:
        if not self._list_ctrl.service_is_ready():
            return
        # A response can be lost (DDS discovery race right after start-up): never wait forever.
        if self._list_ctrl_inflight and time.time() - self._list_ctrl_sent < 3.0:
            return
        self._list_ctrl_inflight = True
        self._list_ctrl_sent = time.time()
        fut = self._list_ctrl.call_async(ListControllers.Request())

        def done(f: Any) -> None:
            self._list_ctrl_inflight = False
            try:
                res = f.result()
            except Exception:
                return
            self._controllers = {c.name: c.state for c in res.controller}
            self._controllers_stamp = time.time()

        fut.add_done_callback(done)

    # ------------------------------------------------------------------ module API
    def describe(self) -> dict:
        joints = []
        for name in self.cfg["arm_joints"] + [self.cfg["gripper_joint"]]:
            lim = self._limits.get(name, {})
            joints.append({
                "name": name,
                "label": self.cfg["joint_labels"].get(name, ""),
                "lower": lim.get("lower"),
                "upper": lim.get("upper"),
                "type": lim.get("type", "revolute"),
                "gripper": name == self.cfg["gripper_joint"],
            })
        return {
            "planning_group": self.cfg["planning_group"],
            "joints": joints,
            "named_poses": {g: sorted(p) for g, p in self._named_poses.items()},
            "gripper": {"joint": self.cfg["gripper_joint"], **self._grip(),
                        "heads": [h.get("name") for h in self.cfg["gripper_heads"]]},
            "kinematics": self._chain,   # URDF joints, for the UI's 2-D arm view
        }

    def _grip(self) -> dict:
        """Active gripper-head profile: joint values + finger gap (mm) when open / closed.

        Joint values default to the SRDF open/close states. The mm values come from
        arm_description/config/gripper_heads.yaml and are None until measured ("not calibrated").
        Heads are hot-swappable on the rover, each with its own travel; fields a head does not
        define fall back to the defaults.
        """
        d = self.cfg["gripper_default"]
        base = {"head": None, "open": self.cfg["gripper_open"], "closed": self.cfg["gripper_closed"],
                "open_mm": d.get("open_mm"), "closed_mm": d.get("closed_mm")}
        if self._head:
            base.update({k: self._head[k] for k in ("open", "closed", "open_mm", "closed_mm")
                         if self._head.get(k) is not None})
            base["head"] = self._head.get("name")
        base["calibrated"] = base["open_mm"] is not None and base["closed_mm"] is not None
        return base

    def _gripper_range(self):
        g = self._grip()
        return min(g["open"], g["closed"]), max(g["open"], g["closed"])

    def _gripper_opening(self, q: float) -> Dict[str, Optional[float]]:
        g = self._grip()
        frac = (q - g["closed"]) / (g["open"] - g["closed"]) if g["open"] != g["closed"] else 0.0
        mm = g["closed_mm"] + (g["open_mm"] - g["closed_mm"]) * frac if g["calibrated"] else None
        return {"pct": frac * 100.0, "mm": mm}

    def actions(self) -> List[ActionSpec]:
        vel = Param("number", "Velocity scaling (0-1] of the joint velocity limits",
                    self.cfg["default_velocity_scaling"], minimum=0.01, maximum=1.0)
        acc = Param("number", "Acceleration scaling (0-1]",
                    self.cfg["default_acceleration_scaling"], minimum=0.01, maximum=1.0)
        plan_only = Param("boolean", "Only plan (preview in RViz), do not execute", False)
        poses = sorted(self._named_poses.get(self.cfg["planning_group"], {})) or ["home"]
        return [
            ActionSpec("move_joints", "Plan and execute a joint-space goal. Joints not given keep "
                       "their current position.", {
                           "positions": Param("object", "{joint_name: radians}", required=True),
                           "velocity_scaling": vel, "acceleration_scaling": acc,
                           "plan_only": plan_only}),
            ActionSpec("move_named", "Move to a named pose from the SRDF (e.g. home)", {
                "name": Param("enum", "Named pose", poses[0], required=True, choices=poses),
                "velocity_scaling": vel, "acceleration_scaling": acc, "plan_only": plan_only}),
            ActionSpec("jog_joint", "Move one joint by a relative amount (planned by MoveIt)", {
                "joint": Param("enum", "Joint", self.cfg["arm_joints"][0], required=True,
                               choices=self.cfg["arm_joints"]),
                "delta": Param("number", "Relative move", 0.1, required=True,
                               minimum=-math.pi, maximum=math.pi, unit="rad"),
                "velocity_scaling": vel, "acceleration_scaling": acc}),
            ActionSpec("gripper", "Open / close the gripper, or set its opening", {
                "command": Param("enum", "open | close | percent | width_mm | position", "open",
                                 required=True,
                                 choices=["open", "close", "percent", "width_mm", "position"]),
                "percent": Param("number", "Opening for command=percent (0 = closed, 100 = open)",
                                 None, minimum=0, maximum=100, unit="%"),
                "width_mm": Param("number", "Finger gap for command=width_mm (active head's range)",
                                  None, minimum=0, unit="mm"),
                "position": Param("number", "Raw finger joint value for command=position",
                                  None, minimum=self._gripper_range()[0],
                                  maximum=self._gripper_range()[1], unit="m")}),
            ActionSpec("set_gripper_head", "Select the mounted gripper head (changes the gripper limits)", {
                "name": Param("enum", "Head name from config gripper_heads ('' = default)", "",
                              choices=[""] + [h.get("name") for h in self.cfg["gripper_heads"]])},
                       moves_hardware=False),
            ActionSpec("clear_preview", "Hide the RViz ghost left by a plan-only preview", {},
                       moves_hardware=False),
            ActionSpec("stop", "Stop the current motion", {}, moves_hardware=False),
        ]

    def status(self) -> dict:
        now = time.time()
        js_fresh = (now - self._joint_stamp) < self.cfg["joint_state_timeout_s"]
        ctrl_fresh = (now - self._controllers_stamp) < 5.0
        checks = {"joint_states": js_fresh, "move_group": self._move_client.server_is_ready()}
        for c in self.cfg["required_controllers"]:
            checks[f"controller:{c}"] = ctrl_fresh and self._controllers.get(c) == "active"
        ready = all(checks.values())
        if self._busy:
            state, message = STATE_BUSY, self._busy
        elif ready:
            state, message = STATE_READY, self._last_error or "ready"
        elif self._joint_stamp and not js_fresh and checks["move_group"]:
            state, message = STATE_FAULT, "joint states stopped arriving"
        else:   # nothing (or not everything) of the arm stack is running yet / any more
            missing = [k for k, v in checks.items() if not v]
            state, message = STATE_UNAVAILABLE, "waiting for: " + ", ".join(missing)
        return {"state": state, "ready": ready, "message": message, "checks": checks}

    def telemetry(self) -> Dict[str, float]:
        t: Dict[str, float] = {}
        for name in self.cfg["arm_joints"] + [self.cfg["gripper_joint"]]:
            if name in self._joint_pos:
                t[f"{name}.pos"] = self._joint_pos[name]
                t[f"{name}.vel"] = self._joint_vel.get(name, 0.0)
                t[f"{name}.effort"] = self._joint_eff.get(name, 0.0)
        t["moving"] = 1.0 if self._busy else 0.0
        q = self._joint_pos.get(self.cfg["gripper_joint"])
        if q is not None:
            op = self._gripper_opening(q)
            t["gripper.opening_pct"] = op["pct"]
            if op["mm"] is not None:
                t["gripper.opening_mm"] = op["mm"]
        return t

    async def execute(self, action: str, args: Dict[str, Any]) -> dict:
        a = self.validate_args(action, args)
        if action == "stop":
            await self.stop()
            return {"ok": True}
        if action == "clear_preview":
            self._show_preview(None)
            return {"ok": True}
        if action == "set_gripper_head":
            if self._busy:
                raise ModuleError("cannot change gripper head while the arm is moving")
            if not a["name"]:
                self._head = None
            else:
                head = next((h for h in self.cfg["gripper_heads"] if h.get("name") == a["name"]), None)
                if head is None:
                    raise ModuleError(f"unknown gripper head '{a['name']}'")
                self._head = head
            self.log(f"gripper head: {a['name'] or 'default'} -> limits {self._grip()}")
            return {"ok": True, "gripper": self._grip()}
        if self._busy:
            raise ModuleError(f"arm is busy ({self._busy}); stop it first")
        if not self.status()["ready"]:
            raise ModuleError(f"arm not ready: {self.status()['message']}")

        if action == "gripper":
            return await self._run(f"gripper {a['command']}", self._gripper(a))

        if action == "move_named":
            pose = self._named_poses.get(self.cfg["planning_group"], {}).get(a["name"])
            if pose is None:
                raise ModuleError(f"unknown named pose '{a['name']}'")
            target = pose
        elif action == "jog_joint":
            current = self._joint_pos.get(a["joint"])
            if current is None:
                raise ModuleError(f"no state for {a['joint']}")
            target = {a["joint"]: current + a["delta"]}
        elif action == "move_joints":
            if not isinstance(a["positions"], dict) or not a["positions"]:
                raise ModuleError("positions must be a non-empty {joint: radians} object")
            target = {str(k): float(v) for k, v in a["positions"].items()}
        else:
            raise ModuleError(f"unknown action {action}")
        label = f"{action} {', '.join(f'{k}={v:+.3f}' for k, v in target.items())}"
        plan_only = bool(a.get("plan_only"))
        if not plan_only:
            self._show_preview(None)   # a real move replaces any pending preview
        return await self._run(label, self._move_joints(
            target, a.get("velocity_scaling"), a.get("acceleration_scaling"), plan_only))

    def _show_preview(self, joints: Optional[Dict[str, float]]) -> None:
        """Show (or hide, with None) the persistent RViz ghost of a previewed target."""
        msg = DisplayRobotState()
        if joints is None:
            msg.hide = True
        else:
            msg.state.joint_state.name = list(joints)
            msg.state.joint_state.position = [float(v) for v in joints.values()]
            r, g, b, alpha = self.cfg["preview_color"]
            for link in {j["child"] for j in self._chain} | {j["parent"] for j in self._chain}:
                c = ObjectColor(id=link)
                c.color.r, c.color.g, c.color.b, c.color.a = float(r), float(g), float(b), float(alpha)
                msg.highlight_links.append(c)
        self._preview_pub.publish(msg)

    async def stop(self) -> None:
        self._stop_requested = True
        self._show_preview(None)
        self._exec_event_pub.publish(String(data="stop"))
        handles, self._goal_handles = self._goal_handles, []
        for gh in handles:
            try:
                await await_ros_future(gh.cancel_goal_async(), timeout=2.0)
            except Exception:
                pass
        if handles or self._busy:
            self.log("STOP: motion cancelled", "warn")

    # ------------------------------------------------------------------ internals
    async def _run(self, label: str, coro: Any) -> dict:
        self._busy = label
        self._last_error = ""
        self._stop_requested = False
        self.log(f"start: {label}")
        try:
            result = await coro
            self.log(f"done: {label}")
            return result
        except Exception as exc:
            self._last_error = str(exc) or type(exc).__name__
            self.log(f"failed: {label}: {type(exc).__name__}: {exc}", "error")
            raise
        finally:
            self._busy = None
            self._goal_handles = []

    def _check_limits(self, target: Dict[str, float]) -> None:
        for joint, value in target.items():
            if joint not in self.cfg["arm_joints"]:
                raise ModuleError(f"'{joint}' is not an arm joint ({self.cfg['arm_joints']})")
            lim = self._limits.get(joint)
            if lim and not (lim["lower"] <= value <= lim["upper"]):
                raise ModuleError(
                    f"{joint}={value:.3f} rad outside limits [{lim['lower']}, {lim['upper']}]")

    async def _move_joints(self, target: Dict[str, float], vel: Optional[float],
                           acc: Optional[float], plan_only: bool) -> dict:
        self._check_limits(target)
        start = {j: self._joint_pos.get(j, 0.0) for j in self.cfg["arm_joints"]}
        full = dict(start)
        full.update(target)

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.cfg["planning_group"]
        req.num_planning_attempts = 3
        req.allowed_planning_time = float(self.cfg["max_planning_time_s"])
        req.max_velocity_scaling_factor = float(vel or self.cfg["default_velocity_scaling"])
        req.max_acceleration_scaling_factor = float(acc or self.cfg["default_acceleration_scaling"])
        req.start_state.is_diff = True
        req.workspace_parameters.header.frame_id = "world"
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -2.0
        req.workspace_parameters.min_corner.z = -2.0
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 2.0
        req.workspace_parameters.max_corner.z = 2.0
        constraints = Constraints(name="joint_goal")
        for joint, pos in full.items():
            constraints.joint_constraints.append(JointConstraint(
                joint_name=joint, position=float(pos),
                tolerance_above=float(self.cfg["goal_tolerance_rad"]),
                tolerance_below=float(self.cfg["goal_tolerance_rad"]), weight=1.0))
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.replan = False

        if not self._move_client.wait_for_server(timeout_sec=2.0):
            raise ModuleError("MoveIt move_group action server not available")
        started = time.time()
        gh = await self._send_goal(self._move_client, goal, "MoveIt")
        self._goal_handles.append(gh)
        res = await await_ros_future(gh.get_result_async(), timeout=120.0)
        code = res.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            if self._stop_requested:
                raise ModuleError("stopped by user (STOP)")
            if code == MoveItErrorCodes.CONTROL_FAILED:
                hint = " (execution failed - e.g. the arm was still moving at start; see `docker compose logs arm`)"
            else:
                hint = await self._explain_goal(full)
            raise ModuleError(f"MoveIt: {_pretty_error(code)}{hint}")
        change = max(abs(full[j] - start[j]) for j in full)
        traj = res.result.planned_trajectory.joint_trajectory
        duration = 0.0
        if traj.points:
            d = traj.points[-1].time_from_start
            duration = d.sec + d.nanosec * 1e-9
        note = ""
        if len(traj.points) <= 1 and change > float(self.cfg["goal_tolerance_rad"]):
            # The upstream pipeline's AddTimeOptimalParameterization merges waypoints closer than
            # 0.001 rad, so such a small change produces a 1-point trajectory: no motion.
            note = (f"no motion: change {math.degrees(change):.3f} deg is below MoveIt's minimum step "
                    "(~0.057 deg, time-parameterization in the team's MoveIt pipeline)")
            self.log(note, "warn")
        settle = {} if plan_only or note else await self._wait_settled(full)
        if plan_only:
            ghost = dict(self._joint_pos)   # keep the gripper etc. where they are
            ghost.update(full)
            self._show_preview(ghost)
        return {
            "ok": True,
            "plan_only": plan_only,
            "planning_time_s": round(res.result.planning_time, 4),
            "trajectory_duration_s": round(duration, 3),
            "trajectory_points": len(traj.points),
            "wall_time_s": round(time.time() - started, 3),
            "target": full,
            **({"note": note} if note else {}),
            **settle,
        }

    async def _wait_settled(self, target: Dict[str, float]) -> dict:
        """Wait until every joint is within ``settle_tolerance_rad`` of the target and slow.

        The controller reports success when the *commanded* trajectory ends; the motors
        (and the fake motors) lag slightly behind. Starting the next motion before they
        settle makes MoveIt reject it ("start point deviates from current robot state").
        """
        tol = float(self.cfg["settle_tolerance_rad"])
        deadline = time.time() + float(self.cfg["settle_timeout_s"])
        t0 = time.time()
        while True:
            err = max(abs(self._joint_pos.get(j, 0.0) - v) for j, v in target.items())
            vel = max(abs(self._joint_vel.get(j, 0.0)) for j in target)
            if err <= tol and vel <= 0.05:
                return {"settled": True, "settle_time_s": round(time.time() - t0, 3),
                        "final_error_rad": round(err, 5)}
            if time.time() > deadline:
                self.log(f"joints did not settle within {self.cfg['settle_timeout_s']} s "
                         f"(max error {err:.4f} rad)", "warn")
                return {"settled": False, "settle_time_s": round(time.time() - t0, 3),
                        "final_error_rad": round(err, 5)}
            await asyncio.sleep(0.02)

    async def _explain_goal(self, goal: Dict[str, float]) -> str:
        """Ask MoveIt why a joint goal is invalid (self-collision / limits). Best effort."""
        if not self._validity.service_is_ready():
            return ""
        req = GetStateValidity.Request()
        req.group_name = self.cfg["planning_group"]
        req.robot_state.joint_state.name = list(goal)
        req.robot_state.joint_state.position = [float(v) for v in goal.values()]
        req.robot_state.is_diff = True
        try:
            res = await await_ros_future(self._validity.call_async(req), timeout=3.0)
        except Exception:
            return ""
        if res.valid:
            return " (goal state is valid - the planner could not find a path; try again or via an intermediate pose)"
        pairs = sorted({f"{c.contact_body_1} vs {c.contact_body_2}" for c in res.contacts})
        if pairs:
            return f" (goal is in self-collision: {', '.join(pairs)})"
        return " (goal state is invalid: outside joint limits or violates constraints)"

    async def _send_goal(self, client: ActionClient, goal: Any, what: str, attempts: int = 3) -> Any:
        """Send an action goal and wait for acceptance, retrying if the response is lost.

        Right after start-up, DDS may report the action server as ready before its response
        channel is matched, so the very first goal response can be lost (seen in testing).
        Re-sending the same goal is safe: it is the same target.
        """
        for attempt in range(1, attempts + 1):
            try:
                gh = await await_ros_future(client.send_goal_async(goal), timeout=3.0)
            except asyncio.TimeoutError:
                self.log(f"{what}: no goal response (attempt {attempt}/{attempts}), retrying", "warn")
                continue
            if not gh.accepted:
                raise ModuleError(f"{what} rejected the goal")
            if self._stop_requested:  # STOP arrived while the goal was in flight
                try:
                    await await_ros_future(gh.cancel_goal_async(), timeout=2.0)
                finally:
                    raise ModuleError("stopped by user (STOP)")
            return gh
        raise ModuleError(f"{what} did not answer the goal request ({attempts} attempts)")

    async def _gripper(self, a: Dict[str, Any]) -> dict:
        gp = self._grip()
        o, c = gp["open"], gp["closed"]
        if a["command"] == "open":
            pos = o
        elif a["command"] == "close":
            pos = c
        elif a["command"] == "percent":
            if a.get("percent") is None:
                raise ModuleError("gripper command=percent needs 'percent'")
            pos = c + (o - c) * float(a["percent"]) / 100.0
        elif a["command"] == "width_mm":
            if a.get("width_mm") is None:
                raise ModuleError("gripper command=width_mm needs 'width_mm'")
            if not gp["calibrated"]:
                raise ModuleError("this gripper head has no mm calibration yet "
                                  "(arm_description/config/gripper_heads.yaml); use percent")
            lo_mm, hi_mm = sorted((gp["closed_mm"], gp["open_mm"]))
            if not lo_mm <= float(a["width_mm"]) <= hi_mm:
                raise ModuleError(f"width {a['width_mm']} mm outside this head's range [{lo_mm}, {hi_mm}] mm")
            frac = (float(a["width_mm"]) - gp["closed_mm"]) / (gp["open_mm"] - gp["closed_mm"])
            pos = c + (o - c) * frac
        else:
            if a.get("position") is None:
                raise ModuleError("gripper command=position needs 'position'")
            pos = float(a["position"])
            lo, hi = sorted((o, c))
            if not lo <= pos <= hi:
                raise ModuleError(f"position {pos} outside this head's range [{lo}, {hi}]")
        if not self._gripper_client.wait_for_server(timeout_sec=2.0):
            raise ModuleError("gripper controller action server not available")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.cfg["gripper_joint"]]
        secs = float(self.cfg["gripper_duration_s"])
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[pos], time_from_start=DurationMsg(sec=int(secs),
                                                         nanosec=int((secs % 1) * 1e9)))]
        gh = await self._send_goal(self._gripper_client, goal, "gripper controller")
        self._goal_handles.append(gh)
        res = await await_ros_future(gh.get_result_async(), timeout=30.0)
        if res.result.error_code != 0:
            raise ModuleError(f"gripper failed: {res.result.error_string or res.result.error_code}")
        await asyncio.sleep(0)
        return {"ok": True, "position": pos}
