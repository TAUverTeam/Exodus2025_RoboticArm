"""Experiment runner.

An *experiment* is a YAML file describing an ordered list of steps that call module
actions, plus what to record. Example (see experiments/*.yaml)::

    name: Arm joint sweep
    description: Move each joint and come back home.
    requires: [arm]
    record: {rate_hz: 20}
    on_error: abort            # abort (default) | continue
    steps:
      - do: arm.move_named
        with: {name: home}
      - repeat: 2
        steps:
          - do: arm.jog_joint
            with: {joint: Joint_1, delta: 0.5}
          - do: wait
            with: {seconds: 1}
      - do: mark
        with: {label: done}

Built-in step types: ``wait`` (seconds), ``mark`` (label - adds an event marker to the
log), ``log`` (message). Everything else is ``<module>.<action>``.

Each run writes a folder ``<runs_dir>/<YYYYmmdd-HHMMSS>_<slug>/`` with:
  experiment.yaml  - exact definition that ran
  meta.json        - status, timing, software versions, result per step
  events.jsonl     - every event (step start/end, module logs, errors)
  telemetry.csv    - all module telemetry sampled at record.rate_hz
"""

from __future__ import annotations

import asyncio
import csv
import json
import os
import re
import socket
import time
from datetime import datetime
from typing import Any, Callable, Dict, List, Optional

import yaml

from .events import EventBus
from .modules.base import Module

BUILTINS = {"wait", "mark", "log"}
MAX_STEPS = 10000


class ExperimentError(Exception):
    pass


def slugify(text: str) -> str:
    return re.sub(r"[^a-zA-Z0-9]+", "-", text).strip("-").lower()[:40] or "experiment"


def load_experiment_text(text: str) -> dict:
    try:
        exp = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ExperimentError(f"invalid YAML: {exc}") from exc
    if not isinstance(exp, dict):
        raise ExperimentError("experiment must be a YAML mapping")
    if not isinstance(exp.get("steps"), list) or not exp["steps"]:
        raise ExperimentError("experiment needs a non-empty 'steps' list")
    exp.setdefault("name", "unnamed")
    exp.setdefault("description", "")
    exp.setdefault("requires", [])
    exp.setdefault("record", {})
    exp.setdefault("on_error", "abort")
    if exp["on_error"] not in ("abort", "continue"):
        raise ExperimentError("on_error must be 'abort' or 'continue'")
    return exp


def flatten_steps(steps: List[Any], path: str = "") -> List[dict]:
    """Expand ``repeat`` blocks into a flat list of executable steps."""
    out: List[dict] = []
    for i, step in enumerate(steps):
        where = f"{path}{i + 1}"
        if not isinstance(step, dict):
            raise ExperimentError(f"step {where}: must be a mapping")
        if "repeat" in step:
            n = int(step["repeat"])
            if n < 0 or not isinstance(step.get("steps"), list):
                raise ExperimentError(f"step {where}: repeat needs a count >= 0 and a 'steps' list")
            for k in range(n):
                out += flatten_steps(step["steps"], f"{where}.r{k + 1}.")
        elif "do" in step:
            args = step.get("with") or {}
            if not isinstance(args, dict):
                raise ExperimentError(f"step {where}: 'with' must be a mapping")
            out.append({"id": where, "do": str(step["do"]), "with": args,
                        "name": step.get("name", step["do"]),
                        "timeout": float(step.get("timeout", 300))})
        else:
            raise ExperimentError(f"step {where}: needs 'do' or 'repeat'")
        if len(out) > MAX_STEPS:
            raise ExperimentError(f"too many steps (> {MAX_STEPS})")
    return out


def validate(exp: dict, modules: Dict[str, Module]) -> List[dict]:
    steps = flatten_steps(exp["steps"])
    for req in exp["requires"]:
        if req not in modules:
            raise ExperimentError(f"requires module '{req}' which is not enabled")
    for s in steps:
        if s["do"] in BUILTINS:
            continue
        if "." not in s["do"]:
            raise ExperimentError(f"step {s['id']}: '{s['do']}' must be <module>.<action> or a builtin")
        mod, action = s["do"].split(".", 1)
        if mod not in modules:
            raise ExperimentError(f"step {s['id']}: unknown module '{mod}'")
        if action not in {a.name for a in modules[mod].actions()}:
            raise ExperimentError(f"step {s['id']}: module '{mod}' has no action '{action}'")
    return steps


class ExperimentRunner:
    def __init__(self, modules: Dict[str, Module], events: EventBus, experiments_dir: str,
                 runs_dir: str, versions: Optional[dict] = None,
                 on_abort: Optional[Callable[[], Any]] = None) -> None:
        self.modules = modules
        self.events = events
        self.experiments_dir = experiments_dir
        self.runs_dir = runs_dir
        self.versions = versions or {}
        self.on_abort = on_abort
        self._task: Optional[asyncio.Task] = None
        self._abort = False
        self.state: Dict[str, Any] = {"running": False}
        os.makedirs(runs_dir, exist_ok=True)
        self._mark_interrupted_runs()

    def _mark_interrupted_runs(self) -> None:
        """Runs still marked 'running' at startup were cut off by a backend restart/crash."""
        for d in os.listdir(self.runs_dir):
            meta_path = os.path.join(self.runs_dir, d, "meta.json")
            try:
                with open(meta_path, "r", encoding="utf-8") as f:
                    meta = json.load(f)
                if meta.get("status") == "running":
                    meta["status"] = "interrupted"
                    meta["error"] = "backend stopped while the run was in progress"
                    with open(meta_path, "w", encoding="utf-8") as f:
                        json.dump(meta, f, indent=2)
            except (OSError, ValueError):
                continue

    # ------------------------------------------------------------- experiment files
    def list_experiments(self) -> List[dict]:
        out = []
        if not os.path.isdir(self.experiments_dir):
            return out
        for fn in sorted(os.listdir(self.experiments_dir)):
            if not fn.endswith((".yaml", ".yml")):
                continue
            item = {"id": fn, "name": fn, "description": "", "valid": True, "error": ""}
            try:
                exp = load_experiment_text(self.read_experiment(fn))
                item.update(name=exp["name"], description=exp["description"],
                            requires=exp["requires"], steps=len(validate(exp, self.modules)))
            except ExperimentError as exc:
                item.update(valid=False, error=str(exc))
            out.append(item)
        return out

    def _exp_path(self, exp_id: str) -> str:
        if os.path.basename(exp_id) != exp_id or not exp_id.endswith((".yaml", ".yml")):
            raise ExperimentError("invalid experiment id")
        return os.path.join(self.experiments_dir, exp_id)

    def read_experiment(self, exp_id: str) -> str:
        path = self._exp_path(exp_id)
        if not os.path.isfile(path):
            raise ExperimentError(f"experiment '{exp_id}' not found")
        with open(path, "r", encoding="utf-8") as f:
            return f.read()

    def save_experiment(self, exp_id: str, text: str) -> None:
        validate(load_experiment_text(text), self.modules)
        os.makedirs(self.experiments_dir, exist_ok=True)
        with open(self._exp_path(exp_id), "w", encoding="utf-8") as f:
            f.write(text)

    # ------------------------------------------------------------- runs
    def list_runs(self) -> List[dict]:
        out = []
        for d in sorted(os.listdir(self.runs_dir), reverse=True):
            meta_path = os.path.join(self.runs_dir, d, "meta.json")
            if os.path.isfile(meta_path):
                try:
                    with open(meta_path, "r", encoding="utf-8") as f:
                        meta = json.load(f)
                    meta.pop("steps", None)
                    out.append(meta)
                except (OSError, ValueError):
                    pass
        return out

    def run_dir(self, run_id: str) -> str:
        if os.path.basename(run_id) != run_id:
            raise ExperimentError("invalid run id")
        path = os.path.join(self.runs_dir, run_id)
        if not os.path.isdir(path):
            raise ExperimentError(f"run '{run_id}' not found")
        return path

    def start(self, exp_id: Optional[str] = None, text: Optional[str] = None) -> str:
        if self._task and not self._task.done():
            raise ExperimentError("an experiment is already running")
        if text is None:
            text = self.read_experiment(exp_id or "")
        exp = load_experiment_text(text)
        steps = validate(exp, self.modules)
        not_ready = [m for m in exp["requires"] if not self.modules[m].status()["ready"]]
        if not_ready:
            raise ExperimentError(f"required module(s) not ready: {not_ready}")
        run_id = f"{datetime.now().strftime('%Y%m%d-%H%M%S')}_{slugify(exp['name'])}"
        path = os.path.join(self.runs_dir, run_id)
        os.makedirs(path, exist_ok=False)
        with open(os.path.join(path, "experiment.yaml"), "w", encoding="utf-8") as f:
            f.write(text)
        self._abort = False
        self._task = asyncio.get_running_loop().create_task(
            self._run(run_id, path, exp, steps, exp_id or "(inline)"))
        return run_id

    async def abort(self) -> None:
        if self._task and not self._task.done():
            self._abort = True
            self.events.emit("runner", "abort requested", "warn")
            self._task.cancel()

    async def _run(self, run_id: str, path: str, exp: dict, steps: List[dict], exp_id: str) -> None:
        rate = float(exp["record"].get("rate_hz", 10))
        meta: Dict[str, Any] = {
            "run_id": run_id, "experiment_id": exp_id, "name": exp["name"],
            "description": exp["description"], "status": "running",
            "started_at": time.time(), "ended_at": None, "host": socket.gethostname(),
            "versions": self.versions, "record_rate_hz": rate, "total_steps": len(steps),
            "steps": [],
        }
        self.state = {"running": True, "run_id": run_id, "name": exp["name"], "step": 0,
                      "total_steps": len(steps), "current": "", "status": "running"}
        events_f = open(os.path.join(path, "events.jsonl"), "w", encoding="utf-8")
        unsubscribe = self.events.subscribe(lambda e: events_f.write(json.dumps(e) + "\n"))
        current = {"step": 0, "id": ""}
        record_modules = exp["record"].get("modules") or exp["requires"] or list(self.modules)
        meta["recorded_modules"] = record_modules
        recorder = asyncio.get_running_loop().create_task(
            self._record(os.path.join(path, "telemetry.csv"), rate, current, record_modules))

        def save_meta() -> None:
            with open(os.path.join(path, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(meta, f, indent=2)

        save_meta()
        self.events.emit("runner", f"run started: {exp['name']} ({len(steps)} steps)",
                         data={"run_id": run_id})
        try:
            for idx, step in enumerate(steps, start=1):
                current.update(step=idx, id=step["id"])
                self.state.update(step=idx, current=f"{step['id']}: {step['name']}")
                rec = {"index": idx, "id": step["id"], "do": step["do"], "with": step["with"],
                       "started_at": time.time()}
                self.events.emit("runner", f"step {idx}/{len(steps)} [{step['id']}] {step['do']}",
                                 data={"step": idx, "args": step["with"]})
                try:
                    rec["result"] = await asyncio.wait_for(self._exec(step), step["timeout"])
                    rec["ok"] = True
                except asyncio.CancelledError:
                    rec.update(ok=False, error="aborted")
                    meta["steps"].append(rec)
                    raise
                except Exception as exc:
                    rec.update(ok=False, error=f"{type(exc).__name__}: {exc}")
                    self.events.emit("runner", f"step {idx} failed: {exc}", "error")
                    if exp["on_error"] == "abort":
                        meta["steps"].append(rec)
                        meta["status"] = "failed"
                        meta["error"] = rec["error"]
                        break
                finally:
                    rec["ended_at"] = time.time()
                if rec not in meta["steps"]:
                    meta["steps"].append(rec)
                save_meta()
            else:
                failures = [s for s in meta["steps"] if not s.get("ok")]
                meta["status"] = "completed_with_errors" if failures else "completed"
        except asyncio.CancelledError:
            meta["status"] = "aborted"
            if self.on_abort:
                try:
                    await self.on_abort()
                except Exception:
                    pass
        finally:
            recorder.cancel()
            try:
                await recorder
            except (asyncio.CancelledError, Exception):
                pass
            meta["ended_at"] = time.time()
            meta["duration_s"] = round(meta["ended_at"] - meta["started_at"], 3)
            save_meta()
            self.events.emit("runner", f"run {meta['status']}: {exp['name']}",
                             "info" if meta["status"] == "completed" else "warn",
                             data={"run_id": run_id, "status": meta["status"]})
            unsubscribe()
            events_f.close()
            self.state = {"running": False, "last_run_id": run_id, "last_status": meta["status"]}

    async def _exec(self, step: dict) -> Any:
        do, args = step["do"], step["with"]
        if do == "wait":
            await asyncio.sleep(float(args.get("seconds", 1.0)))
            return {"waited_s": float(args.get("seconds", 1.0))}
        if do == "mark":
            self.events.emit("runner", f"MARK {args.get('label', '')}", data={"mark": args.get("label", "")})
            return {"label": args.get("label", "")}
        if do == "log":
            self.events.emit("runner", str(args.get("message", "")))
            return {}
        mod, action = do.split(".", 1)
        return await self.modules[mod].execute(action, args)

    async def _record(self, csv_path: str, rate_hz: float, current: dict,
                      module_names: List[str]) -> None:
        period = 1.0 / max(0.1, min(rate_hz, 200.0))
        t0 = time.time()
        columns: Optional[List[str]] = None
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            while True:
                row: Dict[str, Any] = {}
                for mname in module_names:
                    m = self.modules.get(mname)
                    if m is None:
                        continue
                    for k, v in m.telemetry().items():
                        row[f"{mname}.{k}"] = v
                if columns is None:
                    columns = sorted(row)
                    writer.writerow(["t", "wall_time", "step", "step_id"] + columns)
                writer.writerow([round(time.time() - t0, 4), round(time.time(), 4),
                                 current["step"], current["id"]] +
                                [row.get(c, "") for c in columns])
                f.flush()
                await asyncio.sleep(period)
