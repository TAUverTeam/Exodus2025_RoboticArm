"""HTTP + WebSocket API (FastAPI) and static web UI.

REST (JSON):
  GET  /api/system                         modules (describe + status + actions), runner state
  POST /api/modules/{m}/actions/{a}        run a module action (body = args object)
  POST /api/stop                           STOP everything (all modules + abort experiment)
  GET  /api/events?limit=N                 recent events
  GET  /api/experiments                    list experiment files
  GET  /api/experiments/{id}               YAML text
  PUT  /api/experiments/{id}               save YAML text (validated)
  POST /api/experiments/{id}/run           start a run
  POST /api/experiments/validate           validate YAML text without running
  POST /api/runs/abort                     abort the active run
  GET  /api/runs                           list past runs
  GET  /api/runs/{run_id}                  run metadata (incl. per-step results)
  GET  /api/runs/{run_id}/files/{name}     download experiment.yaml / meta.json / events.jsonl / telemetry.csv
WebSocket:
  /ws  pushes {"type":"state",...} at ~10 Hz and {"type":"event",...} as they happen
"""

from __future__ import annotations

import asyncio
import os
import time
from typing import Any, Dict

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles

from .events import EventBus
from .experiments import ExperimentError, ExperimentRunner, flatten_steps, load_experiment_text, validate
from .modules.base import Module, ModuleError

RUN_FILES = {"experiment.yaml", "meta.json", "events.jsonl", "telemetry.csv"}


def create_app(modules: Dict[str, Module], events: EventBus, runner: ExperimentRunner,
               web_dir: str, info: Dict[str, Any]) -> FastAPI:
    app = FastAPI(title="Arm Lab UI", version=info.get("version", "0"))

    @app.middleware("http")
    async def no_cache_ui(request, call_next):  # always serve the latest UI after an update
        response = await call_next(request)
        if not request.url.path.startswith("/api"):
            response.headers["Cache-Control"] = "no-cache"
        return response

    def module_or_404(name: str) -> Module:
        if name not in modules:
            raise HTTPException(404, f"no module '{name}'")
        return modules[name]

    async def stop_all() -> None:
        await asyncio.gather(*(m.stop() for m in modules.values()), return_exceptions=True)

    def snapshot() -> dict:
        return {
            "t": time.time(),
            "modules": {n: {"status": m.status(), "telemetry": m.telemetry()} for n, m in modules.items()},
            "runner": runner.state,
        }

    @app.get("/api/system")
    def system() -> dict:
        return {
            "info": info,
            "modules": {
                n: {"type": m.type_name, "describe": m.describe(), "status": m.status(),
                    "actions": [a.to_dict() for a in m.actions()]}
                for n, m in modules.items()
            },
            "runner": runner.state,
        }

    @app.get("/api/health")
    def health() -> dict:
        return {"ok": True, "modules": {n: m.status()["state"] for n, m in modules.items()}}

    @app.get("/api/state")
    def state() -> dict:
        """Same snapshot the WebSocket streams: status + telemetry of every module + runner."""
        return snapshot()

    @app.post("/api/modules/{name}/actions/{action}")
    async def run_action(name: str, action: str, args: Dict[str, Any] = Body(default={})) -> dict:
        m = module_or_404(name)
        if runner.state.get("running") and action != "stop":
            raise HTTPException(409, "an experiment is running; abort it first")
        try:
            return {"ok": True, "result": await m.execute(action, args or {})}
        except ModuleError as exc:
            raise HTTPException(400, str(exc))
        except Exception as exc:  # unexpected: report it instead of a bare 500
            events.emit(name, f"{action} crashed: {type(exc).__name__}: {exc}", "error")
            raise HTTPException(500, f"{type(exc).__name__}: {exc}")

    @app.post("/api/stop")
    async def stop() -> dict:
        events.emit("api", "STOP pressed", "warn")
        await runner.abort()
        await stop_all()
        return {"ok": True}

    @app.get("/api/events")
    def get_events(limit: int = 200) -> list:
        return events.history(limit)

    @app.get("/api/experiments")
    def list_experiments() -> list:
        return runner.list_experiments()

    @app.get("/api/experiments/{exp_id}", response_class=PlainTextResponse)
    def get_experiment(exp_id: str) -> str:
        try:
            return runner.read_experiment(exp_id)
        except ExperimentError as exc:
            raise HTTPException(404, str(exc))

    @app.put("/api/experiments/{exp_id}")
    def put_experiment(exp_id: str, text: str = Body(..., media_type="text/plain")) -> dict:
        try:
            runner.save_experiment(exp_id, text)
        except ExperimentError as exc:
            raise HTTPException(400, str(exc))
        return {"ok": True}

    @app.post("/api/experiments/validate")
    def validate_experiment(text: str = Body(..., media_type="text/plain")) -> dict:
        try:
            exp = load_experiment_text(text)
            steps = validate(exp, modules)
            return {"ok": True, "name": exp["name"], "steps": steps}
        except ExperimentError as exc:
            return {"ok": False, "error": str(exc)}

    @app.post("/api/experiments/{exp_id}/run")
    async def run_experiment(exp_id: str) -> dict:
        try:
            return {"ok": True, "run_id": runner.start(exp_id=exp_id)}
        except ExperimentError as exc:
            raise HTTPException(400, str(exc))

    @app.post("/api/runs/abort")
    async def abort_run() -> dict:
        await runner.abort()
        return {"ok": True}

    @app.get("/api/runs")
    def list_runs() -> list:
        return runner.list_runs()

    @app.get("/api/runs/{run_id}")
    def get_run(run_id: str) -> Any:
        try:
            return FileResponse(os.path.join(runner.run_dir(run_id), "meta.json"))
        except ExperimentError as exc:
            raise HTTPException(404, str(exc))

    @app.get("/api/runs/{run_id}/files/{fname}")
    def get_run_file(run_id: str, fname: str) -> Any:
        if fname not in RUN_FILES:
            raise HTTPException(404, "unknown file")
        try:
            path = os.path.join(runner.run_dir(run_id), fname)
        except ExperimentError as exc:
            raise HTTPException(404, str(exc))
        if not os.path.isfile(path):
            raise HTTPException(404, "file not found")
        return FileResponse(path, filename=f"{run_id}_{fname}")

    @app.websocket("/ws")
    async def ws(websocket: WebSocket) -> None:
        await websocket.accept()
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue(maxsize=1000)

        def on_event(e: dict) -> None:
            loop.call_soon_threadsafe(lambda: queue.full() or queue.put_nowait(e))

        unsubscribe = events.subscribe(on_event)
        try:
            await websocket.send_json({"type": "events", "events": events.history(100)})
            while True:
                await websocket.send_json({"type": "state", **snapshot()})
                deadline = loop.time() + 0.1
                while True:
                    timeout = deadline - loop.time()
                    if timeout <= 0:
                        break
                    try:
                        e = await asyncio.wait_for(queue.get(), timeout)
                    except asyncio.TimeoutError:
                        break
                    await websocket.send_json({"type": "event", "event": e})
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            unsubscribe()

    # follow_symlink: colcon --symlink-install installs the web files as symlinks
    app.mount("/", StaticFiles(directory=web_dir, html=True, follow_symlink=True), name="web")
    return app


__all__ = ["create_app", "flatten_steps"]
