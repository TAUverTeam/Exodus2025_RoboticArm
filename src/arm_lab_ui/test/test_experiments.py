"""Unit tests for the experiment format and runner (no ROS graph needed)."""

import asyncio
import csv
import json
import os

import pytest

from arm_lab_ui.events import EventBus
from arm_lab_ui.experiments import (
    ExperimentError,
    ExperimentRunner,
    flatten_steps,
    load_experiment_text,
    validate,
)
from arm_lab_ui.modules.base import STATE_READY, ActionSpec, Module, ModuleError, Param


class FakeModule(Module):
    """In-memory module: one 'move' action that sets a position."""
    type_name = "fake"

    def __init__(self):
        super().__init__("fake", node=None, events=EventBus())
        self.pos = 0.0
        self.calls = []
        self.stopped = False

    def start(self):
        pass

    def actions(self):
        return [ActionSpec("move", "move to x", {
            "x": Param("number", required=True, minimum=-1.0, maximum=1.0)}),
            ActionSpec("fail", "always fails", {})]

    def status(self):
        return {"state": STATE_READY, "ready": True, "message": "ok", "checks": {}}

    def telemetry(self):
        return {"pos": self.pos}

    async def execute(self, action, args):
        a = self.validate_args(action, args)
        self.calls.append((action, a))
        if action == "fail":
            raise ModuleError("boom")
        await asyncio.sleep(0.01)
        self.pos = a["x"]
        return {"ok": True}

    async def stop(self):
        self.stopped = True


EXP = """
name: Test exp
requires: [fake]
record: {rate_hz: 50}
steps:
  - do: fake.move
    with: {x: 0.5}
  - repeat: 2
    steps:
      - do: fake.move
        with: {x: -0.5}
      - do: wait
        with: {seconds: 0.01}
  - do: mark
    with: {label: end}
"""


def test_flatten_repeat_and_ids():
    steps = flatten_steps(load_experiment_text(EXP)["steps"])
    assert [s["do"] for s in steps] == ["fake.move", "fake.move", "wait", "fake.move", "wait", "mark"]
    assert steps[1]["id"] == "2.r1.1" and steps[4]["id"] == "2.r2.2"


@pytest.mark.parametrize("text,err", [
    ("steps: []", "non-empty"),
    ("name: x\nsteps:\n  - do: nope.move", "unknown module"),
    ("name: x\nsteps:\n  - do: fake.fly", "no action"),
    ("name: x\nsteps:\n  - foo: bar", "needs 'do' or 'repeat'"),
    ("name: x\non_error: maybe\nsteps:\n  - do: wait", "on_error"),
])
def test_validation_errors(text, err):
    with pytest.raises(ExperimentError, match=err):
        validate(load_experiment_text(text), {"fake": FakeModule()})


def test_validate_args_limits_and_unknown():
    m = FakeModule()
    assert m.validate_args("move", {"x": "0.25"}) == {"x": 0.25}
    with pytest.raises(ModuleError, match="max"):
        m.validate_args("move", {"x": 2})
    with pytest.raises(ModuleError, match="missing"):
        m.validate_args("move", {})
    with pytest.raises(ModuleError, match="unknown parameter"):
        m.validate_args("move", {"x": 0, "y": 1})


def _run(runner, **kw):
    async def go():
        run_id = runner.start(**kw)
        await runner._task
        return run_id
    return asyncio.run(go())


def test_runner_records_run(tmp_path):
    mod = FakeModule()
    runner = ExperimentRunner({"fake": mod}, EventBus(), str(tmp_path / "exp"), str(tmp_path / "runs"))
    run_id = _run(runner, text=EXP)
    run_dir = tmp_path / "runs" / run_id
    meta = json.loads((run_dir / "meta.json").read_text())
    assert meta["status"] == "completed" and len(meta["steps"]) == 6
    assert all(s["ok"] for s in meta["steps"])
    assert mod.pos == -0.5 and len(mod.calls) == 3
    rows = list(csv.reader(open(run_dir / "telemetry.csv")))
    assert rows[0][:4] == ["t", "wall_time", "step", "step_id"] and "fake.pos" in rows[0]
    events = [json.loads(l) for l in open(run_dir / "events.jsonl")]
    assert any("MARK end" in e["message"] for e in events)
    assert (run_dir / "experiment.yaml").read_text() == EXP


def test_runner_aborts_on_error(tmp_path):
    exp = "name: f\nsteps:\n  - do: fake.fail\n  - do: fake.move\n    with: {x: 0.1}\n"
    mod = FakeModule()
    runner = ExperimentRunner({"fake": mod}, EventBus(), str(tmp_path), str(tmp_path / "runs"))
    run_id = _run(runner, text=exp)
    meta = json.loads((tmp_path / "runs" / run_id / "meta.json").read_text())
    assert meta["status"] == "failed" and "boom" in meta["error"]
    assert len(mod.calls) == 1  # second step never ran


def test_runner_continue_on_error(tmp_path):
    exp = "name: f\non_error: continue\nsteps:\n  - do: fake.fail\n  - do: fake.move\n    with: {x: 0.1}\n"
    runner = ExperimentRunner({"fake": FakeModule()}, EventBus(), str(tmp_path), str(tmp_path / "runs"))
    run_id = _run(runner, text=exp)
    meta = json.loads((tmp_path / "runs" / run_id / "meta.json").read_text())
    assert meta["status"] == "completed_with_errors" and len(meta["steps"]) == 2


def test_interrupted_runs_are_marked(tmp_path):
    d = tmp_path / "runs" / "old_run"
    d.mkdir(parents=True)
    (d / "meta.json").write_text(json.dumps({"run_id": "old_run", "status": "running"}))
    ExperimentRunner({}, EventBus(), str(tmp_path), str(tmp_path / "runs"))
    assert json.loads((d / "meta.json").read_text())["status"] == "interrupted"


def test_experiment_id_path_traversal_rejected(tmp_path):
    runner = ExperimentRunner({}, EventBus(), str(tmp_path), str(tmp_path / "runs"))
    with pytest.raises(ExperimentError):
        runner.read_experiment("../secret.yaml")
    with pytest.raises(ExperimentError):
        runner.run_dir("../..")


def test_shipped_experiments_parse():
    here = os.path.dirname(__file__)
    candidates = [os.path.abspath(os.path.join(here, "..", "..", "..", "..", "experiments")), "/experiments"]
    exp_dir = next((d for d in candidates if os.path.isdir(d)), None)
    if exp_dir is None:
        pytest.skip("experiments/ not available in this layout")
    for fn in os.listdir(exp_dir):
        if fn.endswith(".yaml"):
            exp = load_experiment_text(open(os.path.join(exp_dir, fn)).read())
            assert flatten_steps(exp["steps"])
