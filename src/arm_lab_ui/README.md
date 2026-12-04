# arm_lab_ui

A **lab UI** for running and recording experiments on the arm, in simulation. It is a web page
(port **5871**) backed by a small ROS 2 + FastAPI server. It is *not* the operator GUI for the rover.

> **Simulation only.** This package has only been used with `use_fake_hardware:=true`
> (fake CubeMars motors + mock gripper). Real hardware is a separate, later step.

## What it does

- **System tab**: starts / stops the arm team's own launch file
  (`arm_moveit_config/launch/moveit.launch.py use_fake_hardware:=true`), optionally with RViz,
  and shows its live log. Nothing runs until you press **Start** (or set `LAB_UI_AUTOSTART`).
  A separate **RViz** entry opens RViz on its own (e.g. after closing its window), with the same
  robot model parameters `moveit.launch.py` gives RViz (`launch/rviz.launch.py`).
- **Arm tab**: one slider per joint (absolute target, degrees or radians), Plan & Execute or
  Preview (plan only: a green ghost in RViz and a dashed outline in the 2-D arm view), named poses
  from the SRDF, the gripper (percent open), live joint charts.
  Every motion goes through MoveIt (`/move_action`), so collisions and limits are checked.
- **Experiments tab**: YAML experiments (sequences of actions, repeats, waits, marks) that are
  validated before they start and recorded to disk (`telemetry.csv`, `events.jsonl`, `meta.json`).
- **Runs tab**: browse recorded runs and download their files.
- **STOP** (or Esc): cancels the current motion and any running experiment. It does not kill the
  launched processes (use Stop in the System tab for that).

## Run it

With Docker (recommended), from the repository root: see [docker/README.md](../../docker/README.md).

```bash
docker compose up --build        # then open http://localhost:5871 and press "Start arm simulation"
```

Without Docker (ROS 2 Humble installed, workspace built and sourced):

```bash
pip3 install -r docker/requirements.txt
ros2 run arm_lab_ui lab_ui                       # or: ros2 launch arm_lab_ui lab_ui.launch.py
LAB_UI_AUTOSTART=arm_sim ros2 run arm_lab_ui lab_ui   # also start the arm simulation immediately
```

## Where its data comes from

The lab UI does not keep its own copy of the robot. It reads the arm team's files:

| What | Source |
|---|---|
| Arm joints, gripper joint, controller action names | `arm_moveit_config/config/moveit_controllers.yaml` |
| Named poses (`home`) and gripper open / close | SRDF `group_state`s in `arm_moveit_config/config/Arm_MoveIt_Assembly.SLDASM.srdf` |
| Joint limits, kinematic chain (2-D arm view) | `/robot_description` (the URDF, published by `robot_state_publisher`) |
| How to start the arm | `config/lab_ui.yaml` → launcher profile `arm_sim` (runs `moveit.launch.py`) |

`config/lab_ui.yaml` only holds UI settings: port, joint display names, default speed, the launch
profiles, and which modules are enabled.

## Configuration

`config/lab_ui.yaml`, overridable with environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `LAB_UI_PORT` | `5871` | Web UI / API port |
| `LAB_UI_AUTOSTART` | (empty) | Comma-separated launch profiles to start at boot, e.g. `arm_sim` |
| `LAB_UI_RVIZ` | `auto` | `1` / `0` / `auto` (= open RViz if an X11 display is available) |
| `LAB_UI_EXPERIMENTS_DIR` | package `share/experiments` | Folder with experiment YAML files |
| `LAB_UI_RUNS_DIR` | `~/arm_lab_runs` | Where recorded runs are written |
| `LAB_UI_CONFIG` | package `config/lab_ui.yaml` | Use another config file |
| `ROS_DOMAIN_ID` | (ROS default) | Docker uses 42. Never 10: that is the real rover's domain |

## Gripper

- Open / close are the SRDF states `open` (0.08) and `close` (0.0); the slider is 0 % = closed,
  100 % = open.
- **Note:** in the current URDF, increasing `Finger_Left_Joint` moves the fingers *together*
  (0.0 shows a ~93 mm gap and the fingers overlap past ~0.047), while the SRDF and the Dynamixel
  mapping in `arm.ros2_control.xacro` treat 0.0 as closed. So in RViz, "open" currently looks
  closed and vice versa. The lab UI follows the SRDF; the model needs a decision by the arm team.
- **Finger gap in mm and gripper heads** are not shown yet, because the URDF can't provide them
  today. The **head** dropdown is there but disabled. The mechanical team designed two end
  effectors (science gripper, maintenance/probe), swapped with screws. The natural place for them
  is the URDF, proposed as:
  - one xacro per end effector in `arm_description/urdf/`, selected by an `end_effector` xacro /
    launch argument. The finger joints, limits, direction, collision geometry and the Dynamixel
    mapping then all belong to the head;
  - fixed fingertip frames on each finger. The finger gap is then computed from the model (forward
    kinematics), with no separate calibration file.

  Swapping a head then means relaunching the arm with another argument (the dropdown will do
  that), the same as unscrewing it on the real arm.

## Known limitations

- MoveIt (with the team's planning pipeline) does not execute joint changes below **0.001 rad
  (~0.057°)**: its time parameterization merges such tiny steps, so nothing moves. The UI warns.
  Targets otherwise land within ~0.005° (goal tolerance 1e-4 rad, the MoveIt client default).
- Goals are joint-space only. The arm has 5 DOF, so arbitrary 6-D pose goals mostly fail with the
  KDL solver.
- The drill module is included but **off** (`drill.enabled: false`): the drill and its ROS bridge
  live in a separate repository.

## Experiments

Experiment files are YAML (examples in `experiments/`):

```yaml
name: Arm repeatability
requires: [arm]                 # modules that must be ready
record: {rate_hz: 50}           # telemetry sampling rate
on_error: abort                 # abort | continue
steps:
  - do: arm.move_named
    with: {name: home}
  - repeat: 3
    steps:
      - do: arm.move_joints
        with: {positions: {Joint_1: 0.8, Joint_2: 0.4}, velocity_scaling: 0.6}
      - do: wait
        with: {seconds: 1.0}
      - do: mark
        with: {label: at-target}
```

Steps are `<module>.<action>` (see "All arm actions" in the Arm tab or `GET /api/system`) or the
built-ins `wait {seconds}`, `mark {label}`, `log {message}`. Angles are in radians.

Each run writes `<runs_dir>/<YYYYmmdd-HHMMSS>_<name>/`: `experiment.yaml` (exactly what ran),
`meta.json` (status, timing, per-step results, image / commit SHA), `events.jsonl`, and
`telemetry.csv` (`t`, `step`, then `arm.Joint_1.pos`, `arm.Joint_1.vel`, ..., `arm.gripper.opening_pct`).

## HTTP API (for scripts)

| Method | Path | |
|---|---|---|
| GET | `/api/health` | `{"ok": true, "modules": {"arm": "ready", ...}}` |
| GET | `/api/system` | Modules, their description and actions (with parameter schemas) |
| GET | `/api/state` | Status + telemetry of every module, experiment runner state |
| POST | `/api/modules/<module>/actions/<action>` | Run an action, JSON body = parameters |
| POST | `/api/stop` | STOP everything |
| GET / POST | `/api/experiments`, `/api/experiments/<file>/run` | List / start experiments |
| GET | `/api/runs`, `/api/runs/<id>`, `/api/runs/<id>/files/<name>` | Recorded runs |
| WS | `/ws` | Live state (10 Hz) and events |

Example: `curl -X POST localhost:5871/api/modules/arm/actions/move_named -H 'content-type: application/json' -d '{"name":"home"}'`

## Code layout and adding a module

```
arm_lab_ui/
  main.py            entry point: loads config, modules, starts the web server
  api.py             REST + WebSocket API
  experiments.py     experiment validation, runner and recorder
  modules/base.py    the module contract: describe / actions / execute / status / telemetry / stop
  modules/arm.py     arm + gripper via MoveIt and ros2_control
  modules/launcher.py  starts / stops launch profiles (System tab)
  modules/drill.py   drill (off by default)
  web/               the UI (plain HTML/JS/CSS, no build step)
config/lab_ui.yaml, config/arm.rviz, experiments/*.yaml, test/
```

A new subsystem = a subclass of `modules.base.Module`, registered in `modules/__init__.py` and
enabled in `config/lab_ui.yaml`. It gets a tab (generic forms for its actions), STOP handling,
recording, and experiment support automatically.

Tests: `docker/unit_tests.sh` (unit) and `docker/smoke_test.sh` (end to end, needs the stack up).
