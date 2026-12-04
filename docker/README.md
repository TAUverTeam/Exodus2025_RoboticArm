# Docker: arm simulation + lab UI

One command brings up the arm in simulation together with the lab UI, on any Linux PC or on
Windows (WSL2), without installing ROS:

```bash
docker compose up --build        # first time: builds the image from this repo (~10 min)
```

Then open **http://localhost:5871** and press **Start arm simulation** (Arm tab or System tab).
RViz opens as a window if a display is available.

> **Simulation only.** The container has no devices, no privileged mode and no CAN / USB access.
> It always runs the arm with `use_fake_hardware:=true`.

## What is inside

`docker/Dockerfile` builds one image from **this repository**:

1. `osrf/ros:humble-desktop` (Ubuntu 22.04 + ROS 2 Humble + RViz).
2. `rosdep install` for every `package.xml` in `src/` (MoveIt, ros2_control, controllers,
   `ros-humble-dynamixel-sdk`, ...).
3. `colcon build` of all packages in `src/`, except `arm_vision` (ZED SDK + YOLO need the camera
   and a GPU; handled separately).

`compose.yaml` runs one container, `lab`. Its main process is the lab UI
([src/arm_lab_ui](../src/arm_lab_ui/README.md)). The lab UI starts the team's
`moveit.launch.py` (ros2_control with fake hardware, controllers, move_group,
robot_state_publisher, optionally RViz) when you press Start, and stops it again on Stop or when
the container exits.

## Requirements

- **Linux** with Docker Engine + the compose plugin, or **Windows 11 + WSL2** with Docker
  (Docker Desktop with the WSL2 backend, or Docker Engine inside WSL). Run the commands from a
  WSL shell.
- Not supported yet: **macOS** and Apple-Silicon machines. The image is amd64 only, and
  `network_mode: host` and X11 do not work the same way on Docker Desktop for Mac.
- About 4 GB of disk for the image.

## Everyday commands (from the repository root)

```bash
docker compose up -d                     # start (in the background)
docker compose logs -f                   # follow the lab UI's log
docker compose down                      # stop everything

docker compose pull && docker compose up -d   # use the image CI published from main (no build)
docker compose up -d --build                  # rebuild after changing code
LAB_UI_AUTOSTART=arm_sim docker compose up -d # start the arm simulation immediately
LAB_UI_RVIZ=0 docker compose up -d            # never open RViz
```

`docker compose pull` gets the image of the latest `main`. When you work on a branch, build
your own (`--build`).

| Setting (environment variable) | Default | |
|---|---|---|
| `ROS_DOMAIN_ID` | `42` | Keeps the simulation separate from other ROS machines. Do not use 10 (the real rover). |
| `LAB_UI_PORT` | `5871` | Web UI port |
| `LAB_UI_AUTOSTART` | (empty) | `arm_sim` = start the arm when the container starts |
| `LAB_UI_RVIZ` | `auto` | `auto` = RViz if a display is available; `1` / `0` to force |

Experiments are read from `src/arm_lab_ui/experiments/` (mounted, so edits apply without a
rebuild). Recorded runs go to `./lab_runs/` (git-ignored).

## RViz (X11)

RViz runs inside the container and draws on your screen through X11:

- **Windows 11 (WSLg)**: works out of the box.
- **Linux desktop**: allow local containers to use your display once per login:
  `xhost +local:root`.
- **No display** (SSH, CI): leave it; the arm runs headless and the lab UI's 2-D arm view still works.

RViz uses `src/arm_lab_ui/config/arm.rviz`: the MoveIt MotionPlanning display, plus a green
"ghost" of the target you previewed in the lab UI.

## Using ROS tools with the simulation

The container uses host networking, so ROS 2 tools see the simulation, from the host (with
ROS 2 Humble and the same `ROS_DOMAIN_ID=42`) or inside the container:

```bash
docker compose exec lab bash
ros2 topic echo /joint_states
ros2 control list_controllers
```

## Developing

```bash
docker compose -f compose.yaml -f compose.dev.yaml up
```

This mounts `src/` into the container, so Python, launch, config and web changes apply after a
restart (`docker compose restart lab`, or Stop / Start in the System tab). New files or C++
changes need a rebuild inside the container:

```bash
docker compose exec lab bash -lc "cd /ws && colcon build --symlink-install --packages-skip arm_vision"
```

## Tests and CI

```bash
docker/unit_tests.sh       # lab UI unit tests inside the image
docker/smoke_test.sh       # end to end against a running stack: starts the arm through the
                           # lab UI, moves it, gripper, limits, an experiment, STOP, stop/restart
```

`.github/workflows/arm-lab.yml` runs the same on every pull request: build the image, unit tests,
start the stack headless, smoke test. On `main`, it then publishes the image to
`ghcr.io/tauverteam/exodus2025_roboticarm/arm-lab` (`latest` and `sha-<commit>`).
An organisation admin may need to make that package public once (GitHub → TAUverTeam →
Packages → arm-lab → Package settings) so `docker compose pull` works without logging in.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `$'\r': command not found` in a script | The file was checked out with Windows line endings. `.gitattributes` prevents this for new clones; for an existing clone run `git rm --cached -r . && git reset --hard`. |
| Port 5871 already in use | `LAB_UI_PORT=5872 docker compose up -d` |
| RViz does not open on Linux | `xhost +local:root`, check `echo $DISPLAY`, then Restart in the System tab |
| Closed the RViz window | System tab → RViz → Start (opens RViz on its own; the arm keeps running) |
| Arm stays "unavailable" | System tab → arm_sim log. The first start takes ~15 s. |
| Another ROS machine's topics show up | Use a different `ROS_DOMAIN_ID` |
