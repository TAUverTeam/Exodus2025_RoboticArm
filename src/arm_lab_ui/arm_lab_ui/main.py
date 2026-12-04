"""Entry point: ``ros2 run arm_lab_ui lab_ui [--config FILE]``.

Configuration precedence: CLI flags > environment variables > YAML config file.
  LAB_UI_CONFIG, LAB_UI_HOST, LAB_UI_PORT, LAB_UI_EXPERIMENTS_DIR, LAB_UI_RUNS_DIR,
  LAB_UI_AUTOSTART (comma-separated launch profiles), LAB_UI_RVIZ (1/0), LAB_UI_SIM (1/0)
"""

from __future__ import annotations

import argparse
import os
import sys

import uvicorn
import yaml
from ament_index_python.packages import get_package_share_directory

from . import __version__
from .api import create_app
from .events import EventBus
from .experiments import ExperimentRunner
from .modules import load_module_class
from .ros_runtime import RosRuntime


def _versions() -> dict:
    return {
        "arm_lab_ui": __version__,
        "ros_distro": os.environ.get("ROS_DISTRO", ""),
        "repo_sha": os.environ.get("LAB_UI_GIT_SHA", "unknown"),   # set by the Docker build
        "image": os.environ.get("LAB_UI_IMAGE", "local"),
    }


def main(argv=None) -> None:
    share = get_package_share_directory("arm_lab_ui")
    parser = argparse.ArgumentParser(description="Arm lab UI backend")
    parser.add_argument("--config", default=os.environ.get(
        "LAB_UI_CONFIG", os.path.join(share, "config", "lab_ui.yaml")))
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    args, _ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])

    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    host = args.host or os.environ.get("LAB_UI_HOST") or cfg.get("host", "0.0.0.0")
    port = int(args.port or os.environ.get("LAB_UI_PORT") or cfg.get("port", 5871))
    experiments_dir = (os.environ.get("LAB_UI_EXPERIMENTS_DIR") or cfg.get("experiments_dir")
                       or os.path.join(share, "experiments"))
    runs_dir = (os.environ.get("LAB_UI_RUNS_DIR") or cfg.get("runs_dir")
                or os.path.join(os.path.expanduser("~"), "arm_lab_runs"))

    events = EventBus()
    ros = RosRuntime("arm_lab_ui")
    modules = {}
    for name, mcfg in (cfg.get("modules") or {}).items():
        if not mcfg or not mcfg.get("enabled", True):
            continue
        try:
            cls = load_module_class(mcfg.get("type", name))
        except Exception as exc:  # missing ROS interfaces etc. must not kill other modules
            events.emit("system", f"module '{name}' disabled: {exc}", "error")
            ros.node.get_logger().error(f"module '{name}' disabled: {exc}")
            continue
        module = cls(name, ros.node, events, mcfg.get("params") or {})
        module.start()
        modules[name] = module
        events.emit("system", f"module '{name}' ({module.type_name}) loaded")
    ros.start()

    async def stop_all() -> None:
        for m in modules.values():
            await m.stop()

    runner = ExperimentRunner(modules, events, experiments_dir, runs_dir, _versions(), stop_all)
    info = {"version": __version__, "versions": _versions(), "port": port,
            "sim": os.environ.get("LAB_UI_SIM", "true").lower() in ("1", "true", "yes"),
            "experiments_dir": experiments_dir, "runs_dir": runs_dir}
    app = create_app(modules, events, runner, os.path.join(share, "web"), info)
    ros.node.get_logger().info(f"arm lab UI on http://{host}:{port}")
    events.emit("system", f"arm lab UI {__version__} listening on port {port}")

    try:  # uvicorn installs its own SIGINT/SIGTERM handlers for a graceful shutdown
        uvicorn.run(app, host=host, port=port, log_level="warning")
    except KeyboardInterrupt:
        pass
    finally:
        for m in modules.values():   # e.g. the launcher stops the processes it started
            shutdown = getattr(m, "shutdown", None)
            if shutdown:
                shutdown()
        ros.shutdown()


if __name__ == "__main__":
    main()
