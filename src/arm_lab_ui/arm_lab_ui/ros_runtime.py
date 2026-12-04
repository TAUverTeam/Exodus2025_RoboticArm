"""Glue between rclpy (runs in a background thread) and asyncio (FastAPI / runner).

All ROS callbacks run on the executor thread. Async code awaits ROS futures with
:func:`await_ros_future`, which hands the result back to the asyncio loop thread-safely.
"""

from __future__ import annotations

import asyncio
import threading
from typing import Any, Optional

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class RosRuntime:
    """Owns the rclpy context, one node and a multi-threaded executor thread."""

    def __init__(self, node_name: str = "arm_lab_ui") -> None:
        if not rclpy.ok():
            rclpy.init()
        self.node: Node = Node(node_name)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._spin, name="ros-executor", daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # shutdown races are fine
            pass

    def shutdown(self) -> None:
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


async def await_ros_future(future: Any, timeout: Optional[float] = None) -> Any:
    """Await an ``rclpy.task.Future`` from asyncio code."""
    loop = asyncio.get_running_loop()
    aio_future: asyncio.Future = loop.create_future()

    def _done(f: Any) -> None:
        def _set() -> None:
            if aio_future.done():
                return
            exc = f.exception()
            if exc is not None:
                aio_future.set_exception(exc)
            else:
                aio_future.set_result(f.result())
        loop.call_soon_threadsafe(_set)

    future.add_done_callback(_done)
    if future.done():
        _done(future)
    return await asyncio.wait_for(aio_future, timeout)


def ros_time_to_float(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9
