"""Small in-process event bus: modules, the experiment runner and the API publish
human-readable events here; the web UI receives them live over the WebSocket."""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable, Deque, Dict, List, Optional

Listener = Callable[[dict], None]


class EventBus:
    def __init__(self, history: int = 500) -> None:
        self._history: Deque[dict] = deque(maxlen=history)
        self._listeners: List[Listener] = []
        self._lock = threading.Lock()
        self._seq = 0

    def emit(self, source: str, message: str, level: str = "info",
             data: Optional[Dict] = None) -> dict:
        with self._lock:
            self._seq += 1
            event = {
                "seq": self._seq,
                "t": time.time(),
                "source": source,
                "level": level,
                "message": message,
                "data": data or {},
            }
            self._history.append(event)
            listeners = list(self._listeners)
        for listener in listeners:
            try:
                listener(event)
            except Exception:  # a broken listener must never break the emitter
                pass
        return event

    def subscribe(self, listener: Listener) -> Callable[[], None]:
        with self._lock:
            self._listeners.append(listener)

        def unsubscribe() -> None:
            with self._lock:
                if listener in self._listeners:
                    self._listeners.remove(listener)

        return unsubscribe

    def history(self, limit: int = 200) -> List[dict]:
        with self._lock:
            return list(self._history)[-limit:]
