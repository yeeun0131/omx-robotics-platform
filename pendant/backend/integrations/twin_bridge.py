"""Adapter bridging twin_drawing/studio_api.py (Digital Twin + Pen Drawing) into pendant.

Imports StudioManager read-only and feeds live OMX-F joint states from PendantController
into the /events SSE stream.
"""

from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

OMX_ROOT = Path(__file__).resolve().parents[3]
TWIN_DIR = OMX_ROOT / "twin_drawing"
JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1")


class TwinHubAdapter:
    """Minimal Hub interface expected by twin_drawing/studio_api.py and /events SSE."""

    def __init__(self) -> None:
        self.arms: Dict[str, Dict[str, Any]] = {}
        self.notes: Dict[str, str] = {}
        self.control: Optional[Dict[str, Any]] = None
        self.pen: Optional[bool] = None
        self.ros_ts: Dict[str, float] = {}
        self.usb_paused: bool = False
        self.cond = threading.Condition()
        self.seq: int = 0

    def _changed(self) -> None:
        self.seq += 1
        self.cond.notify_all()

    def pause_usb(self, paused: bool = True) -> None:
        with self.cond:
            self.usb_paused = bool(paused)

    def note(self, key: str, msg: Optional[str]) -> None:
        with self.cond:
            if msg:
                self.notes[key] = msg
            else:
                self.notes.pop(key, None)
            self._changed()

    def set_pen(self, pen: Optional[bool]) -> None:
        with self.cond:
            if self.pen != pen:
                self.pen = pen
                self._changed()

    def put(self, arm: str, deg: Dict[str, float], hz: int = 30) -> None:
        self.update_ros_arm(arm, deg, hz)

    def update_ros_arm(self, arm: str, deg: Dict[str, float], hz: int = 30) -> None:
        now = time.monotonic()
        with self.cond:
            self.ros_ts[arm] = now
            self.arms[arm] = {"deg": dict(deg), "hz": hz, "t": time.time()}
            self._changed()

    def update_from_pendant(self, q_deg: Sequence[float], grip_deg: float) -> None:
        now = time.monotonic()
        with self.cond:
            # Do not overwrite if Studio's own ROS bridge pushed fresher data (< 0.5s)
            if now - self.ros_ts.get("omx_f", 0.0) < 0.5:
                return
            deg = {f"joint{i + 1}": round(float(q_deg[i]), 2) for i in range(min(5, len(q_deg)))}
            deg["gripper_joint_1"] = round(float(grip_deg), 2)
            self.arms["omx_f"] = {"deg": deg, "hz": 30, "t": time.time()}
            self._changed()

    def snapshot(self) -> str:
        with self.cond:
            arms = {n: {k: s[k] for k in ("deg", "hz", "t")} for n, s in self.arms.items() if s.get("deg")}
            return json.dumps(
                {"arms": arms, "notes": sorted(self.notes.values()), "control": self.control, "pen": self.pen},
                ensure_ascii=False,
            )


def load_studio_manager(hub: TwinHubAdapter, on_take_control: Any = None) -> Any:
    """Import StudioController from twin_drawing/studio_api.py safely."""
    if not (TWIN_DIR / "studio_api.py").is_file():
        return None
    if str(TWIN_DIR) not in sys.path:
        sys.path.insert(0, str(TWIN_DIR))
    try:
        from studio_api import StudioController  # type: ignore

        return StudioController(hub, on_take_control=on_take_control)
    except Exception:  # noqa: BLE001
        return None
