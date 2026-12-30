#!/usr/bin/env python3
"""Automated unit and integration tests for OMX Dr.Dart-Platform Teach Pendant (Phase 1)."""

from __future__ import annotations

import json
import math
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

PENDANT_ROOT = Path(__file__).resolve().parents[1]
if str(PENDANT_ROOT) not in sys.path:
    sys.path.insert(0, str(PENDANT_ROOT))

from backend.core.controller import JOG_WATCHDOG_S, PendantController
from backend.motion.kinematics import (
    DEFAULT_TCP_GRIPPER_MM,
    DEFAULT_TCP_PEN_MM,
    apply_task_delta,
    forward_kinematics,
    inverse_kinematics,
    lowest_point_mm,
    pose_in_frame,
)
from backend.core.server import make_server


class TestKinematics(unittest.TestCase):
    def test_fk_ik_roundtrip_gripper_and_pen(self) -> None:
        poses = [
            [0.0, -45.0, 45.0, 90.0, 0.0],
            [25.0, -20.0, 30.0, 60.0, 15.0],
            [-35.0, -10.0, 22.0, 78.0, -30.0],
            [0.0, -18.0, 28.0, 80.0, 0.0],
        ]
        for tcp in (DEFAULT_TCP_GRIPPER_MM, DEFAULT_TCP_PEN_MM):
            for q in poses:
                _, posx = forward_kinematics(q, tcp)
                sol, err = inverse_kinematics(posx, tcp, seed_q_deg=q)
                self.assertIsNotNone(sol, f"IK failed for q={q}, tcp={tcp}: {err}")
                _, achieved = forward_kinematics(sol, tcp)
                pos_err = math.sqrt(sum((achieved[i] - posx[i]) ** 2 for i in range(3)))
                ori_err = max(abs(achieved[3] - posx[3]), abs(achieved[4] - posx[4]))
                self.assertLess(pos_err, 0.1, f"pos_err={pos_err} mm for q={q}, tcp={tcp}")
                self.assertLess(ori_err, 0.1, f"ori_err={ori_err} deg for q={q}, tcp={tcp}")

    def test_tool_and_user_frame_deltas(self) -> None:
        # Pitch = -45 + 45 + 90 = +90 deg -> TCP +X points straight down (-Z in Base)
        q_down = [0.0, -45.0, 45.0, 90.0, 0.0]
        _, base_before = forward_kinematics(q_down, DEFAULT_TCP_GRIPPER_MM)
        target_tool = apply_task_delta(q_down, [10.0, 0.0, 0.0, 0.0, 0.0], ref_frame="Tool")
        self.assertAlmostEqual(target_tool[2] - base_before[2], -10.0, delta=0.1)
        self.assertAlmostEqual(target_tool[0] - base_before[0], 0.0, delta=0.1)

        # User frame rotated +90 deg about Z -> User +X moves +Y in Base
        uf = {"origin_mm": [150.0, 0.0, 10.0], "rpy_deg": [0.0, 0.0, 90.0]}
        target_user = apply_task_delta(q_down, [15.0, 0.0, 0.0, 0.0, 0.0], ref_frame="User", user_frame=uf)
        self.assertAlmostEqual(target_user[1] - base_before[1], 15.0, delta=0.1)
        self.assertAlmostEqual(target_user[0] - base_before[0], 0.0, delta=0.1)

        pu = pose_in_frame(q_down, DEFAULT_TCP_GRIPPER_MM, "User", uf)
        self.assertEqual(len(pu), 5)


class TestControllerAndServer(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.wc_path = Path(self.tmp.name) / "workcell.json"
        self.ctrl = PendantController(workcell_path=self.wc_path, port=0, start_loop=True)
        self.httpd, _ = make_server("127.0.0.1", 0, controller=self.ctrl)
        self.port = self.httpd.server_address[1]
        self.srv_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.srv_thread.start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def _get(self, path: str):
        with urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=5) as r:
            return r.status, r.read()

    def _post(self, path: str, body: dict, header: bool = True):
        headers = {"Content-Type": "application/json"}
        if header:
            headers["X-OMX-Pendant"] = "1"
        req = Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(body).encode("utf-8"),
            headers=headers,
            method="POST",
        )
        try:
            with urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read().decode("utf-8"))
        except HTTPError as e:
            return e.code, json.loads(e.read().decode("utf-8"))

    def test_static_mounts_and_security(self) -> None:
        code, data = self._get("/api/state")
        self.assertEqual(code, 200)
        snap = json.loads(data.decode("utf-8"))
        self.assertEqual(snap["fsm"], "STANDBY")
        self.assertIn("P1_Home", snap["poses"])

        code, urdf = self._get("/models/omx_f.urdf")
        self.assertEqual(code, 200)
        self.assertIn(b"omx_f", urdf)

        code, three = self._get("/vendor/three.module.min.js")
        self.assertEqual(code, 200)
        self.assertGreater(len(three), 10000)

        # Path traversal blocked
        with self.assertRaises(HTTPError) as ctx:
            self._get("/models/../../server.py")
        self.assertEqual(ctx.exception.code, 404)

        # Missing CSRF header blocked
        code, _ = self._post("/api/jog/step", {"kind": "joint", "axis": 0, "direction": 1, "step": 5}, header=False)
        self.assertEqual(code, 403)

    def test_jog_step_watchdog_floor_and_estop(self) -> None:
        # 1. Step jog J1 +10 deg
        code, res = self._post("/api/jog/step", {"kind": "joint", "axis": 0, "direction": 1, "step": 10.0, "ref_frame": "Base"})
        self.assertEqual(code, 200)
        self.assertAlmostEqual(res["state"]["q_deg"][0], 10.0, delta=0.1)

        # 2. Continuous jog + Watchdog auto-stop after > 220ms without heartbeat
        code, _ = self._post("/api/jog/start", {"kind": "joint", "axis": 0, "direction": 1, "ref_frame": "Base"})
        self.assertEqual(code, 200)
        time.sleep(JOG_WATCHDOG_S + 0.16)
        _, raw = self._get("/api/state")
        st = json.loads(raw.decode("utf-8"))
        self.assertFalse(st["jogging"], "Watchdog should have stopped jogging")
        self.assertGreater(st["q_deg"][0], 10.5)

        # 3. Pose persistence
        code, res = self._post("/api/poses", {"action": "save", "name": "P9_Test"})
        self.assertEqual(code, 200)
        saved = json.loads(self.wc_path.read_text(encoding="utf-8"))
        self.assertIn("P9_Test", saved["poses"])

        # 4. E-STOP blocks motion until reset
        code, _ = self._post("/api/control/power", {"action": "estop", "value": True})
        self.assertEqual(code, 200)
        code, blocked = self._post("/api/jog/step", {"kind": "joint", "axis": 0, "direction": 1, "step": 5.0})
        self.assertEqual(code, 400)
        self.assertEqual(blocked["state"]["fsm"], "EMERGENCY_STOP")
        code, _ = self._post("/api/control/power", {"action": "estop_reset", "value": True})
        self.assertEqual(code, 200)

        # 5. Floor safety interlock blocks plunging below 5mm
        self.ctrl.q_deg = [0.0, 20.0, 40.0, 30.0, 0.0]
        low_now = lowest_point_mm(self.ctrl.q_deg, 45.0)
        # Raise floor slightly above lowest point to trigger deterministic SAFE_STOP
        self.ctrl.update_safety({"floor_z_mm": low_now + 10.0})
        ok, msg = self.ctrl.jog_step("task", 2, -1.0, 5.0, "Base")
        self.assertFalse(ok)
        self.assertEqual(self.ctrl.fsm_state(), "SAFE_STOP")
        self.assertIn("바닥", msg)


if __name__ == "__main__":
    unittest.main(verbosity=2)
