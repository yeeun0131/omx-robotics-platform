#!/usr/bin/env python3
"""Automated unit & HTTP integration tests for OMX Teach Pendant (Phase 2)."""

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

from backend.core.controller import PendantController
from backend.motion.dialects import ir_to_script, script_to_ir
from backend.motion.kinematics import DEFAULT_TCP_GRIPPER_MM, forward_kinematics
from backend.motion.motion_planner import plan_movej, plan_movel
from backend.core.server import make_server


class TestMotionPlanner(unittest.TestCase):
    def test_movel_straight_line_accuracy_and_frames(self) -> None:
        q_start = [0.0, -18.0, 28.0, 80.0, 0.0]  # P4_Inspect_Ready
        _, start_px = forward_kinematics(q_start, DEFAULT_TCP_GRIPPER_MM)
        # Move 60mm straight along +Y in Base
        target_px = [start_px[0], start_px[1] + 60.0, start_px[2], start_px[3], start_px[4]]
        traj, err = plan_movel(q_start, 45.0, target_px, vel_mm_s=60.0, acc_mm_s2=120.0, floor_z_mm=5.0)
        self.assertIsNotNone(traj, f"plan_movel failed: {err}")
        assert traj is not None
        self.assertGreater(len(traj.q_knots), 10)
        # Check every intermediate point deviates < 0.2mm from straight line segment
        for k in range(21):
            u = k / 20.0
            q_u, _ = traj.eval_at(u)
            _, px_u = forward_kinematics(q_u, DEFAULT_TCP_GRIPPER_MM)
            self.assertAlmostEqual(px_u[0], start_px[0], delta=0.2)
            self.assertAlmostEqual(px_u[2], start_px[2], delta=0.2)

    def test_movel_floor_and_reach_rejection(self) -> None:
        q_start = [0.0, -18.0, 28.0, 80.0, 0.0]
        _, px = forward_kinematics(q_start, DEFAULT_TCP_GRIPPER_MM)
        # Far outside workspace
        traj, err = plan_movel(q_start, 45.0, [500.0, 0.0, 100.0, 90.0, 0.0])
        self.assertIsNone(traj)
        self.assertIn("IK", err)
        # Plunge below floor
        traj2, err2 = plan_movel(q_start, 45.0, [px[0], px[1], -50.0, 90.0, 0.0], floor_z_mm=5.0)
        self.assertIsNone(traj2)
        self.assertTrue("바닥" in err2 or "IK" in err2)

    def test_movej_plan_and_path_preview(self) -> None:
        q0 = [0.0, -45.0, 45.0, 90.0, 0.0]
        q1 = [30.0, -20.0, 30.0, 80.0, 10.0]
        traj, err = plan_movej(q0, 45.0, q1, grip_goal=10.0, vel_deg_s=60.0)
        self.assertIsNotNone(traj, err)
        assert traj is not None
        self.assertEqual(traj.kind, "movej")
        self.assertGreaterEqual(len(traj.path_mm), 10)
        q_end, g_end = traj.eval_at(1.0)
        for i in range(5):
            self.assertAlmostEqual(q_end[i], q1[i], delta=1e-4)
        self.assertAlmostEqual(g_end, 10.0, delta=1e-4)


class TestDialects(unittest.TestCase):
    def test_roundtrip_doosan_hanwha_ur(self) -> None:
        prog = {
            "name": "TestProg",
            "description": "",
            "commands": [
                {"id": 1, "type": "MOVE_J", "indent": 0, "suppressed": False, "params": {"target_mode": "pose", "target": "P1_Home", "vel": 60, "acc": 80, "r": 0, "mod": "ABS"}},
                {"id": 2, "type": "MOVE_L", "indent": 0, "suppressed": False, "params": {"target_mode": "direct", "posx": [0, 30, 0, 0, 0], "vel": 50, "acc": 100, "r": 0, "ref": "Base", "mod": "REL"}},
                {"id": 3, "type": "LOG", "indent": 0, "suppressed": True, "params": {"msg": "skip me"}},
                {"id": 4, "type": "REPEAT", "indent": 0, "suppressed": False, "params": {"times": 2}},
                {"id": 5, "type": "GRIPPER", "indent": 1, "suppressed": False, "params": {"action": "grasp", "pos_deg": 8}},
                {"id": 6, "type": "WAIT", "indent": 1, "suppressed": False, "params": {"sec": 0.5}},
            ],
        }
        for vendor in ("doosan", "hanwha", "ur"):
            script, lmap = ir_to_script(prog, vendor=vendor)
            self.assertIn("# [SUPPRESSED]", script)
            self.assertEqual(len(lmap), len(prog["commands"]))
            if vendor == "hanwha":
                self.assertIn("MoveL(", script)
                self.assertIn("frame=BASE", script)
            parsed, err = script_to_ir(script, vendor=vendor, existing_program=prog)
            self.assertIsNotNone(parsed, f"{vendor} parse failed: {err}")
            assert parsed is not None
            self.assertEqual(len(parsed["commands"]), len(prog["commands"]))
            self.assertTrue(parsed["commands"][2]["suppressed"])
            self.assertEqual(parsed["commands"][4]["indent"], 1)
            self.assertEqual(parsed["commands"][4]["type"], "GRIPPER")


class TestProgramRunnerAndApi(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.wc_path = Path(self.tmp.name) / "workcell.json"
        self.ctrl = PendantController(workcell_path=self.wc_path, port=0, start_loop=False)
        self.httpd, _ = make_server("127.0.0.1", 0, controller=self.ctrl)
        self.port = self.httpd.server_address[1]
        self.srv_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.srv_thread.start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def _post(self, path: str, body: dict):
        req = Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json", "X-OMX-Pendant": "1"},
            method="POST",
        )
        try:
            with urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read().decode("utf-8"))
        except HTTPError as e:
            return e.code, json.loads(e.read().decode("utf-8"))

    def test_runner_repeat_if_suppress_and_pause_resume(self) -> None:
        prog = {
            "name": "TempUnitProg",
            "description": "",
            "commands": [
                {"id": 1, "type": "SET_VAR", "indent": 0, "suppressed": False, "params": {"name": "count", "expr": "0"}},
                {"id": 2, "type": "LOG", "indent": 0, "suppressed": True, "params": {"msg": "MUST_SKIP"}},
                {"id": 3, "type": "REPEAT", "indent": 0, "suppressed": False, "params": {"times": 2}},
                {"id": 4, "type": "SET_VAR", "indent": 1, "suppressed": False, "params": {"name": "count", "expr": "count + 1"}},
                {"id": 5, "type": "IF", "indent": 1, "suppressed": False, "params": {"cond": "count == 2"}},
                {"id": 6, "type": "SET_VAR", "indent": 2, "suppressed": False, "params": {"name": "branch", "expr": "'second'"}},
                {"id": 7, "type": "ELSE", "indent": 1, "suppressed": False, "params": {}},
                {"id": 8, "type": "SET_VAR", "indent": 2, "suppressed": False, "params": {"name": "branch", "expr": "'first'"}},
                {"id": 9, "type": "WAIT", "indent": 0, "suppressed": False, "params": {"sec": 0.2}},
            ],
        }
        self.ctrl.active_program = prog

        # Single step through SET_VAR (skips suppressed LOG automatically!)
        ok, _ = self.ctrl.runner.step_once()
        self.assertTrue(ok)
        self.ctrl.step(0.01)
        self.assertEqual(self.ctrl.runner.status, "PAUSED")
        self.assertEqual(self.ctrl.runner.variables["count"], 0)

        # Resume & run through repeat + if/else + wait
        self.ctrl.runner.start()
        for _ in range(40):
            self.ctrl.step(0.02)
            if self.ctrl.runner.status == "COMPLETED":
                break
        self.assertEqual(self.ctrl.runner.status, "COMPLETED")
        self.assertEqual(self.ctrl.runner.cycle_count, 1)
        self.assertEqual(self.ctrl.runner.variables["count"], 2)
        self.assertEqual(self.ctrl.runner.variables["branch"], "second")
        self.assertFalse(any("MUST_SKIP" in l["msg"] for l in self.ctrl._logs))

    def test_program_api_export_and_movel(self) -> None:
        code, res = self._post("/api/program", {"action": "load", "name": "Task_MoveL_Square"})
        self.assertEqual(code, 200)
        self.assertIn("Task_MoveL_Square", res["state"]["program_list"])

        code, exp = self._post("/api/program", {"action": "export_script", "vendor": "hanwha"})
        self.assertEqual(code, 200)
        self.assertIn("MoveL(", exp["script"])

        # Direct MoveL via API
        self.ctrl.q_deg = [0.0, -18.0, 28.0, 80.0, 0.0]
        code, mv = self._post("/api/motion/move_pose", {"mode": "movel", "mod": "REL", "ref_frame": "Base", "posx": [0, 20, 0, 0, 0]})
        self.assertEqual(code, 200)
        self.assertEqual(mv["state"]["active_path_kind"], "movel")
        self.assertGreater(len(mv["state"]["active_path_mm"]), 5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
