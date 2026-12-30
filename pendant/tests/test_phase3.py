#!/usr/bin/env python3
"""Phase 3 tests: Digital I/O manager, SET_DO / WAIT_DI / get_digital_input, API, dialects."""

from __future__ import annotations

import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.core.controller import PendantController
from backend.motion.dialects import ir_to_script, script_to_ir
from backend.hal.io_manager import IOManager
from backend.core.program_runner import safe_eval_expr
from backend.core.server import make_server


def cmd(i, t, ind=0, **p):
    return {"id": i, "type": t, "indent": ind, "suppressed": False, "params": p}


class TestIO(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.wc = Path(self.tmp.name) / "workcell.json"
        self.ctrl = PendantController(workcell_path=self.wc, port=0, start_loop=False)

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.tmp.cleanup()

    def run_prog(self, cmds, max_steps=600, dt=0.02):
        self.ctrl.active_program = {"name": "T", "description": "", "commands": cmds}
        ok, msg = self.ctrl.runner.start()
        self.assertTrue(ok, msg)
        for _ in range(max_steps):
            self.ctrl.step(dt)
            if self.ctrl.runner.status in ("COMPLETED", "ERROR", "IDLE"):
                break

    def test_manager_bounds_and_labels(self) -> None:
        io = IOManager()
        io.set_do(3, "ON")
        self.assertEqual(io.get_do(3), 1)
        with self.assertRaises(ValueError):
            io.set_do(17, 1)
        with self.assertRaises(ValueError):
            io.get_di(0)
        self.assertTrue(io.set_label("DI", 5, "테스트")[0])
        self.assertEqual(io.labels["DI"]["5"], "테스트")

    def test_set_do_and_expression(self) -> None:
        self.run_prog([cmd(1, "SET_DO", 0, ch=2, val=1), cmd(2, "SET_VAR", 0, name="x", expr="get_digital_output(2) + 5")])
        self.assertEqual(self.ctrl.runner.status, "COMPLETED")
        self.assertEqual(self.ctrl.io.get_do(2), 1)
        self.assertEqual(self.ctrl.runner.variables["x"], 6)

    def test_safe_eval_rejects_unknown_call(self) -> None:
        with self.assertRaises(ValueError):
            safe_eval_expr("__import__('os')", {}, {})
        self.assertEqual(safe_eval_expr("f(2)", {}, {"f": lambda a: a * 2}), 4)

    def test_wait_di_satisfied_later_and_pause(self) -> None:
        self.ctrl.active_program = {"name": "T", "description": "", "commands": [
            cmd(1, "WAIT_DI", 0, ch=1, val=1, timeout=5), cmd(2, "SET_VAR", 0, name="done", expr="1")]}
        self.ctrl.runner.start()
        for _ in range(10):
            self.ctrl.step(0.02)
        self.assertEqual(self.ctrl.runner.status, "RUNNING")
        self.assertIsNotNone(self.ctrl.runner.snapshot()["wait_di"])
        # Pause freezes the timeout clock
        self.ctrl.runner.pause()
        before = self.ctrl.runner._wait_di["elapsed"]
        for _ in range(50):
            self.ctrl.step(0.02)
        self.assertEqual(self.ctrl.runner._wait_di["elapsed"], before)
        self.ctrl.runner.start()
        self.ctrl.io.set_di_sim(1, 1)
        for _ in range(5):
            self.ctrl.step(0.02)
        self.assertEqual(self.ctrl.runner.status, "COMPLETED")
        self.assertEqual(self.ctrl.runner.variables["done"], 1)
        self.assertEqual(self.ctrl.runner.variables["io_timeout"], 0)

    def test_wait_di_timeout_error(self) -> None:
        self.run_prog([cmd(1, "WAIT_DI", 0, ch=4, val=1, timeout=0.3)])
        self.assertEqual(self.ctrl.runner.status, "ERROR")
        self.assertIn("타임아웃", self.ctrl.runner.error_msg)

    def test_wait_di_timeout_continue_branch(self) -> None:
        self.run_prog([
            cmd(1, "WAIT_DI", 0, ch=4, val=1, timeout=0.3, continue_on_timeout=True),
            cmd(2, "IF", 0, cond="io_timeout == 1"),
            cmd(3, "SET_DO", 1, ch=3, val=1),
            cmd(4, "ELSE", 0),
            cmd(5, "SET_DO", 1, ch=2, val=1),
        ])
        self.assertEqual(self.ctrl.runner.status, "COMPLETED")
        self.assertEqual(self.ctrl.io.get_do(3), 1)
        self.assertEqual(self.ctrl.io.get_do(2), 0)

    def test_if_on_digital_input(self) -> None:
        self.ctrl.io.set_di_sim(1, 1)
        self.run_prog([
            cmd(1, "IF", 0, cond="get_digital_input(1) == ON"),
            cmd(2, "SET_DO", 1, ch=2, val=1),
            cmd(3, "ELSE", 0),
            cmd(4, "SET_DO", 1, ch=3, val=1),
        ])
        self.assertEqual((self.ctrl.io.get_do(2), self.ctrl.io.get_do(3)), (1, 0))

    def test_stop_during_wait(self) -> None:
        self.ctrl.active_program = {"name": "T", "description": "", "commands": [cmd(1, "WAIT_DI", 0, ch=1, val=1, timeout=0)]}
        self.ctrl.runner.start()
        for _ in range(20):
            self.ctrl.step(0.02)
        self.assertEqual(self.ctrl.runner.status, "RUNNING")
        self.ctrl.runner.stop()
        self.assertEqual(self.ctrl.runner.status, "IDLE")
        self.assertIsNone(self.ctrl.runner._wait_di)

    def test_dialect_roundtrip(self) -> None:
        prog = {"name": "T", "description": "", "commands": [
            cmd(1, "SET_DO", 0, ch=3, val=1), cmd(2, "WAIT_DI", 0, ch=2, val=0, timeout=7.0)]}
        for v in ("doosan", "hanwha", "ur"):
            script, _ = ir_to_script(prog, v)
            back = script_to_ir(script, v)
            cmds = back["commands"] if isinstance(back, dict) else back[0]["commands"]
            self.assertEqual(cmds[0]["type"], "SET_DO", v)
            self.assertEqual(cmds[0]["params"]["ch"], 3, v)
        script, _ = ir_to_script({"name": "T", "description": "", "commands": [
            cmd(1, "WAIT_DI", 0, ch=2, val=1, timeout=3.0, continue_on_timeout=True)]}, "doosan")
        self.assertIn("continue_on_timeout=True", script)


class TestIOApi(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.wc = Path(self.tmp.name) / "workcell.json"
        self.ctrl = PendantController(workcell_path=self.wc, port=0, start_loop=False)
        self.httpd, _ = make_server("127.0.0.1", 0, controller=self.ctrl)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def post(self, body):
        req = Request(f"http://127.0.0.1:{self.port}/api/io", data=json.dumps(body).encode(),
                      headers={"Content-Type": "application/json", "X-OMX-Pendant": "1"}, method="POST")
        try:
            with urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except Exception as e:  # HTTPError
            return e.code, json.loads(e.read())

    def test_api_toggle_label_persist(self) -> None:
        code, res = self.post({"action": "toggle_di", "ch": 2})
        self.assertEqual(code, 200)
        self.assertEqual(self.ctrl.snapshot()["io"]["di"][1], 1)
        code, _ = self.post({"action": "toggle_do", "ch": 5})
        self.assertEqual(self.ctrl.snapshot()["io"]["do"][4], 1)
        code, _ = self.post({"action": "label", "kind": "DO", "ch": 5, "text": "그리퍼에어"})
        self.assertEqual(code, 200)
        code, _ = self.post({"action": "toggle_do", "ch": 99})
        self.assertEqual(code, 400)
        c2 = PendantController(workcell_path=self.wc, port=0, start_loop=False)
        try:
            self.assertEqual(c2.snapshot()["io"]["labels"]["DO"]["5"], "그리퍼에어")
        finally:
            c2.shutdown()


if __name__ == "__main__":
    unittest.main(verbosity=2)
