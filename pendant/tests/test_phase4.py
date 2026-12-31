#!/usr/bin/env python3
"""Phase 4 tests: homography, detection + judgment, pixel→robot, VISION command, API, dialect."""

from __future__ import annotations

import json
import math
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
from backend.core.server import make_server
from backend.vision.vision import apply_h, refine_vlm_object, solve_homography
from backend.vision.vlm_client import parse_vlm_inspection
from backend.vision.yolo_detector import judge_yolo


def cmd(i, t, ind=0, **p):
    return {"id": i, "type": t, "indent": ind, "suppressed": False, "params": p}


class TestHomography(unittest.TestCase):
    def test_exact_and_overdetermined(self) -> None:
        src = [[0, 0], [640, 0], [640, 480], [0, 480]]
        dst = [[300, 150], [300, -150], [120, -150], [120, 150]]
        H = solve_homography(src, dst)
        for s, d in zip(src, dst):
            x, y = apply_h(H, *s)
            self.assertAlmostEqual(x, d[0], places=6)
            self.assertAlmostEqual(y, d[1], places=6)
        # 5th interior point (affine-consistent) must also map correctly with least squares
        src5 = src + [[320, 240]]
        dst5 = dst + [[210, 0]]
        H5 = solve_homography(src5, dst5)
        x, y = apply_h(H5, 320, 240)
        self.assertAlmostEqual(x, 210, delta=1e-4)
        self.assertAlmostEqual(y, 0, delta=1e-4)

    def test_perspective_roundtrip(self) -> None:
        # Known perspective-ish mapping sampled at 4 points then checked at others
        def f(u, v):
            w = 1 + 0.0004 * u + 0.0002 * v
            return (0.5 * u + 0.1 * v + 20) / w, (-0.1 * u + 0.45 * v + 5) / w
        src = [[50, 40], [590, 60], [570, 440], [70, 420]]
        H = solve_homography(src, [list(f(*p)) for p in src])
        for p in ([320, 240], [100, 300], [500, 100]):
            x, y = apply_h(H, *p)
            ex, ey = f(*p)
            self.assertAlmostEqual(x, ex, delta=1e-3)
            self.assertAlmostEqual(y, ey, delta=1e-3)

    def test_degenerate_rejected(self) -> None:
        with self.assertRaises(ValueError):
            solve_homography([[0, 0], [1, 1], [2, 2], [3, 3]], [[0, 0], [1, 1], [2, 2], [3, 3]])


class TestVision(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.wc = Path(self.tmp.name) / "workcell.json"
        self.ctrl = PendantController(workcell_path=self.wc, port=0, start_loop=False)
        self.v = self.ctrl.vision

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.tmp.cleanup()

    def test_detection_accuracy_and_judgment(self) -> None:
        ok, msg, res = self.v.inspect("job_red")
        self.assertTrue(ok)
        self.assertTrue(res["passed"])
        self.assertAlmostEqual(res["u"], 220, delta=3)
        self.assertAlmostEqual(res["v"], 200, delta=3)
        # virtual default calib: u=220,v=200 → x=200, y=50
        self.assertAlmostEqual(res["x"], 200, delta=3)
        self.assertAlmostEqual(res["y"], 50, delta=3)
        self.assertEqual(res["posx"][3], 90.0)
        self.assertAlmostEqual(res["posx_above"][2] - res["posx"][2], 40.0, places=3)
        ok, msg, res = self.v.inspect("job_blue")  # defective part (hole)
        self.assertFalse(res["passed"])
        self.assertTrue(any("충실도" in r for r in res["reasons"]))

    def test_remove_part_and_toggle_defect(self) -> None:
        self.v.virtual_action("toggle_defect", {"id": 2})
        self.assertTrue(self.v.inspect("job_blue")[2]["passed"])
        self.v.virtual_action("remove", {"id": 1})
        res = self.v.inspect("job_red")[2]
        self.assertEqual(res["count"], 0)
        self.assertFalse(res["passed"])
        self.assertIsNone(res["posx"])

    def test_virtual_targets_reachable_by_movel(self) -> None:
        for _ in range(8):
            self.v.virtual_action("shuffle", {})
            res = self.v.inspect("job_top")[2]
            ok, msg = self.ctrl.start_movel(res["posx_above"], ref_frame="Base", mod="ABS", vel_mm_s=60, acc_mm_s2=100, blend_r_mm=0, label="t")
            self.assertTrue(ok, f"{res['posx_above']}: {msg}")
            self.ctrl._traj = None

    def test_calibration_persist_and_uncalibrated_real_source(self) -> None:
        src = [[100, 100], [500, 100], [500, 400], [100, 400]]
        dst = [[280, 120, 12], [280, -120, 12], [140, -120, 12], [140, 120, 12]]
        ok, msg = self.v.set_calibration(src, dst)
        self.assertTrue(ok, msg)
        self.assertEqual(self.v.calibration()["table_z_mm"], 12.0)
        c2 = PendantController(workcell_path=self.wc, port=0, start_loop=False)
        try:
            self.assertEqual(c2.vision.cfg["calib"]["top"]["table_z_mm"], 12.0)
        finally:
            c2.shutdown()
        self.assertFalse(self.v.set_calibration(src[:3], dst[:3])[0])
        self.v.clear_calibration()
        self.assertTrue(self.v.calibration()["virtual_default"])  # virtual falls back to demo calibration

    def _run(self, cmds, steps=3000):
        self.ctrl.active_program = {"name": "V", "description": "", "commands": cmds}
        ok, msg = self.ctrl.runner.start()
        self.assertTrue(ok, msg)
        for _ in range(steps):
            self.ctrl.step(0.02)
            if self.ctrl.runner.status in ("COMPLETED", "ERROR", "IDLE"):
                break

    def test_program_pick_pass_branch(self) -> None:
        prog = json.loads((ROOT / "data/programs/Task_Vision_PickPlace_Demo.json").read_text(encoding="utf-8"))
        self._run(prog["commands"])
        self.assertEqual(self.ctrl.runner.status, "COMPLETED", self.ctrl.runner.error_msg)
        self.assertEqual(self.ctrl.io.get_do(2), 1)
        self.assertEqual(self.ctrl.io.get_do(3), 0)

    def test_program_fail_branch_and_no_part(self) -> None:
        prog = json.loads((ROOT / "data/programs/Task_Vision_PickPlace_Demo.json").read_text(encoding="utf-8"))
        prog["commands"][3]["params"]["job"] = "job_blue"
        self._run(prog["commands"])
        self.assertEqual(self.ctrl.runner.status, "COMPLETED", self.ctrl.runner.error_msg)
        self.assertEqual((self.ctrl.io.get_do(2), self.ctrl.io.get_do(3)), (0, 1))

    def test_movel_expr_without_vision_errors(self) -> None:
        self.v.virtual_action("remove", {"id": 1})
        self._run([
            cmd(1, "VISION", 0, job="job_red", var="vision"),
            cmd(2, "MOVE_L", 0, target_mode="expr", expr='vision["posx"]', vel=50, acc=100, r=0, ref="Base", mod="ABS"),
        ])
        self.assertEqual(self.ctrl.runner.status, "ERROR")
        self.assertIn("posx", self.ctrl.runner.error_msg)

    def test_dialect_roundtrip_vision_and_expr(self) -> None:
        prog = {"name": "T", "description": "", "commands": [
            cmd(1, "VISION", 0, job="job_red", var="vision"),
            cmd(2, "MOVE_L", 0, target_mode="expr", expr='vision["posx_above"]', vel=50, acc=100, r=0, ref="Base", mod="ABS"),
        ]}
        script, _ = ir_to_script(prog, "doosan")
        self.assertIn('vision = vision_inspect("job_red")', script)
        self.assertIn('movel(vision["posx_above"]', script)
        back = script_to_ir(script, "doosan")
        cmds = back["commands"] if isinstance(back, dict) else back[0]["commands"]
        self.assertEqual(cmds[0]["type"], "VISION")
        self.assertEqual(cmds[1]["params"]["target_mode"], "expr")
        self.assertEqual(cmds[1]["params"]["expr"].replace("'", '"'), 'vision["posx_above"]')


    def test_yolo_judge_and_dataset_capture(self) -> None:
        job = {"detector": "yolo", "conf": 0.5, "pass_classes": "good, ok", "fail_classes": "defect"}
        self.assertTrue(judge_yolo({"label": "good", "conf": 0.9}, job)[0])
        self.assertFalse(judge_yolo({"label": "defect", "conf": 0.95}, job)[0])
        self.assertFalse(judge_yolo({"label": "good", "conf": 0.3}, job)[0])
        self.assertFalse(judge_yolo({"label": "unknown", "conf": 0.9}, job)[0])
        # Missing model should fail gracefully without crashing
        ok, msg, res = self.v.inspect("job_yolo")
        self.assertFalse(ok)
        self.assertIsNone(res)
        self.assertIn("ONNX", msg)
        # Dataset capture saves a real JPEG file
        ok, msg, info = self.v.capture_dataset("unit_test_good")
        self.assertTrue(ok, msg)
        p = Path(info["path"])
        self.assertTrue(p.is_file())
        p.unlink(missing_ok=True)


    def test_run_policy_virtual_and_dialect_roundtrip(self) -> None:
        prog = {"name": "Pol", "description": "", "commands": [
            cmd(1, "SET_DO", 0, ch=1, val=1),
            cmd(2, "RUN_POLICY", 0, model="act_stack_box_v2", checkpoint="060000", duration_s=1.0, publish_to_robot=True),
            cmd(3, "SET_DO", 0, ch=2, val=1),
        ]}
        script, _ = ir_to_script(prog, "doosan")
        self.assertIn('run_policy("act_stack_box_v2", ckpt="060000", duration=1)', script)
        back = script_to_ir(script, "doosan")
        cmds = back["commands"] if isinstance(back, dict) else back[0]["commands"]
        self.assertEqual(cmds[1]["type"], "RUN_POLICY")
        self.assertEqual(cmds[1]["params"]["model"], "act_stack_box_v2")
        self.assertEqual(cmds[1]["params"]["checkpoint"], "060000")

        # Execute full Virtual ACT policy sequence
        self._run(prog["commands"], steps=200)
        self.assertEqual(self.ctrl.runner.status, "COMPLETED", self.ctrl.runner.error_msg)
        self.assertEqual(self.ctrl.policy.state, "IDLE")
        self.assertEqual(self.ctrl.io.get_do(2), 1)


class TestVisionApi(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.ctrl = PendantController(workcell_path=Path(self.tmp.name) / "w.json", port=0, start_loop=False)
        self.httpd, _ = make_server("127.0.0.1", 0, controller=self.ctrl)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def test_frame_and_inspect_api(self) -> None:
        with urlopen(f"http://127.0.0.1:{self.port}/api/vision/frame.jpg", timeout=5) as r:
            self.assertEqual(r.headers["Content-Type"], "image/jpeg")
            self.assertEqual(r.read()[:2], b"\xff\xd8")
        req = Request(f"http://127.0.0.1:{self.port}/api/vision", data=json.dumps({"action": "inspect", "job": "job_red"}).encode(),
                      headers={"Content-Type": "application/json", "X-OMX-Pendant": "1"}, method="POST")
        with urlopen(req, timeout=5) as r:
            body = json.loads(r.read())
        self.assertTrue(body["ok"])
        self.assertEqual(body["message"], "PASS")
        self.assertEqual(body["state"]["vision"]["result"]["job"], "job_red")


class TestVlmIntegration(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.ctrl = PendantController(workcell_path=Path(self.tmp.name) / "w.json", port=0, start_loop=False)
        self.v = self.ctrl.vision

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.tmp.cleanup()

    def test_parse_vlm_inspection_pixel_and_normalized(self) -> None:
        # Qwen-VL native [0..1000] normalized coordinates (default)
        raw_1000 = '```json\n{"passed": true, "summary": "빨간 부품 정상", "objects": [{"label": "red_block", "pass": true, "reason": "결함 없음", "bbox": [250, 375, 400, 475], "angle_deg": 12.5, "conf": 0.94}]}\n```'
        objs, meta = parse_vlm_inspection(raw_1000, (640, 480))
        self.assertEqual(len(objs), 1)
        self.assertEqual(objs[0]["bbox"], [160.0, 180.0, 256.0, 228.0])
        self.assertEqual(objs[0]["u"], 208.0)
        self.assertEqual(objs[0]["v"], 204.0)
        self.assertTrue(objs[0]["pass"])
        self.assertEqual(meta["summary"], "빨간 부품 정상")

        # Normalized [0..1] bbox support
        raw_norm = '{"passed": false, "summary": "결함 발견", "objects": [{"label": "blue_block", "pass": false, "reason": "구멍 있음", "bbox": [0.25, 0.25, 0.5, 0.5]}]}'
        objs2, _ = parse_vlm_inspection(raw_norm, (640, 480))
        self.assertEqual(objs2[0]["bbox"], [160.0, 120.0, 320.0, 240.0])
        self.assertFalse(objs2[0]["pass"])
        self.assertIn("구멍 있음", objs2[0]["reasons"])

        # Explicit pixel coordinate mode
        objs3, _ = parse_vlm_inspection('{"objects": [{"bbox": [180, 160, 260, 240]}]}', (640, 480), coord_scale="pixel")
        self.assertEqual(objs3[0]["u"], 220.0)
        self.assertEqual(objs3[0]["v"], 200.0)

    def test_job_vlm_inspect_and_vlm_ask(self) -> None:
        # Mock OllamaVlmClient methods so tests run offline deterministically
        self.v.vlm.inspect_image = lambda img, prompt="", model="", **kw: (
            [{
                "u": 220.0, "v": 200.0, "bbox": [180.0, 160.0, 260.0, 240.0],
                "angle_deg": 0.0, "area": 6400, "major_px": 80.0, "minor_px": 80.0,
                "fill": 1.0, "label": "red_part", "conf": 0.95, "pass": True, "reasons": [],
            }],
            {"summary": "양품 부품 1개 검출", "passed": True, "model": "qwen3.5:9b", "elapsed_s": 1.2},
        )
        ok, msg, res = self.v.inspect("job_vlm")
        self.assertTrue(ok)
        self.assertEqual(msg, "PASS")
        self.assertTrue(res["passed"])
        self.assertEqual(res["vlm_summary"], "양품 부품 1개 검출")
        self.assertIsNotNone(res["posx"])
        self.assertAlmostEqual(res["x"], 200.0, delta=3)
        self.assertAlmostEqual(res["y"], 50.0, delta=3)

        self.v.vlm.ask = lambda img, prompt="", model="", **kw: {
            "prompt": prompt, "answer": "빨간 부품과 파란 부품이 있습니다.", "model": "qwen3.5:9b", "elapsed_s": 1.5, "ts": 1.0
        }
        ok, msg, ans = self.ctrl.vision_action("vlm_ask", {"prompt": "뭐가 있어?", "model": "qwen3.5:9b"})
        self.assertTrue(ok, msg)
        self.assertEqual(ans["answer"], "빨간 부품과 파란 부품이 있습니다.")
        self.assertEqual(self.v.snapshot()["vlm_chat"]["answer"], "빨간 부품과 파란 부품이 있습니다.")

    def test_cv_refine_vlm_object_accuracy(self) -> None:
        img = self.v.get_frame()
        # Noisy VLM bbox & wrong angle (-15 deg) around red part (true u=220, v=200, angle=20 deg)
        obj = {"u": 208.0, "v": 237.6, "bbox": [166.0, 170.0, 265.0, 255.0], "angle_deg": -15.0, "area": 8000, "pass": True, "reasons": []}
        refined = refine_vlm_object(img, obj)
        self.assertTrue(refined["cv_refined"])
        self.assertAlmostEqual(refined["u"], 220.0, delta=3.5)
        self.assertAlmostEqual(refined["v"], 200.0, delta=3.5)
        self.assertAlmostEqual(refined["angle_deg"], 20.0, delta=5.0)

    def test_vlm_pick_place_end_to_end(self) -> None:
        # Mock VLM returning rough bbox on red part (PASS)
        self.v.vlm.inspect_image = lambda img, prompt="", model="", **kw: (
            [{
                "u": 210.0, "v": 215.0, "bbox": [166.0, 170.0, 265.0, 255.0],
                "angle_deg": -15.0, "area": 8000, "major_px": 99.0, "minor_px": 85.0,
                "fill": 1.0, "label": "Red_part", "conf": 0.95, "pass": True, "reasons": [],
            }],
            {"summary": "빨간 부품 양품", "passed": True, "model": "qwen3.5:9b", "elapsed_s": 1.0},
        )
        ok, msg, extra = self.ctrl.vision_action("vlm_pick_place", {"place": "right_zone"})
        self.assertTrue(ok, msg)
        self.assertTrue(extra["result"]["cv_refined"])
        for _ in range(3000):
            self.ctrl.step(0.02)
            if self.ctrl.runner.status in ("COMPLETED", "ERROR", "IDLE"):
                break
        self.assertEqual(self.ctrl.runner.status, "COMPLETED", self.ctrl.runner.error_msg)

        # FAIL part must be refused safely
        self.v.vlm.inspect_image = lambda img, prompt="", model="", **kw: (
            [{
                "u": 430.0, "v": 290.0, "bbox": [380.0, 250.0, 480.0, 330.0],
                "angle_deg": -30.0, "area": 8000, "major_px": 100.0, "minor_px": 80.0,
                "fill": 1.0, "label": "Blue_part", "conf": 0.92, "pass": False, "reasons": ["구멍 결함"],
            }],
            {"summary": "불량 부품", "passed": False, "model": "qwen3.5:9b", "elapsed_s": 1.0},
        )
        ok_f, msg_f, _ = self.ctrl.vision_action("vlm_pick_place", {"place": "right_zone"})
        self.assertFalse(ok_f)
        self.assertIn("FAIL", msg_f)


if __name__ == "__main__":
    unittest.main(verbosity=2)
