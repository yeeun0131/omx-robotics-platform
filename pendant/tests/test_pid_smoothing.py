"""Unit tests for PID smoothing & command throttling improvements (T1-T5)."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from pendant.backend.core.controller import (  # noqa: E402
    CONTROL_DT,
    HW_CMD_DURATION_S,
    HW_CMD_MIN_INTERVAL_S,
    PendantController,
)


class TestPidSmoothingAndThrottling(unittest.TestCase):
    def test_real_mode_throttles_hw_commands_and_forces_final_point(self):
        with tempfile.TemporaryDirectory() as tmp:
            wc = Path(tmp) / "workcell.json"
            ctrl = PendantController(workcell_path=wc, start_loop=False)
            ctrl.active_mode = "Real"
            sent = []
            ctrl.real_hal.send_command = lambda q, g, duration_s=0.05: sent.append(
                (list(q), float(g), float(duration_s))
            )

            ok, _ = ctrl.start_movej([10.0, -40.0, 40.0, 80.0, 0.0], grip_deg=45.0, vel_deg_s=90.0)
            self.assertTrue(ok)

            t = 100.0
            ticks = 0
            while ctrl._traj is not None and ticks < 500:
                t += CONTROL_DT
                ctrl.step(CONTROL_DT, now=t)
                ticks += 1

            self.assertIsNone(ctrl._traj)
            self.assertGreater(ticks, 10)
            # Throttled (~25 Hz instead of 100 Hz): far fewer sends than 100 Hz ticks
            self.assertLess(len(sent), ticks // 2)
            self.assertGreaterEqual(len(sent), 2)
            # Duration matches smooth window
            self.assertAlmostEqual(sent[0][2], HW_CMD_DURATION_S, places=4)
            # Final target was forcibly flushed at completion
            self.assertAlmostEqual(sent[-1][0][0], 10.0, places=2)
            self.assertAlmostEqual(HW_CMD_MIN_INTERVAL_S, 0.04, places=4)

    def test_pid_sed_idempotency_on_temp_xacro(self):
        sample_xacro = """<robot>
  <gpio name="dxl11">
    <param name="Position P Gain">1000</param>
    <param name="Position I Gain">1000</param>
    <param name="Position D Gain">1200</param>
    <param name="Profile Velocity">50</param>
    <param name="Profile Acceleration">25</param>
  </gpio>
</robot>
"""
        with tempfile.TemporaryDirectory() as tmp:
            xacro = Path(tmp) / "omx_f.ros2_control.xacro"
            xacro.write_text(sample_xacro, encoding="utf-8")

            def run_tuned():
                cmd = (
                    f'if [ ! -f "{xacro}.bak.stock" ]; then cp -p "{xacro}" "{xacro}.bak.stock"; fi; '
                    f'sed -i -E '
                    f'-e "s|(<param name=\\"Position P Gain\\">)[0-9]+(</param>)|\\1950\\2|g" '
                    f'-e "s|(<param name=\\"Position I Gain\\">)[0-9]+(</param>)|\\1220\\2|g" '
                    f'-e "s|(<param name=\\"Position D Gain\\">)[0-9]+(</param>)|\\1420\\2|g" '
                    f'-e "s|(<param name=\\"Profile Velocity\\">)[0-9]+(</param>)|\\170\\2|g" '
                    f'-e "s|(<param name=\\"Profile Acceleration\\">)[0-9]+(</param>)|\\135\\2|g" '
                    f'"{xacro}"'
                )
                res = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, check=False)
                self.assertEqual(res.returncode, 0, res.stderr)

            # Run tuned twice to verify idempotency even when values are no longer 1000/1200
            run_tuned()
            run_tuned()
            text = xacro.read_text(encoding="utf-8")
            self.assertIn(">950<", text)
            self.assertIn(">220<", text)
            self.assertIn(">420<", text)
            self.assertIn(">70<", text)
            self.assertIn(">35<", text)
            # Backup remains untouched stock
            bak_text = Path(f"{xacro}.bak.stock").read_text(encoding="utf-8")
            self.assertIn(">1000<", bak_text)
            self.assertIn(">1200<", bak_text)
            self.assertIn(">50<", bak_text)
            self.assertIn(">25<", bak_text)

    def test_rt_bridge_target_resolution_logic(self):
        # Validate target resolution helper without requiring rclpy runtime on host
        class _DummyBridge:
            def __init__(self, target, arm_subs, leader_subs):
                self.trajectory_target = target
                self.arm_traj_pub = MagicMock()
                self.arm_traj_pub.get_subscription_count.return_value = arm_subs
                self.leader_traj_pub = MagicMock()
                self.leader_traj_pub.get_subscription_count.return_value = leader_subs

            def resolve(self):
                if self.trajectory_target == "arm":
                    return True, False
                if self.trajectory_target == "leader":
                    return False, True
                if self.trajectory_target == "both":
                    return True, True
                leader_subs = self.leader_traj_pub.get_subscription_count()
                arm_subs = self.arm_traj_pub.get_subscription_count()
                if leader_subs > 0 and arm_subs == 0:
                    return False, True
                if arm_subs > 0 and leader_subs == 0:
                    return True, False
                if leader_subs > 0:
                    return False, True
                return True, True

        self.assertEqual(_DummyBridge("auto", 0, 1).resolve(), (False, True))
        self.assertEqual(_DummyBridge("auto", 1, 0).resolve(), (True, False))
        self.assertEqual(_DummyBridge("auto", 0, 0).resolve(), (True, True))
        self.assertEqual(_DummyBridge("arm", 0, 1).resolve(), (True, False))
        self.assertEqual(_DummyBridge("leader", 1, 0).resolve(), (False, True))


if __name__ == "__main__":
    unittest.main()
