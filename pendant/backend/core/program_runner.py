"""Line-by-Line Stateful Program Execution Engine (Phase 2).

Supports:
  - Play / Pause / Resume / Stop / Single-Step execution
  - Single-cycle & continuous repeat modes
  - Suppress skipping (including suppressing an entire indented IF/REPEAT block)
  - IF / ELSE branching and REPEAT loops driven by indentation level
  - Safe AST-only expression evaluation (never calls eval/exec)
  - Real-time active command index, variables watch, and cycle/total timing
"""

from __future__ import annotations

import ast
import operator
import time
from typing import Any, Dict, List, Optional, Tuple

from ..hal.io_manager import parse_onoff

_BIN_OPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.FloorDiv: operator.floordiv,
    ast.Mod: operator.mod,
}
_CMP_OPS = {
    ast.Eq: operator.eq,
    ast.NotEq: operator.ne,
    ast.Lt: operator.lt,
    ast.LtE: operator.le,
    ast.Gt: operator.gt,
    ast.GtE: operator.ge,
}
_CONST_NAMES = {
    "ON": 1,
    "OFF": 0,
    "HIGH": 1,
    "LOW": 0,
    "True": True,
    "False": False,
}


def safe_eval_expr(expr: str, env: Dict[str, Any], funcs: Optional[Dict[str, Any]] = None) -> Any:
    """Safely evaluate arithmetic/boolean/comparison expressions without eval().

    `funcs` is a whitelist of callables (e.g. get_digital_input) usable as plain calls.
    """
    tree = ast.parse(str(expr).strip(), mode="eval")
    funcs = funcs or {}

    def _ev(node: ast.AST) -> Any:
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Call):
            if not isinstance(node.func, ast.Name) or node.func.id not in funcs or node.keywords:
                raise ValueError("허용되지 않은 함수 호출")
            return funcs[node.func.id](*[_ev(a) for a in node.args])
        if isinstance(node, ast.Name):
            if node.id in _CONST_NAMES:
                return _CONST_NAMES[node.id]
            if node.id in env:
                return env[node.id]
            raise ValueError(f"알 수 없는 변수: {node.id}")
        if isinstance(node, ast.UnaryOp):
            val = _ev(node.operand)
            if isinstance(node.op, ast.USub):
                return -val
            if isinstance(node.op, ast.UAdd):
                return +val
            if isinstance(node.op, ast.Not):
                return not val
            raise ValueError("지원하지 않는 단항 연산")
        if isinstance(node, ast.BinOp) and type(node.op) in _BIN_OPS:
            return _BIN_OPS[type(node.op)](_ev(node.left), _ev(node.right))
        if isinstance(node, ast.BoolOp):
            if isinstance(node.op, ast.And):
                return all(_ev(v) for v in node.values)
            if isinstance(node.op, ast.Or):
                return any(_ev(v) for v in node.values)
        if isinstance(node, ast.Compare):
            left = _ev(node.left)
            for op, comp in zip(node.ops, node.comparators):
                right = _ev(comp)
                if type(op) not in _CMP_OPS or not _CMP_OPS[type(op)](left, right):
                    return False
                left = right
            return True
        if isinstance(node, ast.Subscript):
            obj = _ev(node.value)
            idx = _ev(node.slice)
            return obj[idx]
        if isinstance(node, (ast.List, ast.Tuple)):
            return [_ev(e) for e in node.elts]
        raise ValueError(f"허용되지 않은 표현식 요소: {type(node).__name__}")

    return _ev(tree.body)


class ProgramRunner:
    """Executes Vendor-Neutral IR commands synchronized with PendantController.step(dt)."""

    def __init__(self, controller: Any) -> None:
        self.ctrl = controller
        self.status: str = "IDLE"  # IDLE | RUNNING | STEPPING | PAUSED | COMPLETED | ERROR
        self.repeat_mode: bool = False
        self.pc: int = 0
        self.active_idx: int = -1
        self.error_msg: str = ""
        self.variables: Dict[str, Any] = {"count": 0}
        self._loop_stack: List[Dict[str, int]] = []
        self._waiting_motion: bool = False
        self._waiting_policy: bool = False
        self._wait_remaining_s: float = 0.0
        self._wait_di: Optional[Dict[str, Any]] = None
        self._ref_frame: str = "Base"
        self._velj: float = 60.0
        self._accj: float = 80.0
        self._velx: float = 50.0
        self._accx: float = 100.0
        self._run_started_at: float = 0.0
        self._cycle_started_at: float = 0.0
        self.total_time_s: float = 0.0
        self.cycle_time_s: float = 0.0
        self.cycle_count: int = 0

    def _io_funcs(self) -> Dict[str, Any]:
        io = self.ctrl.io
        di = io.get_di
        do = io.get_do
        return {
            "get_digital_input": di, "get_standard_digital_in": di, "get_di": di, "GetDI": di,
            "get_digital_output": do, "get_standard_digital_out": do, "get_do": do, "GetDO": do,
        }

    def _eval(self, expr: str) -> Any:
        return safe_eval_expr(expr, self.variables, self._io_funcs())

    def _commands(self) -> List[Dict[str, Any]]:
        return self.ctrl.active_program.get("commands", [])

    def _find_block_end(self, cmds: List[Dict[str, Any]], header_idx: int) -> int:
        base_indent = int(cmds[header_idx].get("indent", 0))
        j = header_idx + 1
        while j < len(cmds) and int(cmds[j].get("indent", 0)) > base_indent:
            j += 1
        return j

    def _find_matching_else(self, cmds: List[Dict[str, Any]], if_idx: int, if_end: int) -> Optional[int]:
        base_indent = int(cmds[if_idx].get("indent", 0))
        if if_end < len(cmds):
            c = cmds[if_end]
            if str(c.get("type", "")).upper() == "ELSE" and int(c.get("indent", 0)) == base_indent:
                return if_end
        return None

    def _reset_runtime(self) -> None:
        self.pc = 0
        self.active_idx = -1
        self.error_msg = ""
        self.variables = {"count": 0}
        self._loop_stack = []
        self._waiting_motion = False
        self._waiting_policy = False
        self._wait_remaining_s = 0.0
        self._wait_di = None
        self._ref_frame = "Base"
        self._velj = 60.0
        self._accj = 80.0
        self._velx = 50.0
        self._accx = 100.0
        now = time.monotonic()
        self._run_started_at = now
        self._cycle_started_at = now
        self.total_time_s = 0.0
        self.cycle_time_s = 0.0
        self.cycle_count = 0

    def start(self) -> Tuple[bool, str]:
        ok, msg = self.ctrl._can_start_motion(allow_from_safe_stop=False)
        if not ok:
            return False, msg
        cmds = self._commands()
        if not cmds:
            return False, "실행할 명령어가 없습니다."
        if self.status == "PAUSED":
            self.status = "RUNNING"
            if self.ctrl._traj is not None:
                self.ctrl._traj_paused = False
            if self._waiting_policy:
                self.ctrl.policy.resume()
            self.ctrl._log("프로그램 재개 (Resume)", "INFO")
            return True, "프로그램 재개"
        self._reset_runtime()
        self.status = "RUNNING"
        self.ctrl._log(f"프로그램 실행 시작: {self.ctrl.active_program.get('name', '')}", "OK")
        return True, "프로그램 실행 시작"

    def pause(self) -> Tuple[bool, str]:
        if self.status in ("RUNNING", "STEPPING"):
            self.status = "PAUSED"
            if self.ctrl._traj is not None:
                self.ctrl._traj_paused = True
            if self._waiting_policy:
                self.ctrl.policy.pause()
            self.ctrl._log("프로그램 일시정지 (Pause)", "WARN")
            return True, "일시정지"
        return True, f"현재 상태: {self.status}"

    def stop(self, reason: str = "") -> Tuple[bool, str]:
        was_running = self.status not in ("IDLE", "COMPLETED")
        self.status = "IDLE"
        self.active_idx = -1
        self.pc = 0
        self._loop_stack = []
        self._waiting_motion = False
        if self._waiting_policy:
            self._waiting_policy = False
            self.ctrl.policy.stop("프로그램 정지")
        self._wait_remaining_s = 0.0
        self._wait_di = None
        self.ctrl._traj = None
        self.ctrl._traj_paused = False
        if reason:
            self.error_msg = reason
            self.status = "ERROR"
            self.ctrl._log(f"프로그램 중단: {reason}", "ERR")
        elif was_running:
            self.ctrl._log("프로그램 정지 (Stop)", "INFO")
        return True, "프로그램 정지"

    def step_once(self) -> Tuple[bool, str]:
        ok, msg = self.ctrl._can_start_motion(allow_from_safe_stop=False)
        if not ok:
            return False, msg
        cmds = self._commands()
        if not cmds:
            return False, "실행할 명령어가 없습니다."
        if self.status in ("IDLE", "COMPLETED", "ERROR"):
            self._reset_runtime()
        if self.status == "STEPPING" and (self._waiting_motion or self._waiting_policy or self._wait_remaining_s > 0 or self._wait_di):
            return True, "현재 스텝 완료 대기 중"
        self.status = "STEPPING"
        if self.ctrl._traj is not None:
            self.ctrl._traj_paused = False
        return True, "단일 스텝 실행"

    def _finish_or_advance_pc(self, cmds: List[Dict[str, Any]]) -> None:
        """Advance loop stack if pc reached end of any enclosing REPEAT block."""
        if self.status not in ("RUNNING", "STEPPING"):
            return
        while self._loop_stack and self.pc >= self._loop_stack[-1]["end_pc"]:
            frame = self._loop_stack[-1]
            frame["remaining"] -= 1
            if frame["remaining"] > 0:
                self.pc = frame["body_start"]
                return
            self._loop_stack.pop()

        if self.pc >= len(cmds):
            now = time.monotonic()
            self.cycle_count += 1
            self.cycle_time_s = now - self._cycle_started_at
            self.total_time_s = now - self._run_started_at
            if self.repeat_mode and self.status == "RUNNING":
                self.pc = 0
                self._cycle_started_at = now
                self.ctrl._log(f"사이클 #{self.cycle_count} 완료 → 연속 반복", "OK")
            else:
                self.status = "COMPLETED"
                self.active_idx = -1
                self.ctrl.status_text = f"프로그램 완료 ({self.cycle_count}회)"
                self.ctrl._log(f"프로그램 실행 완료 ({self.cycle_time_s:.2f}s)", "OK")

    def tick(self, dt: float) -> None:
        """Called inside PendantController.step() under controller._lock."""
        if self.status not in ("RUNNING", "STEPPING"):
            return

        self.total_time_s = time.monotonic() - self._run_started_at
        cmds = self._commands()

        # 1. Wait for active trajectory completion
        if self._waiting_motion:
            if self.ctrl._traj is None:
                if self.ctrl.safe_stop_msg or self.ctrl.estop:
                    self.stop(self.ctrl.safe_stop_msg or "E-STOP 발동")
                    return
                self._waiting_motion = False
                self._finish_or_advance_pc(cmds)
                if self.status == "STEPPING":
                    self.status = "PAUSED"
                    self.active_idx = self.pc if self.pc < len(cmds) else -1
                self.ctrl._notify()
            return

        # 1b. Wait for ACT Policy execution completion
        if self._waiting_policy:
            if self.ctrl.estop or self.ctrl.safe_stop_msg:
                self._waiting_policy = False
                self.ctrl.policy.stop("E-STOP / SAFE_STOP")
                self.stop(self.ctrl.safe_stop_msg or "E-STOP 발동")
                return
            if self.ctrl.policy.state in ("IDLE", "ERROR"):
                err = self.ctrl.policy.last_msg if self.ctrl.policy.state == "ERROR" else ""
                self._waiting_policy = False
                if err:
                    self.stop(f"ACT 정책 오류: {err}")
                    return
                self.ctrl.status_text = "ACT 정책 완료"
                self._finish_or_advance_pc(cmds)
                if self.status == "STEPPING":
                    self.status = "PAUSED"
                    self.active_idx = self.pc if self.pc < len(cmds) else -1
                self.ctrl._notify()
            return

        # 2. Wait for timer / gripper settle completion
        if self._wait_remaining_s > 0.0:
            self._wait_remaining_s = max(0.0, self._wait_remaining_s - dt)
            if self._wait_remaining_s <= 0.0:
                self._finish_or_advance_pc(cmds)
                if self.status == "STEPPING":
                    self.status = "PAUSED"
                    self.active_idx = self.pc if self.pc < len(cmds) else -1
                self.ctrl._notify()
            return

        # 2b. Wait for digital input (non-blocking; Pause/Stop work mid-wait)
        if self._wait_di is not None:
            w = self._wait_di
            try:
                hit = self.ctrl.io.get_di(w["ch"]) == w["val"]
            except ValueError as exc:
                self._wait_di = None
                self.stop(str(exc))
                self.ctrl._notify()
                return
            timed_out = False
            if not hit:
                w["elapsed"] += dt
                timed_out = w["timeout"] > 0 and w["elapsed"] >= w["timeout"]
            if hit or timed_out:
                self._wait_di = None
                if timed_out:
                    msg = f"wait_digital_input(DI {w['ch']}, {'ON' if w['val'] else 'OFF'}) 타임아웃 {w['timeout']:.1f}s"
                    if not w["cont"]:
                        self.stop(f"#{w['idx'] + 1} WAIT_DI: {msg}")
                        self.ctrl._notify()
                        return
                    self.variables["io_timeout"] = 1
                    self.ctrl._log(f"{msg} → 계속 진행 (io_timeout=1)", "WARN")
                else:
                    self.variables["io_timeout"] = 0
                self.ctrl.status_text = "프로그램 실행 중"
                self._finish_or_advance_pc(cmds)
                if self.status == "STEPPING":
                    self.status = "PAUSED"
                    self.active_idx = self.pc if self.pc < len(cmds) else -1
            self.ctrl._notify()
            return

        # 3. Dispatch next executable command
        for _ in range(64):
            self._finish_or_advance_pc(cmds)
            if self.status not in ("RUNNING", "STEPPING") or self.pc >= len(cmds):
                self.ctrl._notify()
                return

            idx = self.pc
            cmd = cmds[idx]
            ctype = str(cmd.get("type", "")).upper()
            p = cmd.get("params") or {}

            # Skip suppressed commands (and entire body if header is IF/ELSE/REPEAT)
            if cmd.get("suppressed"):
                if ctype in ("IF", "ELSE", "REPEAT"):
                    self.pc = self._find_block_end(cmds, idx)
                else:
                    self.pc = idx + 1
                continue

            self.active_idx = idx
            ok, err, is_blocking = self._exec_command(cmds, idx, ctype, p)
            if not ok:
                self.stop(f"#{idx + 1} {ctype}: {err}")
                self.ctrl._notify()
                return

            if is_blocking:
                self.ctrl._notify()
                return

            self._finish_or_advance_pc(cmds)
            if self.status == "STEPPING":
                self.status = "PAUSED"
                self.ctrl._notify()
                return

    def _exec_command(
        self,
        cmds: List[Dict[str, Any]],
        idx: int,
        ctype: str,
        p: Dict[str, Any],
    ) -> Tuple[bool, str, bool]:
        """Returns (ok, error_msg, is_blocking)."""
        if ctype == "MOVE_J":
            mod = str(p.get("mod", "ABS")).upper()
            vel = float(p.get("vel", self._velj))
            acc = float(p.get("acc", self._accj))
            r = float(p.get("r", 0.0))
            if p.get("target_mode", "pose") == "pose" and p.get("target"):
                name = str(p["target"])
                pdata = self.ctrl.workcell["poses"].get(name)
                if not pdata:
                    return False, f"포즈 '{name}' 없음", False
                goal_q = list(pdata["q_deg"])
                lbl = f"MoveJ {name}"
            else:
                q_in = [float(v) for v in p.get("q_deg", [0, 0, 0, 0, 0])[:5]]
                goal_q = [self.ctrl.q_deg[j] + q_in[j] for j in range(5)] if mod == "REL" else q_in
                lbl = "MoveJ Direct"
            ok, msg = self.ctrl.start_movej(goal_q, vel_deg_s=vel, acc_deg_s2=acc, blend_r_mm=r, label=lbl)
            if not ok:
                return False, msg, False
            self.pc = idx + 1
            self._waiting_motion = True
            return True, "", True

        if ctype == "MOVE_L":
            mod = str(p.get("mod", "ABS")).upper()
            ref = str(p.get("ref", self._ref_frame))
            vel = float(p.get("vel", self._velx))
            acc = float(p.get("acc", self._accx))
            r = float(p.get("r", 0.0))
            if p.get("target_mode") == "expr":
                try:
                    px = self._eval(str(p.get("expr", "")))
                except Exception as exc:
                    return False, f"목표 식 오류: {exc}", False
                if not isinstance(px, (list, tuple)) or len(px) < 5 or not all(isinstance(v, (int, float)) for v in px[:5]):
                    return False, "목표 posx 없음 (비전 미검출/미캘리브레이션?)", False
                ok, msg = self.ctrl.start_movel([float(v) for v in px[:5]], ref_frame=ref, mod=mod, vel_mm_s=vel, acc_mm_s2=acc, blend_r_mm=r, label=f"MoveL expr({ref})")
            elif p.get("target_mode", "direct") == "pose" and p.get("target"):
                name = str(p["target"])
                pdata = self.ctrl.workcell["poses"].get(name)
                if not pdata:
                    return False, f"포즈 '{name}' 없음", False
                from ..motion.kinematics import forward_kinematics
                _, target_base = forward_kinematics(pdata["q_deg"], self.ctrl._active_tcp_xyz())
                ok, msg = self.ctrl.start_movel(target_base, ref_frame="Base", mod="ABS", vel_mm_s=vel, acc_mm_s2=acc, blend_r_mm=r, label=f"MoveL {name}")
            else:
                px = [float(v) for v in p.get("posx", [0, 0, 0, 0, 0])[:5]]
                ok, msg = self.ctrl.start_movel(px, ref_frame=ref, mod=mod, vel_mm_s=vel, acc_mm_s2=acc, blend_r_mm=r, label=f"MoveL {mod}({ref})")
            if not ok:
                return False, msg, False
            self.pc = idx + 1
            self._waiting_motion = True
            return True, "", True

        if ctype == "GRIPPER":
            pos = float(p.get("pos_deg", 8.0 if str(p.get("action", "grasp")).lower() == "grasp" else 45.0))
            ok, msg = self.ctrl.set_gripper(pos)
            if not ok:
                return False, msg, False
            self.pc = idx + 1
            self._wait_remaining_s = 0.25
            return True, "", True

        if ctype == "WAIT":
            sec = max(0.05, float(p.get("sec", 0.5)))
            self.pc = idx + 1
            self._wait_remaining_s = sec
            self.ctrl.status_text = f"대기 중 ({sec:.2f}s)"
            return True, "", True

        if ctype == "SET_REF":
            self._ref_frame = str(p.get("ref", "Base")).replace("DR_", "").capitalize()
            self.pc = idx + 1
            return True, "", False

        if ctype == "SET_TCP":
            ok, msg = self.ctrl.set_active_tcp(str(p.get("name", "Gripper_TCP")))
            if not ok:
                return False, msg, False
            self.pc = idx + 1
            return True, "", False

        if ctype == "SET_VEL":
            self._velj = float(p.get("velj", self._velj))
            self._accj = float(p.get("accj", self._accj))
            self._velx = float(p.get("velx", self._velx))
            self._accx = float(p.get("accx", self._accx))
            self.pc = idx + 1
            return True, "", False

        if ctype == "SET_VAR":
            name = str(p.get("name", "x")).strip()
            try:
                val = self._eval(str(p.get("expr", "0")))
            except Exception as exc:
                return False, f"변수 식 오류: {exc}", False
            self.variables[name] = val
            self.pc = idx + 1
            return True, "", False

        if ctype == "IF":
            try:
                cond_val = bool(self._eval(str(p.get("cond", "False"))))
            except Exception as exc:
                return False, f"조건식 오류: {exc}", False
            if_end = self._find_block_end(cmds, idx)
            else_idx = self._find_matching_else(cmds, idx, if_end)
            if cond_val:
                self.pc = idx + 1
            else:
                self.pc = (else_idx + 1) if else_idx is not None else if_end
            return True, "", False

        if ctype == "ELSE":
            # Only reached when IF branch finished naturally -> skip ELSE body
            self.pc = self._find_block_end(cmds, idx)
            return True, "", False

        if ctype == "REPEAT":
            times = max(1, int(p.get("times", 1)))
            end_pc = self._find_block_end(cmds, idx)
            if end_pc > idx + 1:
                self._loop_stack.append({"body_start": idx + 1, "end_pc": end_pc, "remaining": times})
                self.pc = idx + 1
            else:
                self.pc = end_pc
            return True, "", False

        if ctype == "LOG":
            self.ctrl._log(f"[Task] {p.get('msg', '')}", "INFO")
            self.pc = idx + 1
            return True, "", False

        if ctype == "SET_DO":
            try:
                self.ctrl.io.set_do(p.get("ch", 1), p.get("val", 1))
            except ValueError as exc:
                return False, str(exc), False
            self.ctrl._log(f"set_digital_output(DO {int(p.get('ch', 1))}, {'ON' if parse_onoff(p.get('val', 1)) else 'OFF'})", "INFO")
            self.pc = idx + 1
            return True, "", False

        if ctype == "WAIT_DI":
            try:
                ch = self.ctrl.io._check(p.get("ch", 1))
            except ValueError as exc:
                return False, str(exc), False
            val = parse_onoff(p.get("val", 1))
            timeout = max(0.0, float(p.get("timeout", 5.0)))
            self.pc = idx + 1
            if self.ctrl.io.get_di(ch) == val:
                self.variables["io_timeout"] = 0
                return True, "", False
            self._wait_di = {"ch": ch, "val": val, "timeout": timeout, "elapsed": 0.0,
                             "cont": bool(p.get("continue_on_timeout", False)), "idx": idx}
            self.ctrl.status_text = f"DI {ch} {'ON' if val else 'OFF'} 대기 중"
            return True, "", True

        if ctype == "VISION":
            ok, msg, res = self.ctrl.vision.inspect(str(p.get("job", "job_top")))
            if not ok:
                return False, msg, False
            assert res is not None
            self.variables[str(p.get("var", "vision") or "vision")] = res
            self.ctrl._log(
                f"[Vision] {res['job']}: {msg} (검출 {res['count']}개)" + (f" → x={res['x']} y={res['y']} roll={res['roll']}" if res.get("posx") else ""),
                "OK" if res["passed"] else "WARN",
            )
            self.pc = idx + 1
            return True, "", False

        if ctype == "RUN_POLICY":
            model = str(p.get("model", "act_stack_box_v2"))
            ckpt = str(p.get("checkpoint", "060000"))
            dur = float(p.get("duration_s", 15.0))
            pub = bool(p.get("publish_to_robot", True))
            ok, msg = self.ctrl.start_policy(model, ckpt, dur, publish_to_robot=pub)
            if not ok:
                return False, msg, False
            self.pc = idx + 1
            self._waiting_policy = True
            self.ctrl.status_text = f"ACT 실행 중: {model} ({ckpt})"
            return True, "", True

        return False, f"알 수 없는 명령: {ctype}", False

    def snapshot(self) -> Dict[str, Any]:
        return {
            "status": self.status,
            "repeat_mode": self.repeat_mode,
            "active_idx": self.active_idx,
            "pc": self.pc,
            "error_msg": self.error_msg,
            "variables": dict(self.variables),
            "wait_di": (
                {"ch": self._wait_di["ch"], "val": self._wait_di["val"],
                 "remaining": round(max(0.0, self._wait_di["timeout"] - self._wait_di["elapsed"]), 1) if self._wait_di["timeout"] > 0 else None}
                if self._wait_di else None
            ),
            "ref_frame": self._ref_frame,
            "cycle_count": self.cycle_count,
            "total_time_s": round(self.total_time_s, 2),
            "cycle_time_s": round(self.cycle_time_s, 2),
        }
