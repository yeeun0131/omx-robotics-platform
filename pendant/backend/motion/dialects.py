"""Vendor-Neutral Program IR & Bidirectional Script Dialect Adapter.

Supported dialects:
  - doosan     (Doosan DRL — default)
  - hanwha     (Hanwha Robotics HCR Rodi)
  - ur         (Universal Robots URScript)
  - hyundai    (Hyundai Robotics Hi6 HRScript)
  - neuromeka  (Neuromeka Indy Conty)
  - rainbow    (Rainbow Robotics RB Script)

Strictly safe parsing using `ast.parse(..., mode="eval")` — never uses eval() or exec().
"""

from __future__ import annotations

import ast
import copy
import re
from typing import Any, Dict, List, Optional, Tuple

SUPPORTED_VENDORS: Tuple[str, ...] = ("doosan", "hanwha", "ur", "hyundai", "neuromeka", "rainbow")

VENDOR_LABELS: Dict[str, str] = {
    "doosan": "Doosan DRL",
    "hanwha": "Hanwha Rodi Script",
    "ur": "URScript",
    "hyundai": "Hyundai HRScript",
    "neuromeka": "Neuromeka Indy Script",
    "rainbow": "Rainbow RB Script",
}

SUPPORTED_CMD_TYPES = {
    "MOVE_J",
    "MOVE_L",
    "GRIPPER",
    "WAIT",
    "SET_REF",
    "SET_TCP",
    "SET_VEL",
    "SET_VAR",
    "IF",
    "ELSE",
    "REPEAT",
    "LOG",
    "SET_DO",
    "WAIT_DI",
    "VISION",
    "RUN_POLICY",
}

_SUPP_PREFIX = "# [SUPPRESSED] "


def make_default_params(cmd_type: str) -> Dict[str, Any]:
    defaults: Dict[str, Dict[str, Any]] = {
        "MOVE_J": {"target_mode": "pose", "target": "P1_Home", "q_deg": [0, -45, 45, 90, 0], "vel": 60, "acc": 80, "r": 0, "mod": "ABS"},
        "MOVE_L": {"target_mode": "direct", "target": "P4_Inspect_Ready", "posx": [0, 0, -20, 0, 0], "vel": 50, "acc": 100, "r": 0, "ref": "Base", "mod": "REL"},
        "GRIPPER": {"action": "grasp", "pos_deg": 8},
        "WAIT": {"sec": 0.5},
        "SET_REF": {"ref": "Base"},
        "SET_TCP": {"name": "Gripper_TCP"},
        "SET_VEL": {"velj": 60, "accj": 80, "velx": 50, "accx": 100},
        "SET_VAR": {"name": "count", "expr": "count + 1"},
        "IF": {"cond": "count >= 1"},
        "ELSE": {},
        "REPEAT": {"times": 2},
        "LOG": {"msg": "Step reached"},
        "SET_DO": {"ch": 1, "val": 1},
        "WAIT_DI": {"ch": 1, "val": 1, "timeout": 5.0},
        "VISION": {"job": "default_job"},
        "RUN_POLICY": {"model": "act_stack_box_v2", "checkpoint": "060000", "duration_s": 15.0, "publish_to_robot": True},
    }
    return copy.deepcopy(defaults.get(cmd_type, {}))


def _fmt_num(v: Any) -> str:
    try:
        fv = float(v)
    except (TypeError, ValueError):
        return str(v)
    if abs(fv - round(fv)) < 1e-6:
        return str(int(round(fv)))
    return f"{fv:.2f}".rstrip("0").rstrip(".")


def _fmt_list(vals: List[Any], scale: float = 1.0, decimals: int = 2) -> str:
    out = []
    for v in vals:
        fv = float(v) * scale
        if decimals == 0:
            out.append(str(int(round(fv))))
        else:
            s = f"{fv:.{decimals}f}"
            if decimals <= 2:
                s = s.rstrip("0").rstrip(".") or "0"
            out.append(s)
    return ", ".join(out)


def _format_cmd(cmd: Dict[str, Any], vendor: str) -> str:
    ctype = str(cmd.get("type", "LOG")).upper()
    p = cmd.get("params") or {}
    v = vendor if vendor in SUPPORTED_VENDORS else "doosan"

    if ctype == "MOVE_J":
        tmode = p.get("target_mode", "pose")
        vel = _fmt_num(p.get("vel", 60))
        acc = _fmt_num(p.get("acc", 80))
        r = _fmt_num(p.get("r", 0))
        mod = str(p.get("mod", "ABS")).upper()
        if tmode == "pose" and p.get("target"):
            tgt = str(p["target"])
        else:
            q = p.get("q_deg", [0, 0, 0, 0, 0])
            if v == "doosan":
                tgt = f"posj({_fmt_list(q)})"
            elif v == "hanwha":
                tgt = f"PosJ({_fmt_list(q)})"
            elif v == "ur":
                tgt = f"[{_fmt_list(q, math.pi / 180.0, 3)}]"
            else:
                tgt = f"[{_fmt_list(q)}]"

        if v == "doosan":
            extra = ", mod=DR_MV_MOD_REL" if mod == "REL" else ""
            return f"movej({tgt}, vel={vel}, acc={acc}, r={r}{extra})"
        if v == "hanwha":
            extra = ", mode=REL" if mod == "REL" else ""
            return f"MoveJ({tgt}, spd={vel}, acc={acc}, blend={r}{extra})"
        if v == "ur":
            va = float(p.get("acc", 80)) * math.pi / 180.0
            vv = float(p.get("vel", 60)) * math.pi / 180.0
            rm = float(p.get("r", 0)) * 0.001
            return f"movej({tgt}, a={va:.2f}, v={vv:.2f}, r={rm:.3f})"
        prefix = {"hyundai": "HR_MoveJ", "neuromeka": "Indy_MoveJ", "rainbow": "RB_MoveJ"}[v]
        return f"{prefix}({tgt}, v={vel}, a={acc}, r={r}, mod='{mod}')"

    if ctype == "MOVE_L":
        tmode = p.get("target_mode", "direct")
        vel = _fmt_num(p.get("vel", 50))
        acc = _fmt_num(p.get("acc", 100))
        r = _fmt_num(p.get("r", 0))
        ref = str(p.get("ref", "Base")).replace("DR_", "").capitalize()
        mod = str(p.get("mod", "ABS")).upper()
        if tmode == "pose" and p.get("target"):
            tgt = str(p["target"])
        elif tmode == "expr" and p.get("expr"):
            tgt = str(p["expr"])
        else:
            px = p.get("posx", [0, 0, 0, 0, 0])
            if v == "doosan":
                tgt = f"posx({_fmt_list(px)})"
            elif v == "hanwha":
                tgt = f"PosX({_fmt_list(px)})"
            elif v == "ur":
                p_m = [float(px[0]) * 0.001, float(px[1]) * 0.001, float(px[2]) * 0.001, float(px[3]) * math.pi / 180.0, float(px[4]) * math.pi / 180.0, 0.0]
                tgt = f"p[{_fmt_list(p_m, 1.0, 3)}]"
            else:
                tgt = f"[{_fmt_list(px)}]"

        if v == "doosan":
            extra = ", mod=DR_MV_MOD_REL" if mod == "REL" else ""
            return f"movel({tgt}, vel={vel}, acc={acc}, r={r}, ref=DR_{ref.upper()}{extra})"
        if v == "hanwha":
            extra = ", mode=REL" if mod == "REL" else ""
            return f"MoveL({tgt}, spd={vel}, acc={acc}, frame={ref.upper()}{extra})"
        if v == "ur":
            va = float(p.get("acc", 100)) * 0.001
            vv = float(p.get("vel", 50)) * 0.001
            rm = float(p.get("r", 0)) * 0.001
            return f"movel({tgt}, a={va:.2f}, v={vv:.2f}, r={rm:.3f})"
        prefix = {"hyundai": "HR_MoveL", "neuromeka": "Indy_MoveL", "rainbow": "RB_MoveL"}[v]
        return f"{prefix}({tgt}, v={vel}, a={acc}, ref='{ref}', mod='{mod}')"

    if ctype == "GRIPPER":
        act = str(p.get("action", "grasp")).lower()
        pos = _fmt_num(p.get("pos_deg", 8 if act == "grasp" else 45))
        if v == "doosan":
            return f"gripper_grasp({pos})" if act == "grasp" else f"gripper_release({pos})"
        if v == "hanwha":
            return f"GripperClose({pos})" if act == "grasp" else f"GripperOpen({pos})"
        if v == "ur":
            return f"rq_move_and_wait({pos})"
        return f"gripper({pos})"

    if ctype == "WAIT":
        sec = _fmt_num(p.get("sec", 0.5))
        if v == "ur":
            return f"sleep({sec})"
        if v == "hanwha":
            return f"Wait({sec})"
        return f"wait({sec})"

    if ctype == "SET_REF":
        ref = str(p.get("ref", "Base")).replace("DR_", "").capitalize()
        if v == "doosan":
            return f"set_ref_coord(DR_{ref.upper()})"
        if v == "hanwha":
            return f"SetCoord({ref.upper()})"
        return f'set_ref_coord("{ref}")'

    if ctype == "SET_TCP":
        name = str(p.get("name", "Gripper_TCP"))
        return f'SetTCP("{name}")' if v == "hanwha" else f'set_tcp("{name}")'

    if ctype == "SET_VEL":
        vj = _fmt_num(p.get("velj", 60))
        aj = _fmt_num(p.get("accj", 80))
        vx = _fmt_num(p.get("velx", 50))
        ax = _fmt_num(p.get("accx", 100))
        return f"set_velj({vj}); set_accj({aj}); set_velx({vx}); set_accx({ax})"

    if ctype == "SET_VAR":
        return f"{p.get('name', 'x')} = {p.get('expr', '0')}"

    if ctype == "IF":
        return f"if {p.get('cond', 'True')}:"

    if ctype == "ELSE":
        return "else:"

    if ctype == "REPEAT":
        times = _fmt_num(p.get("times", 2))
        if v == "hanwha":
            return f"Repeat({times}):"
        return f"for _rep in range({times}):"

    if ctype == "LOG":
        msg = str(p.get("msg", "")).replace('"', '\\"')
        if v == "hanwha":
            return f'RodiLog("{msg}")'
        if v == "ur":
            return f'textmsg("{msg}")'
        return f'tp_log("{msg}")'

    if ctype == "SET_DO":
        ch = int(p.get("ch", 1))
        val = int(bool(p.get("val", 1)))
        if v == "doosan":
            return f"set_digital_output({ch}, {'ON' if val else 'OFF'})"
        if v == "hanwha":
            return f"SetDO({ch}, {'HIGH' if val else 'LOW'})"
        if v == "ur":
            return f"set_standard_digital_out({ch}, {'True' if val else 'False'})"
        return f"set_do({ch}, {val})"

    if ctype == "WAIT_DI":
        ch = int(p.get("ch", 1))
        val = int(bool(p.get("val", 1)))
        to = _fmt_num(p.get("timeout", 5.0))
        if v == "doosan":
            cont = ", continue_on_timeout=True" if p.get("continue_on_timeout") else ""
            return f"wait_digital_input({ch}, {'ON' if val else 'OFF'}, timeout={to}{cont})"
        if v == "hanwha":
            return f"WaitDI({ch}, {'HIGH' if val else 'LOW'}, {to})"
        return f"wait_di({ch}, {val}, timeout={to})"

    if ctype == "VISION":
        job = str(p.get("job", "default_job"))
        return f'{p.get("var", "vision")} = vision_inspect("{job}")'

    if ctype == "RUN_POLICY":
        model = str(p.get("model", "act_stack_box_v2"))
        ckpt = str(p.get("checkpoint", "060000"))
        dur = _fmt_num(p.get("duration_s", 15.0))
        return f'run_policy("{model}", ckpt="{ckpt}", duration={dur})'

    return f"# {ctype}"


import math  # noqa: E402


def ir_to_script(program: Dict[str, Any], vendor: str = "doosan") -> Tuple[str, Dict[int, int]]:
    """Transpile standard IR program dict to vendor script + {cmd_idx: 1-based line number}."""
    v = vendor if vendor in SUPPORTED_VENDORS else "doosan"
    header = [
        f"# Program: {program.get('name', 'Untitled')}  [{VENDOR_LABELS[v]}]",
        f"# Generated from Vendor-Neutral IR (Phase 2)",
    ]
    lines: List[str] = list(header)
    line_map: Dict[int, int] = {}

    for idx, cmd in enumerate(program.get("commands", [])):
        indent = "    " * max(0, int(cmd.get("indent", 0)))
        code = _format_cmd(cmd, v)
        if cmd.get("suppressed"):
            lines.append(f"{indent}{_SUPP_PREFIX}{code}")
        else:
            lines.append(f"{indent}{code}")
        line_map[idx] = len(lines)  # 1-based

    return "\n".join(lines), line_map


# ---------------- Safe AST Script Parser ----------------
def _eval_ast_literal(node: ast.AST) -> Any:
    """Safely extract literal values, identifier names, or posj/posx tuples from AST."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub) and isinstance(node.operand, ast.Constant):
        return -node.operand.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.UAdd) and isinstance(node.operand, ast.Constant):
        return +node.operand.value
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, (ast.List, ast.Tuple)):
        return [_eval_ast_literal(e) for e in node.elts]
    if isinstance(node, ast.Subscript):
        return ("__expr__", ast.unparse(node))
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        fname = node.func.id
        if fname in ("posj", "PosJ", "posx", "PosX"):
            return ("__vec__", fname.lower(), [_eval_ast_literal(a) for a in node.args])
    raise ValueError(f"지원하지 않는 인자 표현식: {ast.dump(node)}")


def _parse_ref(val: Any) -> str:
    s = str(val).replace("DR_", "").replace("'", "").replace('"', "").strip().lower()
    if s == "tool":
        return "Tool"
    if s == "user":
        return "User"
    return "Base"


def _parse_mod(val: Any) -> str:
    s = str(val).upper()
    return "REL" if "REL" in s else "ABS"


def _parse_bool_flag(val: Any) -> int:
    s = str(val).upper()
    if s in ("0", "OFF", "LOW", "FALSE"):
        return 0
    return 1


def _parse_statement(stmt: str, vendor: str) -> Tuple[str, Dict[str, Any]]:
    """Parse a single non-empty script statement into (cmd_type, params)."""
    s = stmt.strip()
    if s == "else:":
        return "ELSE", {}

    if s.startswith("if ") and s.endswith(":"):
        return "IF", {"cond": s[3:-1].strip()}

    m_rep = re.match(r"^(?:for\s+\w+\s+in\s+range|Repeat|repeat)\s*\((.+)\)\s*:$", s)
    if m_rep:
        times = int(float(m_rep.group(1).strip()))
        return "REPEAT", {"times": max(1, times)}

    # Assignment (exclude == != <= >=)
    if "=" in s and not re.match(r"^[A-Za-z_]\w*\s*\(", s):
        m_asg = re.match(r"^([A-Za-z_]\w*)\s*=\s*(.+)$", s)
        if m_asg:
            lhs, rhs = m_asg.group(1), m_asg.group(2).strip()
            if "vision_inspect" in rhs:
                m_vis = re.search(r'vision_inspect\s*\(\s*["\']([^"\']*)["\']\s*\)', rhs)
                return "VISION", {"job": m_vis.group(1) if m_vis else "default_job", "var": lhs}
            return "SET_VAR", {"name": lhs, "expr": rhs}

    # Parse single function call via AST
    tree = ast.parse(s, mode="eval")
    if not isinstance(tree.body, ast.Call) or not isinstance(tree.body.func, ast.Name):
        raise ValueError(f"해석할 수 없는 구문: {s}")
    fn = tree.body.func.id
    args = [_eval_ast_literal(a) for a in tree.body.args]
    kw = {k.arg: _eval_ast_literal(k.value) for k in tree.body.keywords if k.arg}
    fn_low = fn.lower()

    if fn_low in ("movej", "hr_movej", "indy_movej", "rb_movej"):
        raw_t = args[0] if args else "P1_Home"
        params: Dict[str, Any] = {
            "vel": float(kw.get("vel", kw.get("spd", kw.get("v", 60)))),
            "acc": float(kw.get("acc", kw.get("a", 80))),
            "r": float(kw.get("r", kw.get("blend", 0))),
            "mod": _parse_mod(kw.get("mod", kw.get("mode", "ABS"))),
        }
        if vendor == "ur":
            params["vel"] = round(params["vel"] * 180.0 / math.pi, 1)
            params["acc"] = round(params["acc"] * 180.0 / math.pi, 1)
            params["r"] = round(params["r"] * 1000.0, 1)
        if isinstance(raw_t, tuple) and raw_t[0] == "__vec__":
            params["target_mode"] = "direct"
            params["q_deg"] = [float(x) for x in raw_t[2][:5]]
        elif isinstance(raw_t, list):
            params["target_mode"] = "direct"
            scale = (180.0 / math.pi) if vendor == "ur" else 1.0
            params["q_deg"] = [round(float(x) * scale, 2) for x in raw_t[:5]]
        else:
            params["target_mode"] = "pose"
            params["target"] = str(raw_t)
        return "MOVE_J", params

    if fn_low in ("movel", "hr_movel", "indy_movel", "rb_movel"):
        raw_t = args[0] if args else "P1_Home"
        params = {
            "vel": float(kw.get("vel", kw.get("spd", kw.get("v", 50)))),
            "acc": float(kw.get("acc", kw.get("a", 100))),
            "r": float(kw.get("r", kw.get("blend", 0))),
            "ref": _parse_ref(kw.get("ref", kw.get("frame", "Base"))),
            "mod": _parse_mod(kw.get("mod", kw.get("mode", "ABS"))),
        }
        if vendor == "ur":
            params["vel"] = round(params["vel"] * 1000.0, 1)
            params["acc"] = round(params["acc"] * 1000.0, 1)
            params["r"] = round(params["r"] * 1000.0, 1)
        if isinstance(raw_t, tuple) and raw_t[0] == "__expr__":
            params["target_mode"] = "expr"
            params["expr"] = raw_t[1]
        elif isinstance(raw_t, tuple) and raw_t[0] == "__vec__":
            params["target_mode"] = "direct"
            params["posx"] = [float(x) for x in raw_t[2][:5]]
        elif isinstance(raw_t, list):
            params["target_mode"] = "direct"
            params["posx"] = [float(x) for x in raw_t[:5]]
        else:
            params["target_mode"] = "pose"
            params["target"] = str(raw_t)
        return "MOVE_L", params

    if fn_low in ("gripper_grasp", "gripperclose"):
        return "GRIPPER", {"action": "grasp", "pos_deg": float(args[0]) if args else 8.0}
    if fn_low in ("gripper_release", "gripperopen"):
        return "GRIPPER", {"action": "release", "pos_deg": float(args[0]) if args else 45.0}
    if fn_low in ("rq_move_and_wait", "gripper"):
        pos = float(args[0]) if args else 45.0
        return "GRIPPER", {"action": "grasp" if pos < 20.0 else "release", "pos_deg": pos}
    if fn_low in ("wait", "sleep"):
        return "WAIT", {"sec": float(args[0]) if args else 0.5}
    if fn_low in ("set_ref_coord", "setcoord"):
        return "SET_REF", {"ref": _parse_ref(args[0] if args else "Base")}
    if fn_low in ("set_tcp", "settcp"):
        return "SET_TCP", {"name": str(args[0]) if args else "Gripper_TCP"}
    if fn_low in ("tp_log", "rodilog", "textmsg"):
        return "LOG", {"msg": str(args[0]) if args else ""}
    if fn_low in ("set_digital_output", "setdo", "set_standard_digital_out", "set_do"):
        return "SET_DO", {"ch": int(args[0]) if args else 1, "val": _parse_bool_flag(args[1] if len(args) > 1 else 1)}
    if fn_low in ("wait_digital_input", "waitdi", "wait_di"):
        to = float(kw.get("timeout", args[2] if len(args) > 2 else 5.0))
        return "WAIT_DI", {"ch": int(args[0]) if args else 1, "val": _parse_bool_flag(args[1] if len(args) > 1 else 1), "timeout": to, **({"continue_on_timeout": True} if kw.get("continue_on_timeout") else {})}
    if fn_low in ("run_policy", "runpolicy"):
        model = str(args[0]) if args else str(kw.get("model", "act_stack_box_v2"))
        ckpt = str(kw.get("ckpt", kw.get("checkpoint", args[1] if len(args) > 1 else "060000")))
        dur = float(kw.get("duration", kw.get("duration_s", args[2] if len(args) > 2 else 15.0)))
        return "RUN_POLICY", {"model": model, "checkpoint": ckpt, "duration_s": dur, "publish_to_robot": True}

    raise ValueError(f"지원하지 않는 명령어: {fn}()")


def script_to_ir(
    script_text: str,
    vendor: str = "doosan",
    existing_program: Optional[Dict[str, Any]] = None,
) -> Tuple[Optional[Dict[str, Any]], str]:
    """Safely parse vendor script text back into standard IR program dict."""
    v = vendor if vendor in SUPPORTED_VENDORS else "doosan"
    base = copy.deepcopy(existing_program) if existing_program else {"name": "Task_Custom", "description": "", "commands": []}
    commands: List[Dict[str, Any]] = []
    next_id = 1

    for line_no, raw_line in enumerate(script_text.splitlines(), start=1):
        stripped = raw_line.strip()
        if not stripped:
            continue
        suppressed = False
        if stripped.startswith(_SUPP_PREFIX):
            suppressed = True
            inner = stripped[len(_SUPP_PREFIX):].strip()
        elif stripped.startswith("#"):
            continue
        else:
            inner = stripped

        leading = len(raw_line) - len(raw_line.lstrip(" "))
        indent = max(0, leading // 4)

        # Support chained set_velj(...); set_accj(...); ...
        if inner.startswith("set_velj(") and ";" in inner:
            nums = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", inner)]
            params = {
                "velj": nums[0] if len(nums) > 0 else 60,
                "accj": nums[1] if len(nums) > 1 else 80,
                "velx": nums[2] if len(nums) > 2 else 50,
                "accx": nums[3] if len(nums) > 3 else 100,
            }
            commands.append({"id": next_id, "type": "SET_VEL", "indent": indent, "suppressed": suppressed, "params": params})
            next_id += 1
            continue

        # Support UR p[...] literal by converting to [x,y,z,rx,ry,rz] before AST parsing
        if v == "ur":
            inner = re.sub(r"\bp\[", "[", inner)

        try:
            ctype, params = _parse_statement(inner, v)
        except Exception as exc:
            return None, f"{line_no}번 줄 오류: {exc}"

        commands.append({"id": next_id, "type": ctype, "indent": indent, "suppressed": suppressed, "params": params})
        next_id += 1

    base["commands"] = commands
    return base, ""
