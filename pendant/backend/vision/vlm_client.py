"""Local Ollama VLM client for OMX Vision Studio — zero external dependencies.

Talks to the local Ollama HTTP API (default http://127.0.0.1:11434):
  - status()        : check server reachability & installed models (cached)
  - ask()           : free-form visual Q&A on a PIL.Image
  - inspect_image() : structured PASS/FAIL + bounding-box inspection for VisionManager
"""

from __future__ import annotations

import base64
import io
import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from PIL import Image

DEFAULT_OLLAMA_HOST = os.environ.get("OLLAMA_HOST", "http://127.0.0.1:11434").rstrip("/")
DEFAULT_VLM_MODEL = os.environ.get("OMX_VLM_MODEL", "qwen3.5:9b")


def _encode_jpeg_b64(img: Image.Image, max_side: int = 640, quality: int = 85) -> str:
    rgb = img.convert("RGB")
    w, h = rgb.size
    if max(w, h) > max_side:
        scale = max_side / float(max(w, h))
        rgb = rgb.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.BILINEAR)
    buf = io.BytesIO()
    rgb.save(buf, "JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _extract_json(text: str) -> Dict[str, Any]:
    """Parse JSON object from model output, tolerating markdown fences or surrounding prose."""
    s = (text or "").strip()
    if not s:
        return {}
    # Strip fenced code block if present
    fence = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", s, re.DOTALL)
    if fence:
        s = fence.group(1)
    try:
        parsed = json.loads(s)
        return parsed if isinstance(parsed, dict) else {}
    except json.JSONDecodeError:
        pass
    # Fallback: find outermost { ... }
    start, end = s.find("{"), s.rfind("}")
    if start >= 0 and end > start:
        try:
            parsed = json.loads(s[start : end + 1])
            return parsed if isinstance(parsed, dict) else {}
        except json.JSONDecodeError:
            pass
    return {}


def parse_vlm_inspection(
    raw_text: str,
    img_size: Tuple[int, int],
    coord_scale: str = "norm1000",
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Convert raw VLM JSON text into VisionManager object dicts + metadata.

    coord_scale:
      - "norm1000" (default, Qwen-VL native): [0..1000] normalized coordinates (also accepts [0..1])
      - "pixel"                             : raw pixel coordinates [0..W, 0..H] (also accepts [0..1])
    """
    W, H = img_size
    data = _extract_json(raw_text)
    summary = str(data.get("summary") or "").strip()
    top_passed = data.get("passed")
    raw_objs = data.get("objects")
    if not isinstance(raw_objs, list):
        raw_objs = []

    objs: List[Dict[str, Any]] = []
    for item in raw_objs:
        if not isinstance(item, dict):
            continue
        bbox = item.get("bbox")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            try:
                x1, y1, x2, y2 = [float(v) for v in bbox]
            except (TypeError, ValueError):
                continue
            max_abs = max(abs(x1), abs(y1), abs(x2), abs(y2))
            if max_abs <= 1.05:
                x1, x2 = x1 * W, x2 * W
                y1, y2 = y1 * H, y2 * H
            elif coord_scale == "norm1000":
                x1, x2 = x1 * W / 1000.0, x2 * W / 1000.0
                y1, y2 = y1 * H / 1000.0, y2 * H / 1000.0
            x1, x2 = sorted((max(0.0, min(float(W), x1)), max(0.0, min(float(W), x2))))
            y1, y2 = sorted((max(0.0, min(float(H), y1)), max(0.0, min(float(H), y2))))
            bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            box_out: Optional[List[float]] = [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)]
        elif "u" in item and "v" in item:
            try:
                u, v = float(item["u"]), float(item["v"])
            except (TypeError, ValueError):
                continue
            max_abs = max(abs(u), abs(v))
            if max_abs <= 1.05:
                u, v = u * W, v * H
            elif coord_scale == "norm1000":
                u, v = u * W / 1000.0, v * H / 1000.0
            u = max(0.0, min(float(W), u))
            v = max(0.0, min(float(H), v))
            bw, bh = 40.0, 40.0
            box_out = [round(max(0.0, u - 20.0), 1), round(max(0.0, v - 20.0), 1),
                       round(min(float(W), u + 20.0), 1), round(min(float(H), v + 20.0), 1)]
        else:
            continue

        passed = bool(item.get("pass", True if top_passed is None else top_passed))
        reason = str(item.get("reason") or "").strip()
        reasons = [reason] if (not passed and reason) else ([] if passed else ["VLM 불량 판정"])
        try:
            angle = float(item.get("angle_deg", 0.0))
        except (TypeError, ValueError):
            angle = 0.0
        try:
            conf = max(0.0, min(1.0, float(item.get("conf", 0.9))))
        except (TypeError, ValueError):
            conf = 0.9
        label = str(item.get("label") or "object").strip() or "object"
        objs.append({
            "u": round(u, 1),
            "v": round(v, 1),
            "bbox": box_out,
            "angle_deg": round(angle, 1),
            "area": int(bw * bh),
            "major_px": round(max(bw, bh), 1),
            "minor_px": round(min(bw, bh), 1),
            "fill": 1.0,
            "label": label,
            "conf": round(conf, 3),
            "pass": passed,
            "reasons": reasons,
        })

    meta = {
        "summary": summary or (raw_text.strip()[:200] if raw_text else ""),
        "passed": top_passed if isinstance(top_passed, bool) else None,
        "raw_answer": raw_text.strip(),
    }
    return objs, meta


class OllamaVlmClient:
    """Thin HTTP client for a local Ollama server."""

    def __init__(self, host: str = DEFAULT_OLLAMA_HOST, default_model: str = DEFAULT_VLM_MODEL) -> None:
        self.host = host.rstrip("/")
        self.default_model = default_model
        self._status_cache: Tuple[float, Dict[str, Any]] = (0.0, {})
        self._proc: Optional[subprocess.Popen[Any]] = None

    @staticmethod
    def _find_binary() -> Optional[str]:
        local_bin = Path.home() / ".local" / "bin" / "ollama"
        if local_bin.is_file() and os.access(local_bin, os.X_OK):
            return str(local_bin)
        return shutil.which("ollama")

    def start_server(self, wait_s: float = 8.0) -> Tuple[bool, str]:
        st = self.status(force=True)
        if st.get("online"):
            return True, f"Ollama 서버가 이미 실행 중입니다 ({len(st.get('models', []))}개 모델)"
        binary = self._find_binary()
        if not binary:
            return False, "ollama 실행 파일을 찾을 수 없습니다 (~/.local/bin/ollama)"
        try:
            self._proc = subprocess.Popen(
                [binary, "serve"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        except Exception as exc:  # noqa: BLE001
            return False, f"Ollama 실행 실패: {exc}"
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            time.sleep(0.3)
            st = self.status(force=True)
            if st.get("online"):
                return True, f"Ollama 서버 시작 완료 ({len(st.get('models', []))}개 모델)"
            if self._proc.poll() is not None:
                return False, f"Ollama 서버가 즉시 종료되었습니다 (exit={self._proc.returncode})"
        return False, "Ollama 서버 응답 대기 시간 초과 — 잠시 후 새로고침(↺)해 보세요."

    def _http_json(self, path: str, payload: Optional[Dict[str, Any]] = None, timeout: float = 5.0) -> Dict[str, Any]:
        url = f"{self.host}{path}"
        if payload is None:
            req = Request(url, method="GET")
        else:
            body = json.dumps(payload).encode("utf-8")
            req = Request(url, data=body, headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urlopen(req, timeout=timeout) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
                return json.loads(raw) if raw.strip() else {}
        except HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")[:200]
            raise RuntimeError(f"Ollama HTTP {exc.code}: {detail}") from exc
        except URLError as exc:
            raise RuntimeError(f"Ollama 서버 연결 실패 ({self.host}): {exc.reason}") from exc
        except TimeoutError as exc:
            raise RuntimeError(f"Ollama 응답 시간 초과 ({timeout}s)") from exc

    def status(self, force: bool = False) -> Dict[str, Any]:
        now = time.monotonic()
        if not force and self._status_cache[1] and (now - self._status_cache[0] < 5.0):
            return dict(self._status_cache[1])
        try:
            data = self._http_json("/api/tags", timeout=1.5)
            models = [str(m.get("name", "")) for m in (data.get("models") or []) if m.get("name")]
            info = {
                "online": True,
                "host": self.host,
                "models": models,
                "default_model": self.default_model if self.default_model in models else (models[0] if models else self.default_model),
                "error": "",
            }
        except Exception as exc:  # noqa: BLE001
            info = {
                "online": False,
                "host": self.host,
                "models": [],
                "default_model": self.default_model,
                "error": str(exc),
            }
        self._status_cache = (now, info)
        return dict(info)

    def _chat(
        self,
        img: Image.Image,
        prompt: str,
        model: str = "",
        system: str = "",
        as_json: bool = False,
        think: bool = False,
        temperature: float = 0.0,
        max_side: int = 640,
        timeout: float = 120.0,
    ) -> Tuple[str, str, float, int, int]:
        use_model = (model or "").strip() or self.default_model
        b64 = _encode_jpeg_b64(img, max_side=max(256, int(max_side)))
        messages: List[Dict[str, Any]] = []
        if system:
            messages.append({"role": "system", "content": system})
        messages.append({"role": "user", "content": prompt, "images": [b64]})
        payload: Dict[str, Any] = {
            "model": use_model,
            "messages": messages,
            "stream": False,
            "think": think,
            "options": {"temperature": float(temperature)},
        }
        if as_json:
            payload["format"] = "json"
        t0 = time.monotonic()
        resp = self._http_json("/api/chat", payload=payload, timeout=timeout)
        elapsed = round(time.monotonic() - t0, 2)
        msg = resp.get("message") or {}
        content = str(msg.get("content") or "").strip()
        p_tok = int(resp.get("prompt_eval_count") or 0)
        e_tok = int(resp.get("eval_count") or 0)
        return content, use_model, elapsed, p_tok, e_tok

    def ask(
        self,
        img: Image.Image,
        prompt: str,
        model: str = "",
        temperature: float = 0.0,
        max_side: int = 640,
        timeout: float = 120.0,
    ) -> Dict[str, Any]:
        q = (prompt or "").strip()
        if not q:
            raise ValueError("프롬프트를 입력하세요.")
        answer, use_model, elapsed, p_tok, e_tok = self._chat(
            img,
            q,
            model=model,
            system="당신은 로봇 비전 검사 어시스턴트입니다. 이미지를 보고 간결하고 정확하게 한국어로 답하세요.",
            as_json=False,
            think=False,
            temperature=temperature,
            max_side=max_side,
            timeout=timeout,
        )
        return {
            "prompt": q,
            "answer": answer,
            "model": use_model,
            "elapsed_s": elapsed,
            "prompt_tokens": p_tok,
            "eval_tokens": e_tok,
            "ts": time.time(),
        }

    def inspect_image(
        self,
        img: Image.Image,
        prompt: str,
        model: str = "",
        temperature: float = 0.0,
        max_side: int = 640,
        timeout: float = 120.0,
    ) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
        W, H = img.size
        user_inst = (prompt or "").strip() or "로봇 그리퍼로 안전하게 집을 수 있는 가장 적합한 정상 물체 1개를 찾고 PASS로 판정해줘."
        system_prompt = (
            "당신은 로봇 비전 검사기입니다.\n"
            "반드시 아래 형식의 JSON 객체만 출력하세요:\n"
            "{\n"
            '  "passed": true 또는 false,\n'
            '  "summary": "한 줄 한국어 검사 요약",\n'
            '  "objects": [\n'
            "    {\n"
            '      "label": "물체 이름(영문/한글)",\n'
            '      "pass": true 또는 false,\n'
            '      "reason": "판정 이유(한국어)",\n'
            '      "bbox": [x1, y1, x2, y2], // 0~1000 정규화 좌표 (좌상단 0,0 ~ 우하단 1000,1000)\n'
            '      "angle_deg": 0.0,\n'
            '      "conf": 0.9\n'
            "    }\n"
            "  ]\n"
            "}\n"
            "물체가 없으면 objects를 빈 배열 []로, passed를 false로 출력하세요."
        )
        raw, use_model, elapsed, p_tok, e_tok = self._chat(
            img,
            user_inst,
            model=model,
            system=system_prompt,
            as_json=True,
            think=False,
            temperature=temperature,
            max_side=max_side,
            timeout=timeout,
        )
        objs, meta = parse_vlm_inspection(raw, (W, H), coord_scale="norm1000")
        meta["model"] = use_model
        meta["elapsed_s"] = elapsed
        meta["prompt_tokens"] = p_tok
        meta["eval_tokens"] = e_tok
        return objs, meta
