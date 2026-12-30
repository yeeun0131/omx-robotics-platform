"""Digital I/O Manager (Phase 3) — Controller 16ch DI / 16ch DO virtual simulator.

Clean HAL-style interface so that a real I/O board (Modbus, GPIO, ...) can be plugged
in later by replacing `_read_di_hw` / `_write_do_hw` without touching the runner/UI.
All methods must be called while holding the controller lock.
"""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

N_CH = 16

DEFAULT_LABELS: Dict[str, Dict[str, str]] = {
    "DI": {"1": "부품감지", "2": "시작버튼", "3": "도어닫힘", "4": "비전완료"},
    "DO": {"1": "운전램프", "2": "PASS녹색등", "3": "FAIL적색등", "4": "컨베이어"},
}


def parse_onoff(val: Any) -> int:
    s = str(val).strip().upper()
    return 0 if s in ("0", "OFF", "LOW", "FALSE", "") else 1


class IOManager:
    def __init__(self, labels: Dict[str, Dict[str, str]] | None = None) -> None:
        self.di: List[int] = [0] * N_CH
        self.do: List[int] = [0] * N_CH
        self.labels: Dict[str, Dict[str, str]] = {
            "DI": dict(DEFAULT_LABELS["DI"]),
            "DO": dict(DEFAULT_LABELS["DO"]),
        }
        if labels:
            for k in ("DI", "DO"):
                if isinstance(labels.get(k), dict):
                    self.labels[k] = {str(a): str(b) for a, b in labels[k].items()}

    @staticmethod
    def _check(ch: Any) -> int:
        try:
            c = int(ch)
        except (TypeError, ValueError):
            raise ValueError(f"잘못된 채널: {ch}")
        if not 1 <= c <= N_CH:
            raise ValueError(f"채널 범위 오류: {c} (1~{N_CH})")
        return c

    # --- hardware extension points (virtual for now) ---
    def _read_di_hw(self, ch: int) -> int:
        return self.di[ch - 1]

    def _write_do_hw(self, ch: int, val: int) -> None:
        self.do[ch - 1] = val

    # --- API ---
    def get_di(self, ch: Any) -> int:
        return int(self._read_di_hw(self._check(ch)))

    def get_do(self, ch: Any) -> int:
        return int(self.do[self._check(ch) - 1])

    def set_do(self, ch: Any, val: Any) -> None:
        self._write_do_hw(self._check(ch), parse_onoff(val))

    def set_di_sim(self, ch: Any, val: Any) -> None:
        """Simulator only: flip a virtual input (represents an external sensor)."""
        self.di[self._check(ch) - 1] = parse_onoff(val)

    def set_label(self, kind: str, ch: Any, text: str) -> Tuple[bool, str]:
        kind = kind.upper()
        if kind not in ("DI", "DO"):
            return False, "kind는 DI/DO"
        c = self._check(ch)
        text = str(text).strip()[:16]
        if text:
            self.labels[kind][str(c)] = text
        else:
            self.labels[kind].pop(str(c), None)
        return True, f"{kind} {c} 이름: {text or '(없음)'}"

    def reset_outputs(self) -> None:
        for i in range(N_CH):
            self._write_do_hw(i + 1, 0)

    def snapshot(self, grip_deg: float) -> Dict[str, Any]:
        return {
            "di": list(self.di),
            "do": list(self.do),
            "labels": self.labels,
            "fdo": [1 if grip_deg < 20.0 else 0, 0],
            "fdi": [0, 0],
        }
