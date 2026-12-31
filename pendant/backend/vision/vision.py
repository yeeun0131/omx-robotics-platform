"""Vision module (Phase 4) — Pass/Fail inspection + Pixel→Robot Task coordinate conversion.

Pure Python (Pillow only for image I/O). Components:
  - solve_homography / apply_h : planar pixel→robot(mm) mapping from N>=4 point pairs
  - detect_objects             : HSV color segmentation + connected components + moments
  - VisionManager              : camera source, jobs, calibration, inspect() → vendor-neutral result
"""

from __future__ import annotations

import copy
import io
import math
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from PIL import Image

from .camera import V4L2Camera, VirtualCamera, list_video_devices
from .vlm_client import DEFAULT_VLM_MODEL, OllamaVlmClient
from .yolo_detector import YoloOnnxRunner, judge_yolo, list_onnx_models, onnx_status

PENDANT_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = PENDANT_ROOT / "models"
DATASET_DIR = PENDANT_ROOT / "data" / "dataset" / "images"

# ------------------------------------------------------------------ homography
def solve_homography(src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]]) -> List[float]:
    """Least-squares 3x3 homography (h33=1) mapping src(u,v) → dst(x,y). Returns 9 floats row-major."""
    n = len(src)
    if n < 4 or n != len(dst):
        raise ValueError("대응점이 4개 이상 필요합니다.")
    ata = [[0.0] * 8 for _ in range(8)]
    atb = [0.0] * 8
    for (u, v), (x, y) in zip(src, dst):
        for row, rhs in (
            ([u, v, 1, 0, 0, 0, -u * x, -v * x], x),
            ([0, 0, 0, u, v, 1, -u * y, -v * y], y),
        ):
            for i in range(8):
                atb[i] += row[i] * rhs
                for j in range(8):
                    ata[i][j] += row[i] * row[j]
    # Gaussian elimination with partial pivoting
    m = [ata[i] + [atb[i]] for i in range(8)]
    for c in range(8):
        piv = max(range(c, 8), key=lambda r: abs(m[r][c]))
        if abs(m[piv][c]) < 1e-9:
            raise ValueError("점들이 한 직선 위에 있거나 중복됩니다. 넓게 퍼진 4점을 사용하세요.")
        m[c], m[piv] = m[piv], m[c]
        for r in range(c + 1, 8):
            f = m[r][c] / m[c][c]
            for k in range(c, 9):
                m[r][k] -= f * m[c][k]
    h = [0.0] * 8
    for r in range(7, -1, -1):
        h[r] = (m[r][8] - sum(m[r][k] * h[k] for k in range(r + 1, 8))) / m[r][r]
    return h + [1.0]


def apply_h(h: Sequence[float], u: float, v: float) -> Tuple[float, float]:
    w = h[6] * u + h[7] * v + h[8]
    if abs(w) < 1e-12:
        raise ValueError("호모그래피 특이점")
    return (h[0] * u + h[1] * v + h[2]) / w, (h[3] * u + h[4] * v + h[5]) / w


def _wrap90(deg: float) -> float:
    """Wrap to (-90, 90] (parallel gripper is symmetric under 180° rotation)."""
    d = (deg + 90.0) % 180.0 - 90.0
    return 90.0 if d == -90.0 else d


# ------------------------------------------------------------------ detection
COLORS = ("any", "red", "orange", "yellow", "green", "blue", "dark", "white")


def _classify(color: str) -> Callable[[int, int, int], bool]:
    """Returns predicate on PIL HSV bytes (h,s,v each 0..255)."""
    if color == "dark":
        return lambda h, s, v: v < 60
    if color == "white":
        return lambda h, s, v: s < 40 and v > 190
    rng = {
        "red": lambda h: h <= 10 or h >= 240,
        "orange": lambda h: 11 <= h <= 24,
        "yellow": lambda h: 25 <= h <= 50,
        "green": lambda h: 51 <= h <= 115,
        "blue": lambda h: 130 <= h <= 190,
        "any": lambda h: True,
    }.get(color, lambda h: True)
    return lambda h, s, v: s >= 100 and v >= 70 and rng(h)


def detect_objects(img: Image.Image, job: Dict[str, Any], scale: int = 4) -> List[Dict[str, Any]]:
    """Segment by color, label blobs, compute centroid / orientation / size / fill ratio (full-res px)."""
    W, H = img.size
    w, h = max(8, W // scale), max(8, H // scale)
    small = img.resize((w, h), Image.BILINEAR).convert("HSV")
    pred = _classify(str(job.get("color", "any")))
    hb, sb, vb = (bytes(c.tobytes()) for c in small.split())
    roi = job.get("roi")  # [u0,v0,u1,v1] in full-res px
    if roi:
        ru0, rv0, ru1, rv1 = (int(roi[0] / scale), int(roi[1] / scale), int(roi[2] / scale), int(roi[3] / scale))
    else:
        ru0, rv0, ru1, rv1 = 0, 0, w, h
    mask = bytearray(w * h)
    for y in range(max(0, rv0), min(h, rv1)):
        base = y * w
        for x in range(max(0, ru0), min(w, ru1)):
            i = base + x
            if pred(hb[i], sb[i], vb[i]):
                mask[i] = 1

    objs: List[Dict[str, Any]] = []
    s2 = float(scale * scale)
    min_area_small = max(4.0, float(job.get("area_min", 0)) * 0.25 / s2)
    for start in range(w * h):
        if mask[start] != 1:
            continue
        stack = [start]
        mask[start] = 2
        pix: List[int] = []
        while stack:
            p = stack.pop()
            pix.append(p)
            x, y = p % w, p // w
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= nx < w and 0 <= ny < h:
                    q = ny * w + nx
                    if mask[q] == 1:
                        mask[q] = 2
                        stack.append(q)
        n = len(pix)
        if n < min_area_small:
            continue
        sx = sum(p % w for p in pix) / n + 0.5
        sy = sum(p // w for p in pix) / n + 0.5
        mxx = sum((p % w + 0.5 - sx) ** 2 for p in pix) / n
        myy = sum((p // w + 0.5 - sy) ** 2 for p in pix) / n
        mxy = sum((p % w + 0.5 - sx) * (p // w + 0.5 - sy) for p in pix) / n
        tmp = math.sqrt(((mxx - myy) / 2.0) ** 2 + mxy ** 2)
        l1, l2 = (mxx + myy) / 2.0 + tmp, max((mxx + myy) / 2.0 - tmp, 1e-6)
        theta = 0.5 * math.degrees(math.atan2(2.0 * mxy, mxx - myy))  # major axis, image frame (v down)
        major, minor = math.sqrt(12.0 * l1) * scale, math.sqrt(12.0 * l2) * scale
        area = n * s2
        objs.append({
            "u": round(sx * scale, 1), "v": round(sy * scale, 1),
            "angle_deg": round(theta, 1), "area": int(area),
            "major_px": round(major, 1), "minor_px": round(minor, 1),
            "fill": round(min(1.5, area / max(major * minor, 1.0)), 3),
        })
    return objs


def refine_vlm_object(img: Image.Image, obj: Dict[str, Any], pad_px: int = 12) -> Dict[str, Any]:
    """Refine a VLM bounding box using CV moments inside the ROI for accurate (u, v, angle_deg).

    1. First tries HSV foreground segmentation (`detect_objects` at scale=2) inside the padded ROI.
    2. Falls back to ROI-border color contrast segmentation for low-saturation/dark/white objects.
    If no reliable blob is found, returns the original VLM object untouched (`cv_refined=False`).
    """
    bbox = obj.get("bbox")
    if not bbox or len(bbox) != 4:
        obj["cv_refined"] = False
        return obj
    W, H = img.size
    x1, y1, x2, y2 = [float(v) for v in bbox]
    bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
    vlm_area = bw * bh
    rx0 = max(0, int(x1 - pad_px))
    ry0 = max(0, int(y1 - pad_px))
    rx1 = min(W, int(x2 + pad_px))
    ry1 = min(H, int(y2 + pad_px))
    if rx1 - rx0 < 8 or ry1 - ry0 < 8:
        obj["cv_refined"] = False
        return obj

    roi_area = float((rx1 - rx0) * (ry1 - ry0))
    cx0, cy0 = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    roi_job = {"color": "any", "roi": [rx0, ry0, rx1, ry1], "area_min": max(64.0, vlm_area * 0.12)}
    cands = detect_objects(img, roi_job, scale=2)

    # Fallback: border-contrast segmentation for white/dark/metallic parts
    if not cands:
        scale = 2
        crop = img.crop((rx0, ry0, rx1, ry1)).convert("RGB")
        cw, ch = max(6, crop.width // scale), max(6, crop.height // scale)
        small = crop.resize((cw, ch), Image.BILINEAR)
        px = list(small.getdata())
        border: List[Tuple[int, int, int]] = []
        for x in range(cw):
            border.append(px[x])
            border.append(px[(ch - 1) * cw + x])
        for y in range(1, ch - 1):
            border.append(px[y * cw])
            border.append(px[y * cw + (cw - 1)])
        if border:
            br = sorted(p[0] for p in border)[len(border) // 2]
            bg = sorted(p[1] for p in border)[len(border) // 2]
            bb = sorted(p[2] for p in border)[len(border) // 2]
            mask = bytearray(cw * ch)
            for i, (r, g, b) in enumerate(px):
                if abs(r - br) + abs(g - bg) + abs(b - bb) > 65:
                    mask[i] = 1
            s2 = float(scale * scale)
            min_n = max(6.0, vlm_area * 0.12 / s2)
            for start in range(cw * ch):
                if mask[start] != 1:
                    continue
                stack = [start]
                mask[start] = 2
                pts: List[int] = []
                while stack:
                    p = stack.pop()
                    pts.append(p)
                    x, y = p % cw, p // cw
                    for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                        if 0 <= nx < cw and 0 <= ny < ch:
                            q = ny * cw + nx
                            if mask[q] == 1:
                                mask[q] = 2
                                stack.append(q)
                n = len(pts)
                if n < min_n:
                    continue
                sx = sum(p % cw for p in pts) / n + 0.5
                sy = sum(p // cw for p in pts) / n + 0.5
                mxx = sum((p % cw + 0.5 - sx) ** 2 for p in pts) / n
                myy = sum((p // cw + 0.5 - sy) ** 2 for p in pts) / n
                mxy = sum((p % cw + 0.5 - sx) * (p // cw + 0.5 - sy) for p in pts) / n
                tmp = math.sqrt(((mxx - myy) / 2.0) ** 2 + mxy ** 2)
                l1, l2 = (mxx + myy) / 2.0 + tmp, max((mxx + myy) / 2.0 - tmp, 1e-6)
                theta = 0.5 * math.degrees(math.atan2(2.0 * mxy, mxx - myy))
                major, minor = math.sqrt(12.0 * l1) * scale, math.sqrt(12.0 * l2) * scale
                area = n * s2
                cands.append({
                    "u": round(rx0 + sx * scale, 1), "v": round(ry0 + sy * scale, 1),
                    "angle_deg": round(theta, 1), "area": int(area),
                    "major_px": round(major, 1), "minor_px": round(minor, 1),
                    "fill": round(min(1.5, area / max(major * minor, 1.0)), 3),
                })

    # Filter out blobs that swallow the whole ROI or are tiny noise, then pick closest to VLM center
    valid = [c for c in cands if vlm_area * 0.12 <= c["area"] <= roi_area * 0.92]
    if not valid:
        obj["cv_refined"] = False
        return obj
    best = min(valid, key=lambda c: math.hypot(c["u"] - cx0, c["v"] - cy0))
    obj["vlm_bbox"] = list(bbox)
    obj["u"] = best["u"]
    obj["v"] = best["v"]
    obj["angle_deg"] = best["angle_deg"]
    obj["major_px"] = best["major_px"]
    obj["minor_px"] = best["minor_px"]
    obj["area"] = best["area"]
    obj["fill"] = best["fill"]
    obj["cv_refined"] = True
    return obj


def judge(obj: Dict[str, Any], job: Dict[str, Any]) -> Tuple[bool, List[str]]:
    reasons: List[str] = []
    a = obj["area"]
    if a < float(job.get("area_min", 0)):
        reasons.append(f"면적 작음 {a}<{int(job.get('area_min', 0))}")
    if a > float(job.get("area_max", 1e9)):
        reasons.append(f"면적 큼 {a}>{int(job.get('area_max', 0))}")
    if obj["fill"] < float(job.get("min_fill", 0)):
        reasons.append(f"형상 충실도 {obj['fill']:.2f}<{float(job.get('min_fill', 0)):.2f} (구멍/결함)")
    return (not reasons), reasons


# ------------------------------------------------------------------ defaults
VIRTUAL_CALIB_SRC = [[160, 120], [480, 120], [480, 360], [160, 360]]
# kept inside the OMX-F top-down (pitch 90°) reach: r ≈ 100..270 mm
VIRTUAL_CALIB_DST = [[240.0, 80.0, 10.0], [240.0, -80.0, 10.0], [120.0, -80.0, 10.0], [120.0, 80.0, 10.0]]

DEFAULT_VISION: Dict[str, Any] = {
    "role": "top",
    "sources": {"top": "virtual", "wrist": "virtual"},
    "calib": {},
    "jobs": {
        "job_top": {"detector": "color", "color": "any", "area_min": 1500, "area_max": 9000, "min_fill": 0.95, "select": "largest",
                    "grasp_z_mm": 0.0, "approach_mm": 40.0, "grip_across": True},
        "job_red": {"detector": "color", "color": "red", "area_min": 1500, "area_max": 9000, "min_fill": 0.95, "select": "largest",
                    "grasp_z_mm": 0.0, "approach_mm": 40.0, "grip_across": True},
        "job_blue": {"detector": "color", "color": "blue", "area_min": 1500, "area_max": 9000, "min_fill": 0.95, "select": "largest",
                     "grasp_z_mm": 0.0, "approach_mm": 40.0, "grip_across": True},
        "job_yolo": {"detector": "yolo", "model": "", "conf": 0.45, "pass_classes": "good", "fail_classes": "defect",
                     "select": "largest", "grasp_z_mm": 0.0, "approach_mm": 40.0, "grip_across": True},
        "job_vlm": {"detector": "vlm", "vlm_model": DEFAULT_VLM_MODEL,
                    "prompt": "로봇 그리퍼로 안전하게 집을 수 있는 가장 적합한 정상 물체 1개를 찾고 PASS로 판정해줘.",
                    "cv_refine": True, "temperature": 0.0, "max_side": 640,
                    "select": "largest", "grasp_z_mm": 0.0, "approach_mm": 40.0, "grip_across": True},
    },
}

_SELECTORS = {
    "largest": lambda o: -o["area"],
    "leftmost": lambda o: o["u"],
    "rightmost": lambda o: -o["u"],
    "top": lambda o: o["v"],
    "bottom": lambda o: -o["v"],
}


class VisionManager:
    """Owns camera source, jobs & calibration. Thread-safe; persists config through `save_cb`."""

    def __init__(self, cfg: Dict[str, Any], save_cb: Callable[[], None], notify_cb: Callable[[], None] = lambda: None) -> None:
        self.cfg = cfg
        for k, v in DEFAULT_VISION.items():
            self.cfg.setdefault(k, copy.deepcopy(v))
        self._save, self._notify = save_cb, notify_cb
        self._lock = threading.RLock()
        self._cam: Any = None
        self._cam_src = ""
        self.cam_error = ""
        self.last_result: Optional[Dict[str, Any]] = None
        self.last_objects: List[Dict[str, Any]] = []
        self.last_job = ""
        self.last_ts = 0.0
        self.virtual = VirtualCamera()
        self.yolo = YoloOnnxRunner()
        self.vlm = OllamaVlmClient()
        self.last_vlm_chat: Optional[Dict[str, Any]] = None
        self._vdef: Optional[Dict[str, Any]] = None
        self._dev_cache: Tuple[float, List[Dict[str, str]]] = (0.0, [])
        self._ctrl_cache: Tuple[float, List[Dict[str, Any]]] = (0.0, [])
        MODELS_DIR.mkdir(parents=True, exist_ok=True)
        DATASET_DIR.mkdir(parents=True, exist_ok=True)
        # Ensure job_yolo and job_vlm exist even on older persisted workcell.json
        for default_key in ("job_yolo", "job_vlm"):
            if default_key not in self.cfg["jobs"]:
                self.cfg["jobs"][default_key] = copy.deepcopy(DEFAULT_VISION["jobs"][default_key])

    def devices(self) -> List[Dict[str, str]]:
        now = time.monotonic()
        if now - self._dev_cache[0] > 5.0:
            self._dev_cache = (now, list_video_devices())
        return self._dev_cache[1]

    # ---------------- camera ----------------
    def _source(self) -> str:
        return self.cfg["sources"].get(self.cfg["role"], "virtual")

    def _ensure_camera(self) -> Any:
        src = self._source()
        if self._cam is not None and self._cam_src == src:
            return self._cam
        if self._cam is not None and self._cam is not self.virtual:
            self._cam.stop()
        self._cam, self._cam_src, self.cam_error = None, src, ""
        if src == "virtual":
            self._cam = self.virtual
        else:
            cam = V4L2Camera(src)
            ok, msg = cam.start()
            if ok:
                self._cam = cam
                self._apply_saved_cam_controls(src, cam)
            else:
                self.cam_error = msg
                self._cam = None
        self._ctrl_cache = (0.0, [])
        return self._cam

    def _apply_saved_cam_controls(self, src: str, cam: Any) -> None:
        saved = (self.cfg.get("cam_settings") or {}).get(src) or {}
        # Apply auto modes first, then manual values
        for k in ("auto_exposure", "auto_wb"):
            if k in saved:
                cam.set_control(k, saved[k])
        for k, val in saved.items():
            if k not in ("auto_exposure", "auto_wb"):
                cam.set_control(k, val)

    def get_camera_controls(self, force: bool = False) -> List[Dict[str, Any]]:
        now = time.monotonic()
        if not force and now - self._ctrl_cache[0] < 2.0:
            return self._ctrl_cache[1]
        with self._lock:
            cam = self._ensure_camera()
        ctrls = cam.get_controls() if cam is not None else []
        self._ctrl_cache = (now, ctrls)
        return ctrls

    def set_camera_control(self, key: str, value: Any) -> Tuple[bool, str]:
        with self._lock:
            cam = self._ensure_camera()
            if cam is None:
                return False, "카메라가 연결되지 않았습니다."
            ok, msg = cam.set_control(key, value)
            if ok:
                src = self._source()
                saved = self.cfg.setdefault("cam_settings", {}).setdefault(src, {})
                saved[key] = int(round(float(value)))
                if key == "exposure":
                    saved["auto_exposure"] = 1
                elif key == "wb_temp":
                    saved["auto_wb"] = 0
                self._save()
                self._ctrl_cache = (0.0, [])
        if ok:
            self._notify()
        return ok, msg

    def reset_camera_controls(self) -> Tuple[bool, str]:
        with self._lock:
            cam = self._ensure_camera()
            if cam is None:
                return False, "카메라가 연결되지 않았습니다."
            ok, msg = cam.reset_controls()
            if ok:
                (self.cfg.get("cam_settings") or {}).pop(self._source(), None)
                self._save()
                self._ctrl_cache = (0.0, [])
        if ok:
            self._notify()
        return ok, msg

    def get_frame(self) -> Optional[Image.Image]:
        with self._lock:
            cam = self._ensure_camera()
        if cam is None:
            return None
        img = cam.latest()
        if img is None and cam is not self.virtual:
            time.sleep(0.4)
            img = cam.latest()
        return img

    def frame_jpeg(self, quality: int = 70) -> Optional[bytes]:
        img = self.get_frame()
        if img is None:
            return None
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=quality)
        return buf.getvalue()

    def shutdown(self) -> None:
        with self._lock:
            if self._cam is not None and self._cam is not self.virtual:
                self._cam.stop()
            self._cam = None

    # ---------------- calibration ----------------
    def calibration(self) -> Optional[Dict[str, Any]]:
        role = self.cfg["role"]
        c = self.cfg["calib"].get(role)
        if c and c.get("H"):
            return c
        if self._source() == "virtual":
            if self._vdef is None:
                self._vdef = self._make_calib(VIRTUAL_CALIB_SRC, VIRTUAL_CALIB_DST, virtual_default=True)
            return self._vdef
        return None

    @staticmethod
    def _make_calib(src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]], virtual_default: bool = False) -> Dict[str, Any]:
        xy = [[d[0], d[1]] for d in dst]
        H = solve_homography(src, xy)
        err = []
        for s, d in zip(src, xy):
            px, py = apply_h(H, s[0], s[1])
            err.append(math.hypot(px - d[0], py - d[1]))
        return {
            "src": [list(map(float, s)) for s in src], "dst": [list(map(float, d)) for d in dst], "H": H,
            "table_z_mm": round(sum(float(d[2]) for d in dst) / len(dst), 2),
            "rmse_mm": round(math.sqrt(sum(e * e for e in err) / len(err)), 3),
            "max_err_mm": round(max(err), 3), "virtual_default": virtual_default,
        }

    def set_calibration(self, src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]]) -> Tuple[bool, str]:
        try:
            if any(len(d) < 3 for d in dst):
                raise ValueError("로봇 좌표는 [x,y,z] 필요")
            calib = self._make_calib(src, dst)
        except (ValueError, TypeError) as exc:
            return False, f"캘리브레이션 실패: {exc}"
        with self._lock:
            self.cfg["calib"][self.cfg["role"]] = calib
            self._save()
        return True, f"캘리브레이션 완료 — 평균오차 {calib['rmse_mm']} mm (table z={calib['table_z_mm']} mm)"

    def clear_calibration(self) -> Tuple[bool, str]:
        with self._lock:
            self.cfg["calib"].pop(self.cfg["role"], None)
            self._save()
        return True, "캘리브레이션 삭제"

    def pixel_to_robot(self, u: float, v: float, angle_deg: float, job: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        calib = self.calibration()
        if not calib:
            return None
        H = calib["H"]
        x, y = apply_h(H, u, v)
        ar = math.radians(angle_deg)
        x2, y2 = apply_h(H, u + 20 * math.cos(ar), v + 20 * math.sin(ar))
        phi = math.degrees(math.atan2(y2 - y, x2 - x))  # part major axis in Base frame
        if job.get("grip_across", True):
            phi += 90.0
        base_yaw = math.degrees(math.atan2(y, x))
        roll = _wrap90(phi - base_yaw)
        z = calib["table_z_mm"] + float(job.get("grasp_z_mm", 0.0))
        up = float(job.get("approach_mm", 40.0))
        return {
            "x": round(x, 1), "y": round(y, 1), "z": round(z, 1), "roll": round(roll, 1),
            "posx": [round(x, 1), round(y, 1), round(z, 1), 90.0, round(roll, 1)],
            "posx_above": [round(x, 1), round(y, 1), round(z + up, 1), 90.0, round(roll, 1)],
        }

    # ---------------- inspection ----------------
    def inspect(self, job_name: str) -> Tuple[bool, str, Optional[Dict[str, Any]]]:
        job = self.cfg["jobs"].get(job_name)
        if not job:
            return False, f"비전 잡 '{job_name}' 없음", None
        img = self.get_frame()
        if img is None:
            return False, f"카메라 프레임 없음 ({self.cam_error or self._source()})", None
        det_mode = str(job.get("detector", "color")).lower()
        vlm_meta: Optional[Dict[str, Any]] = None
        if det_mode == "vlm":
            try:
                objs, vlm_meta = self.vlm.inspect_image(
                    img,
                    prompt=str(job.get("prompt", "")),
                    model=str(job.get("vlm_model", DEFAULT_VLM_MODEL)),
                    temperature=float(job.get("temperature", 0.0)),
                    max_side=int(job.get("max_side", 640)),
                )
            except Exception as exc:  # noqa: BLE001
                return False, f"VLM 추론 실패: {exc}", None
            if job.get("cv_refine", True):
                for o in objs:
                    refine_vlm_object(img, o)
        elif det_mode == "yolo":
            model_name = str(job.get("model", "")).strip()
            if not model_name:
                models = list_onnx_models(MODELS_DIR)
                if models:
                    model_name = models[0]
                else:
                    return False, f"ONNX 모델이 없습니다. {MODELS_DIR} 에 .onnx 파일을 넣어주세요.", None
            try:
                objs = self.yolo.detect(img, MODELS_DIR / model_name, conf_thresh=float(job.get("conf", 0.45)))
            except Exception as exc:  # noqa: BLE001
                return False, f"YOLO 추론 실패: {exc}", None
            for o in objs:
                ok, why = judge_yolo(o, job)
                o["pass"], o["reasons"] = ok, why
        else:
            objs = detect_objects(img, job)
            for o in objs:
                ok, why = judge(o, job)
                o["pass"], o["reasons"] = ok, why
        calib = self.calibration()
        for o in objs:
            rp = self.pixel_to_robot(o["u"], o["v"], o["angle_deg"], job)
            if rp:
                o["x"], o["y"] = rp["x"], rp["y"]
        sel_key = _SELECTORS.get(str(job.get("select", "largest")), _SELECTORS["largest"])
        objs.sort(key=sel_key)
        res: Dict[str, Any] = {
            "job": job_name, "count": len(objs),
            "n_pass": sum(1 for o in objs if o["pass"]), "n_fail": sum(1 for o in objs if not o["pass"]),
            "passed": False, "calibrated": bool(calib), "posx": None, "posx_above": None,
            "reasons": [], "u": None, "v": None, "angle": None, "x": None, "y": None, "z": None, "roll": None,
        }
        if vlm_meta:
            res["vlm_summary"] = vlm_meta.get("summary", "")
            res["vlm_model"] = vlm_meta.get("model", "")
            res["vlm_elapsed_s"] = vlm_meta.get("elapsed_s", 0.0)
            res["vlm_prompt_tokens"] = vlm_meta.get("prompt_tokens", 0)
            res["vlm_eval_tokens"] = vlm_meta.get("eval_tokens", 0)
        if objs:
            sel = objs[0]
            res.update(
                passed=bool(sel["pass"]), reasons=list(sel["reasons"]),
                u=sel["u"], v=sel["v"], angle=sel["angle_deg"],
                label=sel.get("label"), conf=sel.get("conf"),
                cv_refined=bool(sel.get("cv_refined", False)),
            )
            rp = self.pixel_to_robot(sel["u"], sel["v"], sel["angle_deg"], job)
            if rp:
                res.update(rp)
            sel["selected"] = True
        else:
            if vlm_meta and isinstance(vlm_meta.get("passed"), bool):
                res["passed"] = vlm_meta["passed"]
                res["reasons"] = [vlm_meta["summary"]] if vlm_meta.get("summary") else ["대상 없음"]
            else:
                res["reasons"] = ["대상 없음"]
        with self._lock:
            self.last_result, self.last_objects, self.last_job, self.last_ts = res, objs, job_name, time.time()
        self._notify()
        return True, "PASS" if res["passed"] else "FAIL", res

    def vlm_ask(self, prompt: str, model: str = "", temperature: float = 0.0, max_side: int = 640) -> Tuple[bool, str, Optional[Dict[str, Any]]]:
        """Ask the local Ollama VLM a free-form question about the current camera frame."""
        img = self.get_frame()
        if img is None:
            return False, f"카메라 프레임 없음 ({self.cam_error or self._source()})", None
        try:
            ans = self.vlm.ask(img, prompt=prompt, model=model, temperature=temperature, max_side=max_side)
        except Exception as exc:  # noqa: BLE001
            return False, f"VLM 질의 실패: {exc}", None
        with self._lock:
            self.last_vlm_chat = ans
        self._notify()
        return True, f"VLM 응답 완료 ({ans['elapsed_s']}s)", ans

    # ---------------- config editing ----------------
    def save_job(self, name: str, job: Dict[str, Any]) -> Tuple[bool, str]:
        name = str(name).strip()
        if not name or not name.replace("_", "").isalnum():
            return False, "잡 이름은 영문/숫자/_ 만 가능"
        old = self.cfg["jobs"].get(name, {})
        merged = dict(old)
        for k in ("detector", "color", "select", "model", "pass_classes", "fail_classes", "vlm_model", "prompt"):
            if k in job:
                merged[k] = str(job[k])
        for k in ("area_min", "area_max", "min_fill", "conf", "grasp_z_mm", "approach_mm", "temperature", "max_side"):
            if k in job:
                merged[k] = float(job[k])
        if "grip_across" in job:
            merged["grip_across"] = bool(job["grip_across"])
        if "cv_refine" in job:
            merged["cv_refine"] = bool(job["cv_refine"])
        if merged.get("detector", "color") == "color" and merged.get("color", "any") not in COLORS:
            return False, f"color는 {COLORS}"
        with self._lock:
            self.cfg["jobs"][name] = merged
            self._save()
        return True, f"잡 '{name}' 저장"

    def set_source(self, role: Optional[str], source: Optional[str]) -> Tuple[bool, str]:
        with self._lock:
            if role in ("top", "wrist"):
                self.cfg["role"] = role
            if source:
                if source != "virtual" and source not in [d["path"] for d in self.devices()]:
                    return False, f"장치 없음: {source}"
                self.cfg["sources"][self.cfg["role"]] = source
            self._save()
            self._ensure_camera()
        return True, f"카메라: {self.cfg['role']} ← {self._source()}"

    def virtual_action(self, action: str, body: Dict[str, Any]) -> Tuple[bool, str]:
        parts = self.virtual.parts
        if action == "move":
            for p in parts:
                if p["id"] == int(body.get("id", 0)):
                    p["u"] = max(40, min(600, float(body.get("u", p["u"]))))
                    p["v"] = max(40, min(440, float(body.get("v", p["v"]))))
                    p["angle"] = float(body.get("angle", p["angle"]))
                    return True, f"부품 {p['id']} 이동"
            return False, "부품 없음"
        if action == "toggle_defect":
            for p in parts:
                if p["id"] == int(body.get("id", 0)):
                    p["defect"] = not p["defect"]
                    return True, f"부품 {p['id']} 결함: {'ON' if p['defect'] else 'OFF'}"
            return False, "부품 없음"
        if action == "shuffle":
            import random

            for p in parts:
                p["u"], p["v"] = random.uniform(200, 440), random.uniform(150, 330)
                p["angle"] = random.uniform(-80, 80)
            return True, "부품 위치 무작위 변경"
        if action == "remove":
            self.virtual.parts = [p for p in parts if p["id"] != int(body.get("id", 0))]
            return True, "부품 제거"
        if action == "reset":
            self.virtual = VirtualCamera()
            self._cam = self.virtual if self._source() == "virtual" else self._cam
            return True, "가상 장면 초기화"
        return False, f"알 수 없는 동작: {action}"

    def capture_dataset(self, tag: str = "sample") -> Tuple[bool, str, Optional[Dict[str, Any]]]:
        """Save current live frame to data/dataset/images/ for custom YOLO training."""
        img = self.get_frame()
        if img is None:
            return False, f"카메라 프레임 없음 ({self.cam_error or self._source()})", None
        clean_tag = "".join(ch for ch in str(tag).strip() if ch.isalnum() or ch in ("_", "-")) or "sample"
        DATASET_DIR.mkdir(parents=True, exist_ok=True)
        fname = f"{clean_tag}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]}.jpg"
        out_path = DATASET_DIR / fname
        img.save(out_path, "JPEG", quality=95)
        total = sum(1 for p in DATASET_DIR.glob("*.jpg"))
        self._notify()
        return True, f"학습 사진 저장: {fname} (총 {total}장)", {"file": fname, "path": str(out_path), "count": total}

    # ---------------- snapshot ----------------
    def snapshot(self) -> Dict[str, Any]:
        calib = self.calibration()
        onnx_ok, onnx_msg = onnx_status()
        ds_count = sum(1 for _ in DATASET_DIR.glob("*.jpg")) if DATASET_DIR.is_dir() else 0
        return {
            "role": self.cfg["role"],
            "source": self._source(),
            "sources": dict(self.cfg["sources"]),
            "devices": self.devices(),
            "cam_error": self.cam_error,
            "jobs": self.cfg["jobs"],
            "colors": list(COLORS),
            "selectors": list(_SELECTORS),
            "models": list_onnx_models(MODELS_DIR),
            "models_dir": str(MODELS_DIR),
            "onnx_ready": onnx_ok,
            "onnx_msg": onnx_msg,
            "vlm": self.vlm.status(),
            "vlm_chat": self.last_vlm_chat,
            "dataset_count": ds_count,
            "dataset_dir": str(DATASET_DIR),
            "cam_controls": self.get_camera_controls(),
            "calib": ({k: v for k, v in calib.items() if k != "H"} if calib else None),
            "result": self.last_result,
            "objects": self.last_objects,
            "last_job": self.last_job,
            "last_ts": self.last_ts,
            "virtual_parts": self.virtual.parts if self._source() == "virtual" else [],
            "frame_size": [640, 480],
        }
