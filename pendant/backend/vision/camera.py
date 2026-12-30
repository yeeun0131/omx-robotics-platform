"""Camera sources for the Vision module (Phase 4) — zero external dependencies.

- V4L2Camera : pure-python V4L2 (ioctl + mmap) capture, MJPG or YUYV. JPEG/YUV decode via Pillow.
- VirtualCamera : synthetic top-down workbench scene (movable colored parts) for offline/Virtual mode.

Frames are delivered as PIL.Image (RGB). `latest()` never blocks.
"""

from __future__ import annotations

import fcntl
import io
import mmap
import os
import select
import struct
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from PIL import Image, ImageDraw

# ---- V4L2 constants (64-bit Linux layout) ----
VIDIOC_S_FMT = 0xC0D05605
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0585609
VIDIOC_QBUF = 0xC058560F
VIDIOC_DQBUF = 0xC0585611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
VIDIOC_QUERYCTRL = 0xC0445624
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C
V4L2_CTRL_FLAG_DISABLED = 0x0001
BUF_TYPE_VIDEO_CAPTURE = 1
MEMORY_MMAP = 1
FOURCC_MJPG = struct.unpack("<I", b"MJPG")[0]
FOURCC_YUYV = struct.unpack("<I", b"YUYV")[0]
BUF_SIZE = 88

# Curated machine-vision V4L2 controls: (key, v4l2_id, display_label, kind)
CAM_CONTROL_SPECS: List[Tuple[str, int, str, str]] = [
    ("auto_exposure", 0x009A0901, "자동 노출", "exp_mode"),
    ("exposure", 0x009A0902, "노출 시간", "range"),
    ("gain", 0x00980913, "게인 (Gain)", "range"),
    ("brightness", 0x00980900, "밝기", "range"),
    ("contrast", 0x00980901, "대비", "range"),
    ("saturation", 0x00980902, "채도", "range"),
    ("auto_wb", 0x0098090C, "자동 화이트밸런스", "bool"),
    ("wb_temp", 0x0098091A, "색온도 (K)", "range"),
    ("sharpness", 0x0098091B, "선명도", "range"),
]
_SPEC_BY_KEY = {k: (cid, lbl, kind) for k, cid, lbl, kind in CAM_CONTROL_SPECS}


def list_video_devices() -> List[Dict[str, str]]:
    """Capture-capable candidates (even index of by-id links, else /dev/video*)."""
    out: List[Dict[str, str]] = []
    byid = Path("/dev/v4l/by-id")
    seen = set()
    if byid.is_dir():
        for p in sorted(byid.iterdir()):
            if not p.name.endswith("index0"):
                continue
            real = os.path.realpath(p)
            seen.add(real)
            out.append({"path": real, "name": p.name.replace("-video-index0", "")})
    for p in sorted(Path("/dev").glob("video*")):
        real = str(p)
        if real in seen:
            continue
        if not out and p.name.endswith(("0", "2", "4", "6")):
            out.append({"path": real, "name": p.name})
    return out


class V4L2Camera:
    kind = "usb"

    def __init__(self, path: str, width: int = 640, height: int = 480) -> None:
        self.path = path
        self.width, self.height = width, height
        self.error = ""
        self._fd = -1
        self._bufs: List[mmap.mmap] = []
        self._fourcc = 0
        self._latest: Optional[Image.Image] = None
        self._stamp = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # -- lifecycle --
    def start(self) -> Tuple[bool, str]:
        try:
            self._open()
        except Exception as exc:  # noqa: BLE001
            self.error = f"{type(exc).__name__}: {exc}"
            self._close()
            return False, self.error
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return True, f"{self.path} {self.width}x{self.height}"

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.5)
        self._close()

    def _open(self) -> None:
        self._fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK)
        last = None
        for fourcc in (FOURCC_MJPG, FOURCC_YUYV):
            fmt = bytearray(208)
            struct.pack_into("<I", fmt, 0, BUF_TYPE_VIDEO_CAPTURE)
            struct.pack_into("<IIII", fmt, 8, self.width, self.height, fourcc, 1)
            try:
                fcntl.ioctl(self._fd, VIDIOC_S_FMT, fmt)
            except OSError as exc:
                last = exc
                continue
            w, h, got = struct.unpack_from("<III", fmt, 8)
            if got == fourcc:
                self.width, self.height, self._fourcc = w, h, got
                break
        else:
            raise OSError(f"지원 포맷(MJPG/YUYV) 없음: {last}")

        req = bytearray(20)
        struct.pack_into("<III", req, 0, 4, BUF_TYPE_VIDEO_CAPTURE, MEMORY_MMAP)
        fcntl.ioctl(self._fd, VIDIOC_REQBUFS, req)
        count = struct.unpack_from("<I", req, 0)[0]
        if count < 2:
            raise OSError("버퍼 할당 실패")
        for i in range(count):
            buf = bytearray(BUF_SIZE)
            struct.pack_into("<II", buf, 0, i, BUF_TYPE_VIDEO_CAPTURE)
            struct.pack_into("<I", buf, 60, MEMORY_MMAP)
            fcntl.ioctl(self._fd, VIDIOC_QUERYBUF, buf)
            length = struct.unpack_from("<I", buf, 72)[0]
            offset = struct.unpack_from("<I", buf, 64)[0]
            self._bufs.append(mmap.mmap(self._fd, length, mmap.MAP_SHARED, mmap.PROT_READ, offset=offset))
            fcntl.ioctl(self._fd, VIDIOC_QBUF, buf)
        fcntl.ioctl(self._fd, VIDIOC_STREAMON, struct.pack("<I", BUF_TYPE_VIDEO_CAPTURE))

    def _close(self) -> None:
        if self._fd >= 0:
            try:
                fcntl.ioctl(self._fd, VIDIOC_STREAMOFF, struct.pack("<I", BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
        for m in self._bufs:
            try:
                m.close()
            except Exception:  # noqa: BLE001
                pass
        self._bufs = []
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1

    def _decode(self, data: bytes) -> Optional[Image.Image]:
        try:
            if self._fourcc == FOURCC_MJPG:
                return Image.open(io.BytesIO(data)).convert("RGB")
            w, h = self.width, self.height
            data = data[: w * h * 2]
            y = Image.frombytes("L", (w, h), data[0::2])
            cb = Image.frombytes("L", (w // 2, h), data[1::4]).resize((w, h))
            cr = Image.frombytes("L", (w // 2, h), data[3::4]).resize((w, h))
            return Image.merge("YCbCr", (y, cb, cr)).convert("RGB")
        except Exception:  # noqa: BLE001  (corrupt frame)
            return None

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                r, _, _ = select.select([self._fd], [], [], 0.5)
                if not r:
                    continue
                buf = bytearray(BUF_SIZE)
                struct.pack_into("<II", buf, 0, 0, BUF_TYPE_VIDEO_CAPTURE)
                struct.pack_into("<I", buf, 60, MEMORY_MMAP)
                fcntl.ioctl(self._fd, VIDIOC_DQBUF, buf)
                idx = struct.unpack_from("<I", buf, 0)[0]
                used = struct.unpack_from("<I", buf, 8)[0]
                data = bytes(self._bufs[idx][:used])
                fcntl.ioctl(self._fd, VIDIOC_QBUF, buf)
                img = self._decode(data)
                if img is not None:
                    with self._lock:
                        self._latest, self._stamp = img, time.monotonic()
            except BlockingIOError:
                continue
            except Exception as exc:  # noqa: BLE001
                self.error = f"{type(exc).__name__}: {exc}"
                time.sleep(0.2)

    def latest(self) -> Optional[Image.Image]:
        with self._lock:
            if self._latest is None or time.monotonic() - self._stamp > 2.0:
                return None
            return self._latest.copy()

    def get_controls(self) -> List[Dict[str, Any]]:
        if self._fd < 0:
            return []
        out: List[Dict[str, Any]] = []
        for key, cid, label, kind in CAM_CONTROL_SPECS:
            q = bytearray(68)
            struct.pack_into("<I", q, 0, cid)
            try:
                fcntl.ioctl(self._fd, VIDIOC_QUERYCTRL, q)
            except OSError:
                continue
            mn, mx, step, default, flags = struct.unpack_from("<iiiiI", q, 40)
            if flags & V4L2_CTRL_FLAG_DISABLED:
                continue
            g = bytearray(8)
            struct.pack_into("<Ii", g, 0, cid, 0)
            try:
                fcntl.ioctl(self._fd, VIDIOC_G_CTRL, g)
                val = struct.unpack_from("<Ii", g, 0)[1]
            except OSError:
                val = default
            out.append({
                "key": key, "label": label, "kind": kind,
                "min": mn, "max": mx, "step": max(1, step), "default": default, "value": val,
            })
        return out

    def set_control(self, key: str, value: Any) -> Tuple[bool, str]:
        if self._fd < 0:
            return False, "카메라가 열려 있지 않습니다."
        spec = _SPEC_BY_KEY.get(key)
        if not spec:
            return False, f"지원하지 않는 제어 항목: {key}"
        cid, label, _ = spec
        val = int(round(float(value)))
        # Auto-switch to manual mode before applying manual exposure or WB temperature
        if key == "exposure":
            try:
                fcntl.ioctl(self._fd, VIDIOC_S_CTRL, bytearray(struct.pack("<Ii", 0x009A0901, 1)))
            except OSError:
                pass
        elif key == "wb_temp":
            try:
                fcntl.ioctl(self._fd, VIDIOC_S_CTRL, bytearray(struct.pack("<Ii", 0x0098090C, 0)))
            except OSError:
                pass
        try:
            fcntl.ioctl(self._fd, VIDIOC_S_CTRL, bytearray(struct.pack("<Ii", cid, val)))
        except OSError as exc:
            return False, f"{label} 설정 실패: {exc}"
        return True, f"{label} = {val}"

    def reset_controls(self) -> Tuple[bool, str]:
        ctrls = self.get_controls()
        if not ctrls:
            return False, "조절 가능한 카메라 항목이 없습니다."
        # Restore manual sliders first, then auto modes
        ordered = sorted(ctrls, key=lambda c: 1 if c["key"] in ("auto_exposure", "auto_wb") else 0)
        for c in ordered:
            cid = _SPEC_BY_KEY[c["key"]][0]
            try:
                fcntl.ioctl(self._fd, VIDIOC_S_CTRL, bytearray(struct.pack("<Ii", cid, int(c["default"]))))
            except OSError:
                pass
        return True, "카메라 설정 기본값 복원"


class VirtualCamera:
    """Synthetic top-down scene: gray workbench with colored parts (editable)."""

    kind = "virtual"
    width, height = 640, 480

    def __init__(self) -> None:
        # part: id, color(RGB), shape, center px, angle deg, size px (w,h), defect(bool)
        self.parts: List[Dict[str, Any]] = [
            {"id": 1, "color": [220, 50, 50], "shape": "rect", "u": 220, "v": 200, "angle": 20, "w": 70, "h": 44, "defect": False},
            {"id": 2, "color": [50, 90, 220], "shape": "rect", "u": 430, "v": 290, "angle": -35, "w": 70, "h": 44, "defect": True},
        ]
        self.error = ""

    def start(self) -> Tuple[bool, str]:
        return True, "virtual scene"

    def stop(self) -> None:
        pass

    def set_parts(self, parts: List[Dict[str, Any]]) -> None:
        self.parts = parts

    def get_controls(self) -> List[Dict[str, Any]]:
        return []

    def set_control(self, key: str, value: Any) -> Tuple[bool, str]:
        return False, "실물 USB 카메라를 선택하면 조절할 수 있습니다."

    def reset_controls(self) -> Tuple[bool, str]:
        return False, "실물 USB 카메라를 선택하면 조절할 수 있습니다."

    def latest(self) -> Optional[Image.Image]:
        import math

        img = Image.new("RGB", (self.width, self.height), (172, 176, 182))
        d = ImageDraw.Draw(img)
        for gx in range(0, self.width, 40):
            d.line([(gx, 0), (gx, self.height)], fill=(160, 164, 170))
        for gy in range(0, self.height, 40):
            d.line([(0, gy), (self.width, gy)], fill=(160, 164, 170))
        for p in self.parts:
            a = math.radians(p["angle"])
            hw, hh = p["w"] / 2, p["h"] / 2
            pts = []
            for sx, sy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)):
                pts.append((p["u"] + sx * math.cos(a) - sy * math.sin(a), p["v"] + sx * math.sin(a) + sy * math.cos(a)))
            d.polygon(pts, fill=tuple(p["color"]))
            if p.get("defect"):  # scratch / hole → area drop & dark spot
                d.ellipse([p["u"] - 9, p["v"] - 9, p["u"] + 9, p["v"] + 9], fill=(172, 176, 182))
        return img
