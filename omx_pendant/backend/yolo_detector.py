"""YOLO (ONNX Runtime) Object Detector for OMX Teach Pendant Vision Studio.

Designed to work cleanly alongside the pure-Python color detector:
  - Gracefully reports availability if `onnxruntime` / `numpy` are not yet installed.
  - Supports Ultralytics YOLOv8 / YOLO11 ONNX exports:
      * standard raw output: (1, 4 + C, N) or (1, N, 4 + C)
      * end-to-end NMS output: (1, N, 6) -> [x1, y1, x2, y2, conf, cls_id]
  - Automatically reads class names from ONNX model metadata (`names`) or sidecar
    `<model>.names.json` / `<model>.txt`.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from PIL import Image

try:
    import numpy as np  # type: ignore
    import onnxruntime as ort  # type: ignore

    HAS_ONNX = True
    _IMPORT_ERR = ""
except Exception as exc:  # noqa: BLE001
    np = None
    ort = None
    HAS_ONNX = False
    _IMPORT_ERR = str(exc)


def onnx_status() -> Tuple[bool, str]:
    if HAS_ONNX:
        return True, f"ONNX Runtime {ort.__version__}"
    return False, f"미설치 (.venv에 onnxruntime, numpy 필요)"


def list_onnx_models(models_dir: Path) -> List[str]:
    if not models_dir.is_dir():
        return []
    return sorted(p.name for p in models_dir.glob("*.onnx") if p.is_file())


def _parse_names_meta(model_path: Path, session: Any) -> Dict[int, str]:
    # 1. Sidecar JSON or TXT file (overrides metadata if present)
    side_json = model_path.with_suffix(".names.json")
    if side_json.is_file():
        try:
            raw = json.loads(side_json.read_text(encoding="utf-8"))
            if isinstance(raw, list):
                return {i: str(n) for i, n in enumerate(raw)}
            if isinstance(raw, dict):
                return {int(k): str(v) for k, v in raw.items()}
        except Exception:  # noqa: BLE001
            pass

    side_txt = model_path.with_suffix(".txt")
    if side_txt.is_file():
        lines = [ln.strip() for ln in side_txt.read_text(encoding="utf-8").splitlines() if ln.strip()]
        if lines:
            return {i: n for i, n in enumerate(lines)}

    # 2. Ultralytics ONNX metadata ("names": "{0: 'good', 1: 'defect'}")
    try:
        meta = session.get_modelmeta().custom_metadata_map or {}
        if "names" in meta:
            parsed = ast.literal_eval(meta["names"])
            if isinstance(parsed, dict):
                return {int(k): str(v) for k, v in parsed.items()}
            if isinstance(parsed, list):
                return {i: str(v) for i, v in enumerate(parsed)}
    except Exception:  # noqa: BLE001
        pass

    return {}


def _nms_xyxy(boxes: Any, scores: Any, iou_thresh: float = 0.45) -> List[int]:
    if len(boxes) == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = inter / np.maximum(areas[i] + areas[rest] - inter, 1e-6)
        order = rest[iou <= iou_thresh]
    return keep


class YoloOnnxRunner:
    """Caches ONNX sessions by path and runs inference on PIL RGB images."""

    def __init__(self) -> None:
        self._cache: Dict[str, Tuple[Any, str, int, int, Dict[int, str]]] = {}

    def _get_session(self, model_path: Path) -> Tuple[Any, str, int, int, Dict[int, str]]:
        key = str(model_path.resolve())
        if key in self._cache:
            return self._cache[key]
        providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        avail = set(ort.get_available_providers())
        use = [p for p in providers if p in avail] or ["CPUExecutionProvider"]
        sess = ort.InferenceSession(key, providers=use)
        inp = sess.get_inputs()[0]
        shape = inp.shape
        ih = int(shape[2]) if len(shape) >= 4 and isinstance(shape[2], int) else 640
        iw = int(shape[3]) if len(shape) >= 4 and isinstance(shape[3], int) else 640
        names = _parse_names_meta(model_path, sess)
        entry = (sess, inp.name, iw, ih, names)
        self._cache[key] = entry
        return entry

    def detect(self, img: Image.Image, model_path: Path, conf_thresh: float = 0.45, iou_thresh: float = 0.45) -> List[Dict[str, Any]]:
        if not HAS_ONNX:
            raise RuntimeError("ONNX Runtime / NumPy가 설치되지 않았습니다. (.venv 설치 필요)")
        if not model_path.is_file():
            raise FileNotFoundError(f"ONNX 모델 파일 없음: {model_path.name}")

        sess, inp_name, iw, ih, names = self._get_session(model_path)
        W, H = img.size

        # Letterbox resize preserving aspect ratio
        scale = min(iw / W, ih / H)
        nw, nh = int(round(W * scale)), int(round(H * scale))
        pad_x, pad_y = (iw - nw) / 2.0, (ih - nh) / 2.0
        resized = img.resize((nw, nh), Image.BILINEAR)
        canvas = Image.new("RGB", (iw, ih), (114, 114, 114))
        canvas.paste(resized, (int(round(pad_x)), int(round(pad_y))))

        arr = np.asarray(canvas, dtype=np.float32) / 255.0
        blob = np.transpose(arr, (2, 0, 1))[None, ...]  # (1, 3, H, W)
        out = sess.run(None, {inp_name: blob})[0]
        pred = np.squeeze(out, axis=0)

        boxes_list: List[List[float]] = []
        scores_list: List[float] = []
        cls_list: List[int] = []

        # Case 1: End-to-end NMS output (N, 6) -> [x1, y1, x2, y2, conf, cls]
        if pred.ndim == 2 and pred.shape[1] == 6:
            for row in pred:
                c = float(row[4])
                if c >= conf_thresh:
                    boxes_list.append([float(row[0]), float(row[1]), float(row[2]), float(row[3])])
                    scores_list.append(c)
                    cls_list.append(int(row[5]))
        else:
            # Case 2: Raw Ultralytics output (4+C, N) or (N, 4+C)
            if pred.ndim == 2 and pred.shape[0] < pred.shape[1]:
                pred = pred.T  # -> (N, 4+C)
            if pred.ndim != 2 or pred.shape[1] < 5:
                raise RuntimeError(f"지원하지 않는 YOLO 출력 텐서 형태: {pred.shape}")
            xywh = pred[:, :4]
            cls_scores = pred[:, 4:]
            cls_ids = np.argmax(cls_scores, axis=1)
            confs = cls_scores[np.arange(len(cls_ids)), cls_ids]
            keep_mask = confs >= conf_thresh
            xywh = xywh[keep_mask]
            confs = confs[keep_mask]
            cls_ids = cls_ids[keep_mask]
            if len(xywh) > 0:
                cx, cy, bw, bh = xywh[:, 0], xywh[:, 1], xywh[:, 2], xywh[:, 3]
                x1, y1, x2, y2 = cx - bw / 2.0, cy - bh / 2.0, cx + bw / 2.0, cy + bh / 2.0
                b_arr = np.stack([x1, y1, x2, y2], axis=1)
                for idx in _nms_xyxy(b_arr, confs, iou_thresh=iou_thresh):
                    boxes_list.append(b_arr[idx].tolist())
                    scores_list.append(float(confs[idx]))
                    cls_list.append(int(cls_ids[idx]))

        objs: List[Dict[str, Any]] = []
        for (x1, y1, x2, y2), sc, cid in zip(boxes_list, scores_list, cls_list):
            # Map letterbox coords back to original image pixels
            u0 = max(0.0, min(float(W), (x1 - pad_x) / scale))
            v0 = max(0.0, min(float(H), (y1 - pad_y) / scale))
            u1 = max(0.0, min(float(W), (x2 - pad_x) / scale))
            v1 = max(0.0, min(float(H), (y2 - pad_y) / scale))
            bw, bh = max(1.0, u1 - u0), max(1.0, v1 - v0)
            label = names.get(cid, f"class_{cid}")
            objs.append({
                "u": round((u0 + u1) / 2.0, 1),
                "v": round((v0 + v1) / 2.0, 1),
                "angle_deg": 0.0 if bw >= bh else 90.0,
                "area": int(bw * bh),
                "major_px": round(max(bw, bh), 1),
                "minor_px": round(min(bw, bh), 1),
                "fill": 1.0,
                "label": label,
                "class_id": cid,
                "conf": round(sc, 3),
                "bbox": [round(u0, 1), round(v0, 1), round(u1, 1), round(v1, 1)],
            })
        return objs


def judge_yolo(obj: Dict[str, Any], job: Dict[str, Any]) -> Tuple[bool, List[str]]:
    """PASS/FAIL judgment based on YOLO class name and confidence threshold."""
    reasons: List[str] = []
    label = str(obj.get("label", "")).strip().lower()
    conf = float(obj.get("conf", 0.0))
    min_conf = float(job.get("conf", 0.45))

    if conf < min_conf:
        reasons.append(f"신뢰도 부족 {conf:.2f}<{min_conf:.2f}")

    fail_set = {s.strip().lower() for s in str(job.get("fail_classes", "")).split(",") if s.strip()}
    pass_set = {s.strip().lower() for s in str(job.get("pass_classes", "")).split(",") if s.strip()}

    if label in fail_set:
        reasons.append(f"불량 클래스({obj.get('label')})")
    elif pass_set and label not in pass_set:
        reasons.append(f"허용 외 클래스({obj.get('label')})")

    return (not reasons), reasons
