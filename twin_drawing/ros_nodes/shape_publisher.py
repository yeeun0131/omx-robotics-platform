#!/usr/bin/env python3
"""Shape & trajectory generator with workspace safety validation & rectangular exclusion zone clipping.

Supports:
1. Direct ROS 2 PoseArray publishing to `/drawing_trajectory` (using `z = -1.0` pen-up separators
   supported natively by `omx_trajectory_controller_node.py` to lift over exclusion zones / multi-strokes).
2. Clean PNG export for the official tutorial's `shape_detector_node.py` pipeline.

Shapes supported: circle, triangle, square, polygon, star, heart, custom_json.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Iterable

DEFAULT_BOUNDS = {
    "x_min": 0.10,
    "x_max": 0.26,
    "y_min": -0.13,
    "y_max": 0.13,
    "z_min": 0.015,
    "z_max": 0.15,
}

PEN_UP_Z = -1.0
MAX_POINTS_3D = 6000


def interpolate_polyline(
    vertices: list[tuple[float, float]],
    num_points: int,
    closed: bool = True,
) -> list[tuple[float, float]]:
    if len(vertices) < 2:
        return list(vertices)
    pts = list(vertices)
    if closed and pts[0] != pts[-1]:
        pts.append(pts[0])

    seg_lengths: list[float] = []
    total = 0.0
    for i in range(len(pts) - 1):
        length = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        seg_lengths.append(length)
        total += length

    if total <= 1e-9 or num_points <= 2:
        return pts

    samples: list[tuple[float, float]] = []
    steps = max(num_points, len(pts))
    for k in range(steps):
        target = total * (k / (steps - 1))
        acc = 0.0
        for i, seg_len in enumerate(seg_lengths):
            if seg_len <= 1e-12:
                continue
            if acc + seg_len >= target or i == len(seg_lengths) - 1:
                t = max(0.0, min(1.0, (target - acc) / seg_len))
                x = pts[i][0] + t * (pts[i + 1][0] - pts[i][0])
                y = pts[i][1] + t * (pts[i + 1][1] - pts[i][1])
                samples.append((x, y))
                break
            acc += seg_len
    return samples


def rotate_points(
    points: Iterable[tuple[float, float]],
    cx: float,
    cy: float,
    rotation_deg: float,
) -> list[tuple[float, float]]:
    rad = math.radians(rotation_deg)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    return [
        (cx + (x - cx) * cos_a - (y - cy) * sin_a, cy + (x - cx) * sin_a + (y - cy) * cos_a)
        for x, y in points
    ]


def _finalize_closed_loop(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Add start settling dwell, slight seam overlap, and end settling dwell."""
    if len(pts) < 3:
        return pts
    overlap = pts[1 : min(4, len(pts))]
    end_pt = overlap[-1] if overlap else pts[-1]
    return [pts[0], pts[0], pts[0], *pts, *overlap, end_pt, end_pt, end_pt]


def _finalize_open_stroke(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Add brief start/end dwell points on open clipped strokes for crisp landing & lift-off."""
    if len(pts) < 2:
        return pts
    return [pts[0], pts[0], *pts, pts[-1], pts[-1]]


# ---- Rectangular Exclusion Zone Subtraction (Liang-Barsky) ----
def normalize_rect(r: dict) -> dict[str, float]:
    x0, x1 = float(r["x_min"]), float(r["x_max"])
    y0, y1 = float(r["y_min"]), float(r["y_max"])
    return {
        "x_min": min(x0, x1),
        "x_max": max(x0, x1),
        "y_min": min(y0, y1),
        "y_max": max(y0, y1),
    }


def subtract_rect_from_segment(
    p0: tuple[float, float],
    p1: tuple[float, float],
    rect: dict[str, float],
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Return 0, 1, or 2 sub-segments of p0->p1 that lie OUTSIDE the open interior of rect."""
    x0, x1 = rect["x_min"], rect["x_max"]
    y0, y1 = rect["y_min"], rect["y_max"]
    if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6:
        return [(p0, p1)]

    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    te, tl = 0.0, 1.0
    checks = (
        (-dx, p0[0] - x0),
        (dx, x1 - p0[0]),
        (-dy, p0[1] - y0),
        (dy, y1 - p0[1]),
    )
    for pk, qk in checks:
        if abs(pk) < 1e-12:
            # Parallel to edge: if on or outside edge, segment never enters open interior
            if qk <= 1e-9:
                return [(p0, p1)]
        else:
            t = qk / pk
            if pk < 0:
                if t > te:
                    te = t
            else:
                if t < tl:
                    tl = t
            if te >= tl - 1e-7:
                return [(p0, p1)]

    out: list[tuple[tuple[float, float], tuple[float, float]]] = []
    if te > 1e-6:
        mid0 = (p0[0] + te * dx, p0[1] + te * dy)
        if math.hypot(mid0[0] - p0[0], mid0[1] - p0[1]) > 1e-6:
            out.append((p0, mid0))
    if tl < 1.0 - 1e-6:
        mid1 = (p0[0] + tl * dx, p0[1] + tl * dy)
        if math.hypot(p1[0] - mid1[0], p1[1] - mid1[1]) > 1e-6:
            out.append((mid1, p1))
    return out


def clip_stroke_against_rects(
    stroke: list[tuple[float, float]],
    rects: list[dict[str, float]],
    was_closed: bool = False,
) -> list[list[tuple[float, float]]]:
    """Clip a single polyline stroke against multiple exclusion rectangles, returning disjoint sub-strokes."""
    if len(stroke) < 2:
        return []
    norm_rects = [normalize_rect(r) for r in rects]
    if not norm_rects:
        return [_finalize_closed_loop(stroke) if was_closed else _finalize_open_stroke(stroke)]

    # Break stroke into segments and subtract every exclusion rect
    kept_segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for i in range(len(stroke) - 1):
        pieces = [(stroke[i], stroke[i + 1])]
        for r in norm_rects:
            next_pieces = []
            for seg_a, seg_b in pieces:
                next_pieces.extend(subtract_rect_from_segment(seg_a, seg_b, r))
            pieces = next_pieces
            if not pieces:
                break
        kept_segments.extend(pieces)

    if not kept_segments:
        return []

    # Stitch contiguous segments back into sub-polylines
    subs: list[list[tuple[float, float]]] = []
    cur: list[tuple[float, float]] = [kept_segments[0][0], kept_segments[0][1]]
    for a, b in kept_segments[1:]:
        if math.hypot(a[0] - cur[-1][0], a[1] - cur[-1][1]) <= 1e-5:
            cur.append(b)
        else:
            if len(cur) >= 2:
                subs.append(cur)
            cur = [a, b]
    if len(cur) >= 2:
        subs.append(cur)

    # If the original shape was closed and its seam (start==end) was NOT inside an exclusion rect,
    # merge the last sub-stroke with the first sub-stroke so there is no artificial lift at theta=0!
    if was_closed and len(subs) >= 2:
        if math.hypot(subs[-1][-1][0] - subs[0][0][0], subs[-1][-1][1] - subs[0][0][1]) <= 1e-4:
            subs[0] = subs[-1] + subs[0][1:]
            subs.pop()

    # Finalize dwell/overlap
    if was_closed and len(subs) == 1 and math.hypot(subs[0][-1][0] - subs[0][0][0], subs[0][-1][1] - subs[0][0][1]) <= 1e-4:
        return [_finalize_closed_loop(subs[0])]

    return [_finalize_open_stroke(s) for s in subs if len(s) >= 2]


def generate_raw_strokes_xy(
    shape: str,
    cx: float = 0.18,
    cy: float = 0.0,
    radius: float = 0.04,
    num_points: int = 100,
    rotation_deg: float = 0.0,
    sides: int = 5,
    custom_json_path: str | None = None,
) -> tuple[list[list[tuple[float, float]]], bool]:
    """Return (list_of_raw_strokes_xy, is_closed_single_shape)."""
    shape = shape.lower()
    if shape == "circle":
        n = max(24, num_points)
        pts = [
            (cx + radius * math.cos(2.0 * math.pi * i / n), cy + radius * math.sin(2.0 * math.pi * i / n))
            for i in range(n + 1)
        ]
        return [pts], True

    if shape == "triangle":
        verts = [
            (cx + radius * math.cos(math.radians(90.0 + 120.0 * i)), cy + radius * math.sin(math.radians(90.0 + 120.0 * i)))
            for i in range(3)
        ]
        return [interpolate_polyline(rotate_points(verts, cx, cy, rotation_deg), num_points, closed=True)], True

    if shape == "square":
        verts = [
            (cx + radius * math.cos(math.radians(45.0 + 90.0 * i)), cy + radius * math.sin(math.radians(45.0 + 90.0 * i)))
            for i in range(4)
        ]
        return [interpolate_polyline(rotate_points(verts, cx, cy, rotation_deg), num_points, closed=True)], True

    if shape == "polygon":
        s = max(3, int(sides))
        verts = [
            (cx + radius * math.cos(2.0 * math.pi * i / s), cy + radius * math.sin(2.0 * math.pi * i / s))
            for i in range(s)
        ]
        return [interpolate_polyline(rotate_points(verts, cx, cy, rotation_deg), num_points, closed=True)], True

    if shape == "star":
        inner = radius * 0.45
        verts = []
        for i in range(10):
            r = radius if i % 2 == 0 else inner
            angle = math.radians(90.0 + 36.0 * i)
            verts.append((cx + r * math.cos(angle), cy + r * math.sin(angle)))
        return [interpolate_polyline(rotate_points(verts, cx, cy, rotation_deg), max(num_points, 120), closed=True)], True

    if shape == "heart":
        n = max(60, num_points)
        raw = []
        for i in range(n + 1):
            t = 2.0 * math.pi * i / n
            hx = 16.0 * (math.sin(t) ** 3)
            hy = 13.0 * math.cos(t) - 5.0 * math.cos(2 * t) - 2.0 * math.cos(3 * t) - math.cos(4 * t)
            raw.append((cx + (hy / 16.0) * radius, cy + (hx / 16.0) * radius))
        return [rotate_points(raw, cx, cy, rotation_deg)], True

    if shape == "custom_json":
        if not custom_json_path:
            raise ValueError("custom_json requires --json-file path")
        data = json.loads(Path(custom_json_path).read_text(encoding="utf-8"))
        strokes: list[list[tuple[float, float]]] = []
        if isinstance(data, dict) and "strokes" in data:
            for st in data["strokes"]:
                pts = [(float(p[0]), float(p[1])) for p in st]
                if len(pts) >= 2:
                    strokes.append(interpolate_polyline(pts, max(10, num_points // max(1, len(data["strokes"]))), closed=False))
        elif isinstance(data, dict) and "points" in data:
            pts = [(float(p[0]), float(p[1])) for p in data["points"]]
            if len(pts) >= 2:
                strokes.append(interpolate_polyline(pts, num_points, closed=False))
        elif isinstance(data, list):
            pts = [(float(p[0]), float(p[1])) for p in data]
            if len(pts) >= 2:
                strokes.append(interpolate_polyline(pts, num_points, closed=False))
        else:
            raise ValueError("Unsupported JSON format")
        if not strokes:
            raise ValueError("custom_json must contain at least 1 stroke with >= 2 points")
        return strokes, False

    raise ValueError(f"Unknown shape: {shape}")


def generate_strokes_xy(
    shape: str,
    cx: float = 0.18,
    cy: float = 0.0,
    radius: float = 0.04,
    num_points: int = 100,
    rotation_deg: float = 0.0,
    sides: int = 5,
    custom_json_path: str | None = None,
    exclude_rects: list[dict[str, float]] | None = None,
) -> list[list[tuple[float, float]]]:
    raw_strokes, is_closed = generate_raw_strokes_xy(
        shape=shape,
        cx=cx,
        cy=cy,
        radius=radius,
        num_points=num_points,
        rotation_deg=rotation_deg,
        sides=sides,
        custom_json_path=custom_json_path,
    )
    rects = exclude_rects or []
    final_strokes: list[list[tuple[float, float]]] = []
    for st in raw_strokes:
        final_strokes.extend(clip_stroke_against_rects(st, rects, was_closed=is_closed))
    return final_strokes


def generate_shape_xy(
    shape: str,
    cx: float = 0.18,
    cy: float = 0.0,
    radius: float = 0.04,
    num_points: int = 100,
    rotation_deg: float = 0.0,
    sides: int = 5,
    custom_json_path: str | None = None,
) -> list[tuple[float, float]]:
    """Backward-compatible single flat list helper."""
    strokes = generate_strokes_xy(shape, cx, cy, radius, num_points, rotation_deg, sides, custom_json_path)
    return [pt for st in strokes for pt in st]


def strokes_to_pose_xyz(strokes: list[list[tuple[float, float]]], z: float) -> list[tuple[float, float, float]]:
    """Pack multiple disjoint strokes into PoseArray XYZ tuples separated by PEN_UP_Z (-1.0)."""
    out: list[tuple[float, float, float]] = []
    for idx, st in enumerate(strokes):
        if idx > 0:
            out.append((0.0, 0.0, PEN_UP_Z))
        for x, y in st:
            out.append((x, y, z))
    return out


def strokes3d_to_pose_xyz(strokes3d: list[list[list[float]]]) -> list[tuple[float, float, float]]:
    """3D strokes ([x, y, z] points) -> PoseArray XYZ tuples, separated by PEN_UP_Z (-1.0) between strokes."""
    out: list[tuple[float, float, float]] = []
    for idx, st in enumerate(strokes3d):
        if len(st) < 2:
            continue
        if out:
            out.append((0.0, 0.0, PEN_UP_Z))
        out.extend((float(p[0]), float(p[1]), float(p[2])) for p in st)
    return out


def load_strokes3d(path: str) -> list[list[list[float]]]:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    strokes = data["strokes3d"] if isinstance(data, dict) else data
    if not isinstance(strokes, list) or sum(len(s) for s in strokes) > MAX_POINTS_3D:
        raise ValueError(f"strokes3d 형식 오류 또는 점이 너무 많습니다 (최대 {MAX_POINTS_3D}).")
    for st in strokes:
        for p in st:
            if len(p) != 3 or not all(math.isfinite(float(v)) for v in p):
                raise ValueError("모든 점은 유한한 [x, y, z] 숫자여야 합니다.")
    return strokes


def validate_points(
    points_xyz: list[tuple[float, float, float]],
    bounds: dict[str, float] | None = None,
) -> tuple[bool, list[str]]:
    b = {**DEFAULT_BOUNDS, **(bounds or {})}
    draw_pts = [p for p in points_xyz if p[2] >= 0.0]
    if not draw_pts:
        return False, ["그릴 경로가 비어 있습니다 (모두 제외 구역 안에 있음)."]

    errors: list[str] = []
    xs = [p[0] for p in draw_pts]
    ys = [p[1] for p in draw_pts]
    zs = [p[2] for p in draw_pts]

    if min(xs) < b["x_min"] or max(xs) > b["x_max"]:
        errors.append(f"X 범위 초과: [{min(xs):.3f}, {max(xs):.3f}] (허용: {b['x_min']:.3f}~{b['x_max']:.3f})")
    if min(ys) < b["y_min"] or max(ys) > b["y_max"]:
        errors.append(f"Y 범위 초과: [{min(ys):.3f}, {max(ys):.3f}] (허용: {b['y_min']:.3f}~{b['y_max']:.3f})")
    if min(zs) < b["z_min"] or max(zs) > b["z_max"]:
        errors.append(f"Z 범위 초과: [{min(zs):.3f}, {max(zs):.3f}] (허용: {b['z_min']:.3f}~{b['z_max']:.3f})")

    return len(errors) == 0, errors


def export_png(points_xy: list[tuple[float, float]], out_path: str, bounds: dict[str, float] | None = None, size: int = 512) -> None:
    b = {**DEFAULT_BOUNDS, **(bounds or {})}
    margin = int(size * 0.08)
    span = max(1e-6, b["x_max"] - b["x_min"], b["y_max"] - b["y_min"])

    def to_px(x: float, y: float) -> tuple[int, int]:
        px = int(margin + ((b["y_max"] - y) / span) * (size - 2 * margin))
        py = int(margin + ((b["x_max"] - x) / span) * (size - 2 * margin))
        return px, py

    pixels = [to_px(x, y) for x, y in points_xy]
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)

    try:
        import cv2
        import numpy as np

        img = np.full((size, size), 255, dtype=np.uint8)
        arr = np.array(pixels, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(img, [arr], isClosed=False, color=0, thickness=5, lineType=cv2.LINE_AA)
        cv2.imwrite(out_path, img)
        return
    except ImportError:
        pass

    from PIL import Image, ImageDraw

    img = Image.new("L", (size, size), color=255)
    draw = ImageDraw.Draw(img)
    draw.line(pixels, fill=0, width=5)
    img.save(out_path)


def publish_ros2(
    points_xyz: list[tuple[float, float, float]],
    topic: str,
    frame_id: str,
    auto_start: bool,
    trigger_topic: str,
) -> None:
    import rclpy
    from geometry_msgs.msg import Pose, PoseArray
    from rclpy.node import Node
    from std_msgs.msg import Bool

    rclpy.init()
    node = Node("omx_shape_publisher")
    traj_pub = node.create_publisher(PoseArray, topic, 10)
    trigger_pub = node.create_publisher(Bool, trigger_topic, 10)

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and traj_pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    sub_count = traj_pub.get_subscription_count()
    stroke_count = 1 + sum(1 for _, _, z in points_xyz if z < 0.0)
    node.get_logger().info(f"Publishing {len(points_xyz)} poses ({stroke_count} strokes) to {topic} (subscribers={sub_count})")

    msg = PoseArray()
    msg.header.frame_id = frame_id
    msg.header.stamp = node.get_clock().now().to_msg()
    for x, y, z in points_xyz:
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.w = 1.0
        msg.poses.append(pose)

    traj_pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.2)

    if auto_start:
        time.sleep(0.5)
        start_msg = Bool()
        start_msg.data = True
        trigger_pub.publish(start_msg)
        node.get_logger().info(f"Published start trigger=True to {trigger_topic}")
        rclpy.spin_once(node, timeout_sec=0.2)

    time.sleep(0.3)
    node.destroy_node()
    rclpy.shutdown()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="OMX shape trajectory generator with safety & exclusion zones")
    p.add_argument("--shape", required=True, choices=["circle", "triangle", "square", "polygon", "star", "heart", "custom_json", "custom_3d"])
    p.add_argument("--cx", type=float, default=0.18)
    p.add_argument("--cy", type=float, default=0.0)
    p.add_argument("--radius", type=float, default=0.04)
    p.add_argument("--z", type=float, default=0.025)
    p.add_argument("--points", type=int, default=100)
    p.add_argument("--rotation", type=float, default=0.0)
    p.add_argument("--sides", type=int, default=5)
    p.add_argument("--json-file", default=None)
    p.add_argument("--exclude-rects", default=None, help="JSON list of {x_min, x_max, y_min, y_max}")
    p.add_argument("--topic", default="/drawing_trajectory")
    p.add_argument("--trigger-topic", default="/start_drawing")
    p.add_argument("--frame-id", default="link0")
    p.add_argument("--auto-start", action="store_true")
    p.add_argument("--export-png", default=None)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--x-min", type=float, default=DEFAULT_BOUNDS["x_min"])
    p.add_argument("--x-max", type=float, default=DEFAULT_BOUNDS["x_max"])
    p.add_argument("--y-min", type=float, default=DEFAULT_BOUNDS["y_min"])
    p.add_argument("--y-max", type=float, default=DEFAULT_BOUNDS["y_max"])
    p.add_argument("--z-min", type=float, default=DEFAULT_BOUNDS["z_min"])
    p.add_argument("--z-max", type=float, default=DEFAULT_BOUNDS["z_max"])
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    bounds = {
        "x_min": args.x_min,
        "x_max": args.x_max,
        "y_min": args.y_min,
        "y_max": args.y_max,
        "z_min": args.z_min,
        "z_max": args.z_max,
    }
    exclude_rects = json.loads(args.exclude_rects) if args.exclude_rects else []

    if args.shape == "custom_3d":
        try:
            strokes3d = load_strokes3d(args.json_file)
        except (OSError, ValueError, KeyError) as exc:
            print(f"[ERROR] 3D 경로 읽기 실패: {exc}", file=sys.stderr)
            return 2
        pts_xyz = strokes3d_to_pose_xyz(strokes3d)
        ok, errors = validate_points(pts_xyz, bounds)
        if not ok:
            print("[SAFETY BLOCK] 작업 영역 안전 검증 실패:", file=sys.stderr)
            for err in errors:
                print(f"  - {err}", file=sys.stderr)
            return 2
        print(f"[OK] shape=custom_3d, strokes={len(strokes3d)}, points={sum(len(s) for s in strokes3d)} (3D 안전 영역 검증 통과)")
        if args.dry_run:
            return 0
        publish_ros2(pts_xyz, args.topic, args.frame_id, args.auto_start, args.trigger_topic)
        return 0

    strokes = generate_strokes_xy(
        shape=args.shape,
        cx=args.cx,
        cy=args.cy,
        radius=args.radius,
        num_points=args.points,
        rotation_deg=args.rotation,
        sides=args.sides,
        custom_json_path=args.json_file,
        exclude_rects=exclude_rects,
    )
    pts_xyz = strokes_to_pose_xyz(strokes, args.z)

    ok, errors = validate_points(pts_xyz, bounds)
    if not ok:
        print("[SAFETY BLOCK] 작업 영역 안전 검증 실패:", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 2

    draw_count = sum(len(s) for s in strokes)
    print(f"[OK] shape={args.shape}, strokes={len(strokes)}, points={draw_count}, z={args.z:.3f}m (안전 영역 검증 통과)")

    if args.export_png:
        flat_xy = [pt for st in strokes for pt in st]
        export_png(flat_xy, args.export_png, bounds)
        print(f"[OK] PNG 저장 완료: {args.export_png}")

    if args.dry_run or args.export_png:
        if args.dry_run:
            return 0
        if not args.auto_start:
            return 0

    publish_ros2(pts_xyz, args.topic, args.frame_id, args.auto_start, args.trigger_topic)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
