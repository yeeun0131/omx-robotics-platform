#!/usr/bin/env python3
"""Persistent 3D pen trail & safety workspace visualizer for RViz.

Listens to TF2 (link0 -> pen_link, fallback end_effector_link) and publishes:
- /pen_trail (visualization_msgs/msg/MarkerArray):
    * Drawn 3D strokes (LINE_STRIP) that remain visible in RViz
    * Semi-transparent drawing plane (CUBE)
    * Safety workspace bounding box wireframe (LINE_LIST)
    * Live pen-tip indicator sphere (SPHERE)
- Control topics:
    * /pen_trail/clear (std_msgs/msg/Empty): Clear drawn strokes
    * /pen_trail/color (std_msgs/msg/String): Change stroke color for next stroke
    * /pen_trail/set_draw_z (std_msgs/msg/Float64): Update drawing Z height
    * /pen_trail/safety_warning (std_msgs/msg/Bool): True when pen exits safe workspace
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, ColorRGBA, Empty, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

COLORS: dict[str, tuple[float, float, float]] = {
    "cyan": (0.0, 0.90, 1.0),
    "red": (1.0, 0.25, 0.25),
    "green": (0.20, 0.95, 0.45),
    "yellow": (1.0, 0.88, 0.15),
    "magenta": (1.0, 0.25, 0.85),
    "orange": (1.0, 0.55, 0.10),
    "white": (0.95, 0.95, 0.95),
}


def rgba(rgb: tuple[float, float, float], a: float = 1.0) -> ColorRGBA:
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))


class PenTrailNode(Node):
    def __init__(self) -> None:
        super().__init__("pen_trail_node")

        self.declare_parameter("base_frame", "link0")
        self.declare_parameter("tip_frame", "pen_link")
        self.declare_parameter("fallback_tip_frame", "end_effector_link")
        self.declare_parameter("drawing_z", 0.025)
        self.declare_parameter("z_tolerance", 0.0022)
        self.declare_parameter("min_point_dist", 0.0015)
        self.declare_parameter("jump_split_dist", 0.04)
        self.declare_parameter("line_width", 0.003)
        self.declare_parameter("color", "cyan")
        self.declare_parameter("x_min", 0.10)
        self.declare_parameter("x_max", 0.26)
        self.declare_parameter("y_min", -0.13)
        self.declare_parameter("y_max", 0.13)
        self.declare_parameter("z_min", 0.015)
        self.declare_parameter("z_max", 0.15)
        self.declare_parameter("always_draw", False)

        self.base_frame = str(self.get_parameter("base_frame").value)
        self.tip_frame = str(self.get_parameter("tip_frame").value)
        self.fallback_tip_frame = str(self.get_parameter("fallback_tip_frame").value)
        self.drawing_z = float(self.get_parameter("drawing_z").value)
        self.z_tolerance = float(self.get_parameter("z_tolerance").value)
        self.min_point_dist = float(self.get_parameter("min_point_dist").value)
        self.jump_split_dist = float(self.get_parameter("jump_split_dist").value)
        self.line_width = float(self.get_parameter("line_width").value)
        self.always_draw = bool(self.get_parameter("always_draw").value)

        self.x_min = float(self.get_parameter("x_min").value)
        self.x_max = float(self.get_parameter("x_max").value)
        self.y_min = float(self.get_parameter("y_min").value)
        self.y_max = float(self.get_parameter("y_max").value)
        self.z_min = float(self.get_parameter("z_min").value)
        self.z_max = float(self.get_parameter("z_max").value)

        col_name = str(self.get_parameter("color").value).lower()
        self.active_color = COLORS.get(col_name, COLORS["cyan"])

        # Each stroke: {"points": [Point, ...], "color": (r,g,b), "id": int}
        self.strokes: list[dict] = []
        self.current_stroke: dict | None = None
        self.next_stroke_id = 1
        self.need_delete_all = False
        self.pending_delete_ids: list[int] = []
        self.active_tip_frame = self.tip_frame
        self.last_warn_time = 0.0
        self.last_tip_pos: tuple[float, float, float] | None = None
        self.prev_sample_z: float | None = None
        self.settled_frames = 0
        self.is_drawing_now = False
        self.out_of_bounds_now = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.marker_pub = self.create_publisher(MarkerArray, "/pen_trail", 10)
        self.safety_pub = self.create_publisher(Bool, "/pen_trail/safety_warning", 10)

        self.create_subscription(Empty, "/pen_trail/clear", self.on_clear, 10)
        self.create_subscription(String, "/pen_trail/color", self.on_color, 10)
        self.create_subscription(Float64, "/pen_trail/set_draw_z", self.on_set_draw_z, 10)
        self.create_subscription(Float64, "/pen_trail/width", self.on_set_width, 10)
        self.create_subscription(Bool, "/pen_trail/always_draw", self.on_always_draw, 10)
        # 컨트롤러가 알려 주는 "지금 그리는 구간" 신호. 미션 중에는 이 신호가 최우선이다.
        self.pen_signal = None
        self.create_subscription(Bool, "/pen_down", self.on_pen_down, 10)
        self.create_subscription(Bool, "/drawing_status", self.on_drawing_status, 10)

        self.create_timer(0.05, self.on_sample)     # 20 Hz sampling
        self.create_timer(0.15, self.on_publish)    # ~6.6 Hz RViz updates

        self.get_logger().info(
            f"PenTrailNode ready | frame={self.base_frame} -> {self.tip_frame} "
            f"(fallback={self.fallback_tip_frame}), drawing_z={self.drawing_z:.3f}m, color={col_name}"
        )

    def on_clear(self, _msg: Empty) -> None:
        self.pending_delete_ids.extend(int(s["id"]) for s in self.strokes)
        self.strokes.clear()
        self.current_stroke = None
        self.need_delete_all = True
        self.get_logger().info("3D pen trail cleared.")
        self.on_publish()

    def on_color(self, msg: String) -> None:
        name = msg.data.strip().lower()
        if name in COLORS:
            self.active_color = COLORS[name]
            # Start a fresh stroke so previous strokes keep their original color
            self.current_stroke = None
            self.get_logger().info(f"Pen trail color changed to: {name}")
        else:
            self.get_logger().warn(f"Unknown color '{name}'. Valid: {', '.join(COLORS)}")

    def on_pen_down(self, msg: Bool) -> None:
        if self.pen_signal and not msg.data:
            self.current_stroke = None  # 펜이 들리면 획을 끊는다
        self.pen_signal = bool(msg.data)

    def on_drawing_status(self, msg: Bool) -> None:
        # 미션이 시작되면 신호를 켜고, 끝나면 예전 방식(판 높이 감지)으로 돌아간다.
        self.pen_signal = None  # /pen_down 신호가 오기 전에는 예전 방식으로 그린다
        self.current_stroke = None

    def on_always_draw(self, msg: Bool) -> None:
        # 3D 도형은 판 높이 위에서도 궁적을 남겨야 한다.
        self.always_draw = bool(msg.data)
        self.current_stroke = None
        self.get_logger().info(f"always_draw = {self.always_draw}")

    def on_set_draw_z(self, msg: Float64) -> None:
        self.drawing_z = float(msg.data)
        self.get_logger().info(f"Updated drawing_z to {self.drawing_z:.3f}m")

    def on_set_width(self, msg: Float64) -> None:
        self.line_width = max(0.0005, min(0.02, float(msg.data)))
        self.current_stroke = None
        self.get_logger().info(f"Updated pen width to {self.line_width * 1000:.1f}mm")

    def _lookup_tip(self) -> tuple[float, float, float] | None:
        for frame in (self.tip_frame, self.fallback_tip_frame):
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame, frame, rclpy.time.Time(), timeout=Duration(seconds=0.02)
                )
                if frame != self.active_tip_frame:
                    self.active_tip_frame = frame
                    self.get_logger().info(f"Tracking TF frame: {self.base_frame} -> {frame}")
                t = tf.transform.translation
                return (float(t.x), float(t.y), float(t.z))
            except TransformException:
                continue
        return None

    def _check_bounds(self, x: float, y: float, z: float) -> bool:
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
        )

    def on_sample(self) -> None:
        pos = self._lookup_tip()
        if pos is None:
            return
        x, y, z = pos
        self.last_tip_pos = pos

        in_bounds = self._check_bounds(x, y, z)
        self.out_of_bounds_now = not in_bounds
        self.safety_pub.publish(Bool(data=self.out_of_bounds_now))

        if self.out_of_bounds_now:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if now_s - self.last_warn_time > 2.0:
                self.last_warn_time = now_s
                self.get_logger().warn(
                    f"[SAFETY] Pen tip outside workspace box: x={x:.3f}, y={y:.3f}, z={z:.3f}"
                )

        dz = 0.0 if self.prev_sample_z is None else (z - self.prev_sample_z)
        self.prev_sample_z = z
        near_plane = z <= self.drawing_z + self.z_tolerance
        vertically_steady = abs(dz) <= 0.00055

        if self.pen_signal is not None:
            drawing = self.pen_signal
        elif self.always_draw:
            drawing = True
        elif near_plane and vertically_steady:
            self.settled_frames += 1
            drawing = self.settled_frames >= 2
        else:
            if self.current_stroke is not None and dz > 0.00055 and len(self.current_stroke["points"]) > 2:
                # Trim last pre-liftoff transition sample to eliminate exit tail
                self.current_stroke["points"].pop()
            self.settled_frames = 0
            drawing = False

        self.is_drawing_now = drawing

        if not drawing:
            self.current_stroke = None
            return

        draw_z = z if (self.always_draw or self.pen_signal is not None) else (self.drawing_z + 0.0005)
        pt = Point(x=x, y=y, z=draw_z)
        if self.current_stroke is None:
            self.current_stroke = {
                "points": [pt],
                "color": self.active_color,
                "width": self.line_width,
                "id": self.next_stroke_id,
            }
            self.next_stroke_id += 1
            self.strokes.append(self.current_stroke)
            return

        last: Point = self.current_stroke["points"][-1]
        dist = math.sqrt((x - last.x) ** 2 + (y - last.y) ** 2 + (draw_z - last.z) ** 2)
        if dist >= self.jump_split_dist:
            # Start a new stroke on large jumps
            self.current_stroke = {
                "points": [pt],
                "color": self.active_color,
                "width": self.line_width,
                "id": self.next_stroke_id,
            }
            self.next_stroke_id += 1
            self.strokes.append(self.current_stroke)
        elif dist >= self.min_point_dist:
            self.current_stroke["points"].append(pt)

    def _make_plane_marker(self, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = stamp
        m.ns = "canvas"
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = 0.5 * (self.x_min + self.x_max)
        m.pose.position.y = 0.5 * (self.y_min + self.y_max)
        m.pose.position.z = self.drawing_z - 0.001
        m.pose.orientation.w = 1.0
        m.scale.x = self.x_max - self.x_min
        m.scale.y = self.y_max - self.y_min
        m.scale.z = 0.002
        m.color = rgba((0.95, 0.96, 0.98), 0.25)
        return m

    def _make_bbox_marker(self, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = stamp
        m.ns = "safety_box"
        m.id = 0
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.0015
        m.color = rgba((1.0, 0.25, 0.20), 0.9) if self.out_of_bounds_now else rgba((0.20, 0.85, 0.45), 0.65)

        x0, x1 = self.x_min, self.x_max
        y0, y1 = self.y_min, self.y_max
        z0, z1 = self.z_min, self.z_max
        corners = [
            Point(x=x0, y=y0, z=z0), Point(x=x1, y=y0, z=z0),
            Point(x=x1, y=y1, z=z0), Point(x=x0, y=y1, z=z0),
            Point(x=x0, y=y0, z=z1), Point(x=x1, y=y0, z=z1),
            Point(x=x1, y=y1, z=z1), Point(x=x0, y=y1, z=z1),
        ]
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        for a, b in edges:
            m.points.append(corners[a])
            m.points.append(corners[b])
        return m

    def _make_tip_marker(self, stamp) -> Marker | None:
        if self.last_tip_pos is None:
            return None
        x, y, z = self.last_tip_pos
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = stamp
        m.ns = "pen_tip"
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.w = 1.0
        m.scale.x = 0.008
        m.scale.y = 0.008
        m.scale.z = 0.008
        if self.out_of_bounds_now:
            m.color = rgba((1.0, 0.4, 0.0), 0.95)
        elif self.is_drawing_now:
            m.color = rgba(self.active_color, 1.0)
        else:
            m.color = rgba((0.5, 0.9, 0.5), 0.7)
        return m

    def on_publish(self) -> None:
        stamp = self.get_clock().now().to_msg()

        if self.need_delete_all:
            # Publish explicit DELETEALL alone first, then individual DELETEs for RViz2 reliability
            clear_arr = MarkerArray()
            del_all = Marker()
            del_all.header.frame_id = self.base_frame
            del_all.header.stamp = stamp
            del_all.ns = ""
            del_all.id = 0
            del_all.action = Marker.DELETEALL
            clear_arr.markers.append(del_all)
            self.marker_pub.publish(clear_arr)

            if self.pending_delete_ids:
                del_ids_arr = MarkerArray()
                for sid in self.pending_delete_ids:
                    dm = Marker()
                    dm.header.frame_id = self.base_frame
                    dm.header.stamp = stamp
                    dm.ns = "strokes"
                    dm.id = sid
                    dm.action = Marker.DELETE
                    del_ids_arr.markers.append(dm)
                self.marker_pub.publish(del_ids_arr)
                self.pending_delete_ids.clear()
            self.need_delete_all = False

        arr = MarkerArray()
        arr.markers.append(self._make_plane_marker(stamp))
        arr.markers.append(self._make_bbox_marker(stamp))

        tip_m = self._make_tip_marker(stamp)
        if tip_m is not None:
            arr.markers.append(tip_m)

        for stroke in self.strokes:
            if len(stroke["points"]) < 2:
                continue
            m = Marker()
            m.header.frame_id = self.base_frame
            m.header.stamp = stamp
            m.ns = "strokes"
            m.id = int(stroke["id"])
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = float(stroke.get("width", self.line_width))
            m.color = rgba(stroke["color"], 1.0)
            m.points = stroke["points"]
            arr.markers.append(m)

        self.marker_pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = PenTrailNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
