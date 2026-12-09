#!/usr/bin/env python3
"""Read a Gazebo ROS 2 point cloud and forward sampled points to the web UI."""

import argparse
import base64
import json
import math
import queue
import struct
import threading
import time
from urllib.request import Request, urlopen

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from px4_msgs.msg import VehicleLocalPosition  # <-- MODIFIED


class CloudPreview(Node):
    def __init__(self, args):
        super().__init__("route_cloud_preview")
        self.args = args
        self.last_publish = 0.0
        self.vehicle_position = None  # <-- MODIFIED
        self.vehicle_position_time = 0.0  # <-- MODIFIED
        self.telemetry_queue = queue.Queue(maxsize=1)
        self.create_subscription(  # <-- MODIFIED
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self._position_cb,
            QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )
        self.create_subscription(
            PointCloud2,
            args.cloud_topic,
            self._cloud_cb,
            QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )
        threading.Thread(target=self._telemetry_worker, daemon=True).start()
        self.get_logger().info(f"Previewing {args.cloud_topic}")

    def _position_cb(self, msg):  # <-- MODIFIED
        if msg.xy_valid and math.isfinite(msg.x) and math.isfinite(msg.y):
            self.vehicle_position = {
                "x": float(msg.y) + self.args.origin_x,
                "y": float(msg.x) + self.args.origin_y,
            }
            self.vehicle_position_time = time.monotonic()

    def _cloud_cb(self, msg):
        now = time.monotonic()
        if now - self.last_publish < 0.1:
            return
        self.last_publish = now
        forward_name = self.args.forward_axis
        lateral_name = {"x": "y", "y": "x", "z": "x"}[forward_name]
        vertical_name = "z" if forward_name != "z" else "y"
        axes = ("x", "y", "z")
        forward_index = axes.index(forward_name)
        lateral_index = axes.index(lateral_name)
        vertical_index = axes.index(vertical_name)
        step = max(1, self.args.sample_step)
        organized = msg.height > 1 and msg.width > 1
        uvs = [
            v * msg.width + u
            for v in range(0, msg.height, step)
            for u in range(0, msg.width, step)
        ] if organized else []

        try:
            points = []
            depth_image = self._encode_depth_image(msg)
            cloud_points = point_cloud2.read_points(
                msg, field_names=axes, skip_nans=True, uvs=uvs
            ) if organized else point_cloud2.read_points(
                msg, field_names=axes, skip_nans=True
            )
            for index, point in enumerate(cloud_points):
                if not organized and index % step:
                    continue
                xyz = tuple(float(value) for value in point)
                if not all(math.isfinite(value) for value in xyz):  # <-- MODIFIED
                    continue
                points.append([
                    xyz[forward_index] * self.args.forward_sign,
                    xyz[lateral_index],
                    abs(xyz[vertical_index]),
                ])
                if len(points) >= self.args.max_points:
                    break
            payload = {
                "cloud_live": True,
                "cloud_age": 0.0,
                "points": points,
                "forward_axis": forward_name,
                "forward_sign": self.args.forward_sign,
                "stop_distance": self.args.stop_distance,
                "depth_image": depth_image,
            }
            if self.vehicle_position is not None:  # <-- MODIFIED
                payload["vehicle_position"] = self.vehicle_position
                payload["vehicle_position_age"] = time.monotonic() - self.vehicle_position_time
            try:
                self.telemetry_queue.put_nowait(payload)
            except queue.Full:
                try:
                    self.telemetry_queue.get_nowait()
                    self.telemetry_queue.put_nowait(payload)
                except queue.Empty:
                    pass
        except Exception as error:
            self.get_logger().error(f"Could not decode point cloud: {error}")

    # <-- MODIFIED: encode every pixel of an organized PointCloud2 frame.
    def _encode_depth_image(self, msg):
        if msg.height <= 1 or msg.width <= 1:
            return None
        field = next((item for item in msg.fields
                      if item.name == self.args.forward_axis), None)
        if field is None or field.datatype != 7:
            raise ValueError(f"PointCloud2 field {self.args.forward_axis} must be FLOAT32")
        if msg.point_step <= 0 or msg.row_step < msg.width * msg.point_step:
            raise ValueError("PointCloud2 has invalid organized row layout")

        endian = ">" if msg.is_bigendian else "<"
        unpack_depth = struct.Struct(f"{endian}f").unpack_from
        normalized = bytearray(msg.width * msg.height)
        minimum = self.args.depth_min
        maximum = self.args.depth_max
        depth_range = maximum - minimum
        if minimum < 0 or depth_range <= 0:
            raise ValueError("Depth range must satisfy 0 <= depth-min < depth-max")
        valid_pixels = 0

        for row in range(msg.height):
            row_offset = row * msg.row_step
            image_row = row * msg.width
            for column in range(msg.width):
                offset = row_offset + column * msg.point_step + field.offset
                depth = unpack_depth(msg.data, offset)[0] * self.args.forward_sign
                if not math.isfinite(depth):
                    continue
                depth = min(maximum, max(minimum, depth))
                value = 1 + round((depth - minimum) / depth_range * 254)
                normalized[image_row + column] = min(255, max(1, value))
                valid_pixels += 1

        return {
            "width": msg.width,
            "height": msg.height,
            "encoding": "mono8-normalized",
            "data": base64.b64encode(normalized).decode("ascii"),
            "min_depth": minimum,
            "max_depth": maximum,
            "valid_pixels": valid_pixels,
        }

    def _telemetry_worker(self):
        while rclpy.ok():
            payload = self.telemetry_queue.get()
            try:
                request = Request(
                    self.args.telemetry_url,
                data=json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8"),  # <-- MODIFIED
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(request, timeout=0.5):
                    pass
            except Exception as error:
                self.get_logger().warning(f"Web telemetry unavailable: {error}")


def main():
    parser = argparse.ArgumentParser(description="Read-only ROS 2 point-cloud preview")
    parser.add_argument("--cloud-topic", default="/depth_camera/points")
    parser.add_argument("--forward-axis", choices=("x", "y", "z"), default="x")
    parser.add_argument("--forward-sign", type=float, choices=(-1.0, 1.0), default=1.0)
    parser.add_argument("--sample-step", type=int, default=8)
    parser.add_argument("--max-points", type=int, default=500)
    parser.add_argument("--stop-distance", type=float, default=2.0)
    parser.add_argument("--depth-min", type=float, default=0.2)
    parser.add_argument("--depth-max", type=float, default=10.0)
    parser.add_argument("--origin-x", type=float, default=0.0)  # <-- MODIFIED
    parser.add_argument("--origin-y", type=float, default=0.0)  # <-- MODIFIED
    parser.add_argument("--telemetry-url", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = CloudPreview(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
