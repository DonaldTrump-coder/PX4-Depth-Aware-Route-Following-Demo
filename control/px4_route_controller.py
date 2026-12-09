#!/usr/bin/env python3
"""SITL-only PX4 Offboard route follower with rolling depth-cloud avoidance."""

import argparse
import json
import math
import queue
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,  # <-- MODIFIED
    VehicleLocalPosition,
    VehicleAttitude,  # <-- MODIFIED
    VehicleStatus,
)


class RouteController(Node):
    def __init__(self, args):
        super().__init__("px4_route_controller")
        self.args = args
        self.route_file = Path(args.route).expanduser()
        self.points = self._load_route()
        self.position = None
        self.position_time = 0.0
        self.attitude = None  # <-- MODIFIED
        self.attitude_time = 0.0  # <-- MODIFIED
        self.vehicle_status = None
        self.status_time = 0.0
        self.land_detected = None  # <-- MODIFIED
        self.land_detected_time = 0.0  # <-- MODIFIED
        self.landed = False  # <-- MODIFIED
        self.cloud_time = 0.0
        self.obstacle = False
        self.obstacle_points = []
        self.cloud_valid = False
        self.local_plan_blocked = False
        self.last_plan_direction = None
        self.bypassing_obstacle = False  # <-- MODIFIED
        self.retreat_target = None  # <-- MODIFIED
        self.pending_rightward = None  # <-- MODIFIED
        self.pending_retreat_yaw = None
        self.pending_normal_yaw = None  # <-- MODIFIED
        self.rightward_target = None  # <-- MODIFIED
        self.bypass_phase = None
        self.bypass_align_position = None
        self.route_segment_progress = 0.0
        self.route_lengths = self._route_lengths()
        self.last_plan_time = 0.0
        self.last_block_log = 0.0
        self.started = False
        self.finished = False
        self.hold = None
        self.phase = "waiting"
        self.index = 0
        self.target = None
        self.target_yaw = None  # <-- MODIFIED
        self.local_goal = None
        self.start_stream_time = None
        self.arm_request_time = None
        self.command_rejection = None
        self.block_reason = ""
        self.landing_reason = ""
        self.preview_points = []
        self.last_preview_publish = 0.0
        self.telemetry_queue = queue.Queue(maxsize=1)
        self.last_tick = time.monotonic()
        self.qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
                                 self._position_cb, self.qos)
        self.create_subscription(  # <-- MODIFIED
            VehicleAttitude, "/fmu/out/vehicle_attitude",
            self._attitude_cb, self.qos
        )
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v5",
                                 self._status_cb, self.qos)
        self.create_subscription(  # <-- MODIFIED
            VehicleLandDetected, "/fmu/out/vehicle_land_detected",
            self._land_detected_cb, self.qos
        )
        self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack_v2",
                                 self._command_ack_cb, self.qos)
        self.create_subscription(PointCloud2, args.cloud_topic, self._cloud_cb, self.cloud_qos)
        self.mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", self.qos
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self.qos
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command_v1", self.qos  # <-- MODIFIED
        )
        self.timer = self.create_timer(0.05, self._tick)
        if args.telemetry_url:
            threading.Thread(target=self._telemetry_worker, daemon=True).start()
        self.get_logger().info(
            f"Loaded {len(self.points)} route points. arm={args.arm}; waiting for valid PX4 position and depth cloud."
        )

    def _load_route(self):
        data = json.loads(self.route_file.read_text(encoding="utf-8"))
        if data.get("frame") != "gazebo_world" or data.get("coordinate_system") != "ENU":
            raise ValueError("route must use gazebo_world ENU coordinates")
        points = data.get("route", [])
        if len(points) < 2:
            raise ValueError("route must contain at least start and goal")
        return [(float(p["x"]), float(p["y"])) for p in points]

    def _position_cb(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.position = msg
            self.position_time = time.monotonic()

    def _attitude_cb(self, msg):  # <-- MODIFIED
        self.attitude = msg
        self.attitude_time = time.monotonic()

    # <-- MODIFIED
    def _status_cb(self, msg):
        self.vehicle_status = msg
        self.status_time = time.monotonic()

    def _land_detected_cb(self, msg):  # <-- MODIFIED
        self.land_detected = msg
        self.land_detected_time = time.monotonic()  # <-- MODIFIED

    def _command_ack_cb(self, msg):
        if (msg.command in (VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM)
                and msg.result not in (
                    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
                )):
            self.command_rejection = (msg.command, msg.result)

    def _cloud_cb(self, msg):
        self.cloud_time = time.monotonic()
        try:
            preview = []
            obstacle_points = []
            step = max(1, self.args.sample_step)  # <-- MODIFIED
            organized = msg.height > 1 and msg.width > 1
            uvs = [
                v * msg.width + u
                for v in range(0, msg.height, step)
                for u in range(msg.width)  # <-- MODIFIED
            ] if organized else []
            cloud_points = point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True, uvs=uvs
            )
            max_range = self.args.lookahead_distance  # <-- MODIFIED
            for index, p in enumerate(cloud_points):
                if not organized and index % step:
                    continue
                xyz = tuple(float(value) for value in p)
                forward, right, down = self._sensor_to_body(xyz)
                if len(preview) < 500:
                    preview.append([forward, right, abs(down)])
                if forward < self.args.min_distance or forward > max_range:
                    continue
                if (self.position is None or self.attitude is None
                        or time.monotonic() - self.attitude_time > self.args.attitude_timeout):
                    continue
                north, east, ned_down = self._body_to_ned(forward, right, down)
                obstacle_position = (
                    float(self.position.x) + north,
                    float(self.position.y) + east,
                    float(self.position.z) + ned_down,
                )
                target_down = float(self.position.z)
                if abs(obstacle_position[2] - target_down) <= (
                        self.args.half_height + self.args.vehicle_radius
                        + self.args.safety_margin
                ):
                    obstacle_points.append(obstacle_position[:2])
            self.obstacle_points = obstacle_points
            self.obstacle = bool(obstacle_points)
            self.preview_points = preview
            self.cloud_valid = True
        except Exception as error:
            self.get_logger().error(f"Could not decode depth cloud: {error}")
            self.cloud_valid = False
            self.obstacle = False
            self.obstacle_points = []
            self.preview_points = []

    def _sensor_to_body(self, point):  # <-- MODIFIED
        x, y, z = point
        if self.args.forward_axis == "x":
            return x * self.args.forward_sign, -y, -z
        if self.args.forward_axis == "y":
            return y * self.args.forward_sign, -x, -z
        return z * self.args.forward_sign, x, y

    def _body_to_ned(self, forward, right, down):  # <-- MODIFIED
        vector = [
            forward + self.args.camera_offset_forward,
            right + self.args.camera_offset_right,
            down + self.args.camera_offset_down,
        ]
        q = [float(value) for value in self.attitude.q]
        norm = math.sqrt(sum(value * value for value in q))
        if norm < 1e-6:
            raise ValueError("PX4 attitude quaternion is invalid")
        w, x, y, z = (value / norm for value in q)
        qv = (x, y, z)
        cross1 = (
            qv[1] * vector[2] - qv[2] * vector[1],
            qv[2] * vector[0] - qv[0] * vector[2],
            qv[0] * vector[1] - qv[1] * vector[0],
        )
        cross2 = (
            qv[1] * cross1[2] - qv[2] * cross1[1],
            qv[2] * cross1[0] - qv[0] * cross1[2],
            qv[0] * cross1[1] - qv[1] * cross1[0],
        )
        return tuple(
            vector[i] + 2.0 * (w * cross1[i] + cross2[i])
            for i in range(3)
        )

    def _route_lengths(self):
        route = [self._world_to_ned(x, y, self.args.altitude)[:2]
                 for x, y in self.points]
        lengths = [0.0]
        for start, end in zip(route, route[1:]):
            lengths.append(lengths[-1] + math.dist(start, end))
        return lengths

    def _route_point_at(self, progress):
        route = [self._world_to_ned(x, y, self.args.altitude)[:2]
                 for x, y in self.points]
        progress = min(max(progress, 0.0), self.route_lengths[-1])
        for index, (start, end) in enumerate(zip(route, route[1:])):
            length = self.route_lengths[index + 1] - self.route_lengths[index]
            if progress <= self.route_lengths[index + 1] or index == len(route) - 2:
                if length < 1e-6:
                    return end, (0.0, 1.0), index
                ratio = (progress - self.route_lengths[index]) / length
                tangent = ((end[0] - start[0]) / length,
                           (end[1] - start[1]) / length)
                return (
                    (start[0] + ratio * (end[0] - start[0]),
                     start[1] + ratio * (end[1] - start[1])),
                    tangent,
                    index,
                )
        return route[-1], (0.0, 1.0), len(route) - 2

    def _update_route_progress(self, current):
        best_distance = float("inf")
        best_progress = self.route_segment_progress
        best_index = self.index
        route = [self._world_to_ned(x, y, self.args.altitude)[:2]
                 for x, y in self.points]
        for index, (start, end) in enumerate(zip(route, route[1:])):
            length = self.route_lengths[index + 1] - self.route_lengths[index]
            if (length < 1e-6
                    or self.route_lengths[index + 1] < self.route_segment_progress - 0.5):
                continue
            dx, dy = end[0] - start[0], end[1] - start[1]
            ratio = min(1.0, max(0.0, (
                (current[0] - start[0]) * dx + (current[1] - start[1]) * dy
            ) / (length * length)))
            projected = (start[0] + ratio * dx, start[1] + ratio * dy)
            distance = math.dist(current, projected)
            progress = self.route_lengths[index] + ratio * length
            if progress >= self.route_segment_progress - 0.5 and distance < best_distance:
                best_distance = distance
                best_progress = progress
                best_index = index
        self.route_segment_progress = max(self.route_segment_progress, best_progress)
        self.index = best_index

    @staticmethod
    def _point_segment_distance(point, start, end):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_sq = dx * dx + dy * dy
        if length_sq < 1e-9:
            return math.dist(point, start)
        ratio = min(1.0, max(0.0, (
            (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
        ) / length_sq))
        nearest = (start[0] + ratio * dx, start[1] + ratio * dy)
        return math.dist(point, nearest)

    def _segment_clearance(self, start, end):
        return min(
            (self._point_segment_distance(point, start, end)
             for point in self.obstacle_points),
            default=float("inf"),
        )

    def _polyline_clearance(self, points):
        return min(
            (self._segment_clearance(start, end)
             for start, end in zip(points, points[1:])),
            default=float("inf"),
        )

    def _local_goal_blocked(self, current, goal):
        return self._segment_clearance(current, goal) < (
            self.args.vehicle_radius + self.args.safety_margin
        )

    def _rightward_obstacle_tangent(self):  # <-- MODIFIED
        points = self.obstacle_points
        if len(points) < 3:
            return None, None, f"only {len(points)} obstacle points; need at least 3 to fit a plane"
        nearest = min(points, key=lambda point: math.dist(
            point, (float(self.position.x), float(self.position.y))
        ))
        points = [point for point in points if math.dist(point, nearest) <= 1.5]
        if len(points) < 3:
            return None, None, (
                f"only {len(points)} obstacle points within 1.50 m of the nearest point; "
                "need at least 3 to fit a plane"
            )
        center_x = sum(point[0] for point in points) / len(points)
        center_y = sum(point[1] for point in points) / len(points)
        xx = sum((point[0] - center_x) ** 2 for point in points) / len(points)
        yy = sum((point[1] - center_y) ** 2 for point in points) / len(points)
        xy = sum((point[0] - center_x) * (point[1] - center_y)
                 for point in points) / len(points)
        if xx + yy < 1e-6:
            return None, None, (
                f"{len(points)} nearby obstacle points are degenerate "
                f"(plane-fit spread={xx + yy:.6f} m^2)"
            )
        tangent_angle = 0.5 * math.atan2(2.0 * xy, xx - yy)
        plane_normal = (-math.sin(tangent_angle), math.cos(tangent_angle))
        tangent = (-plane_normal[1], plane_normal[0])
        current = (float(self.position.x), float(self.position.y))
        outward = (current[0] - center_x, current[1] - center_y)
        if plane_normal[0] * outward[0] + plane_normal[1] * outward[1] < 0.0:
            plane_normal = (-plane_normal[0], -plane_normal[1])
            tangent = (-tangent[0], -tangent[1])
        body_origin = self._body_to_ned(0.0, 0.0, 0.0)
        body_right = self._body_to_ned(0.0, 1.0, 0.0)
        right = (body_right[0] - body_origin[0],
                 body_right[1] - body_origin[1])
        if tangent[0] * right[0] + tangent[1] * right[1] < 0.0:
            tangent = (-tangent[0], -tangent[1])
        return tangent, plane_normal, None  # <-- MODIFIED

    def _plan_local_goal(self, now):
        current = (float(self.position.x), float(self.position.y))
        self._update_route_progress(current)
        if self.retreat_target is not None:
            if math.dist(current, self.retreat_target) < self.args.acceptance_radius:
                self.retreat_target = None
                self.bypass_phase = "align"
                self.bypass_align_position = (
                    float(self.position.x),
                    float(self.position.y),
                    float(self.position.z),
                )
                self.rightward_target = (
                    current[0] + self.pending_rightward[0] * self.args.lateral_step,
                    current[1] + self.pending_rightward[1] * self.args.lateral_step,
                )
                self.target_yaw = self.pending_normal_yaw
                self.get_logger().info(
                    "Retreat complete; holding position and aligning to the obstacle-plane normal."
                )
                self.local_plan_blocked = False
                self.last_plan_direction = "align"
                self.last_plan_time = now
                return list(self.bypass_align_position)
            else:
                self.local_plan_blocked = False
                self.last_plan_direction = "back"
                self.last_plan_time = now
                return [
                    self.retreat_target[0],
                    self.retreat_target[1],
                    self.args.takeoff_down - self.args.altitude,
                ]
        if self.bypass_phase == "align":
            self.local_plan_blocked = False
            self.last_plan_direction = "align"
            self.last_plan_time = now
            return list(self.bypass_align_position)
        if self.rightward_target is not None:
            if math.dist(current, self.rightward_target) < self.args.acceptance_radius:
                self.rightward_target = None
                self.pending_rightward = None
                self.bypass_phase = None
                self.bypass_align_position = None
                self.get_logger().info(
                    "Preset rightward bypass step complete; checking the latest depth cloud."
                )
            else:
                self.local_plan_blocked = False
                self.last_plan_direction = "right"
                self.last_plan_time = now
                return [
                    self.rightward_target[0],
                    self.rightward_target[1],
                    self.args.takeoff_down - self.args.altitude,
                ]

        endpoint = self._world_to_ned(*self.points[-1], self.args.altitude)
        clearance_limit = self.args.vehicle_radius + self.args.safety_margin
        forward_clearance = self._segment_clearance(current, endpoint[:2])
        if forward_clearance >= clearance_limit:
            self.bypassing_obstacle = False
            self.local_plan_blocked = False
            self.last_plan_direction = "center"
            self.target_yaw = self._yaw_toward(endpoint)
            self.last_plan_time = now
            return [endpoint[0], endpoint[1],
                    self.args.takeoff_down - self.args.altitude]

        self.bypassing_obstacle = True
        rightward, plane_normal, tangent_error = self._rightward_obstacle_tangent()  # <-- MODIFIED
        if rightward is None:
            self.local_plan_blocked = True
            if now - self.last_block_log > 2.0:
                self.get_logger().warning(
                    f"Local planner blocked: {tangent_error}; cannot preset a rightward step."
                )
                self.last_block_log = now
            self.last_plan_direction = None
            return [current[0], current[1], float(self.position.z)]

        route_tangent = self._route_point_at(self.route_segment_progress)[1]
        retreat_target = (
            current[0] - route_tangent[0],
            current[1] - route_tangent[1],
        )
        self.last_plan_time = now
        self.retreat_target = retreat_target
        self.pending_rightward = rightward
        self.pending_retreat_yaw = self._current_yaw()
        self.pending_normal_yaw = math.atan2(plane_normal[1], plane_normal[0])  # <-- MODIFIED
        self.target_yaw = self.pending_retreat_yaw
        self.bypass_phase = "retreat"
        self.bypass_align_position = None
        self.local_plan_blocked = False
        self.last_plan_direction = "back"
        self.get_logger().warning(
            "Obstacle on global route; retreating 1.00 m without front-cloud "
            "clearance gating, then completing "
            f"the preset {self.args.lateral_step:.2f} m rightward step."
        )
        return [
            retreat_target[0],
            retreat_target[1],
            self.args.takeoff_down - self.args.altitude,
        ]

    # <-- MODIFIED
    def _telemetry_worker(self):
        while rclpy.ok():
            payload = self.telemetry_queue.get()
            try:
                request = Request(
                    self.args.telemetry_url,
                    data=json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(request, timeout=0.5):
                    pass
            except Exception:
                pass

    def _queue_telemetry(self, now):
        if not self.args.telemetry_url or now - self.last_preview_publish < 0.1:
            return
        self.last_preview_publish = now
        detail = {
            "waiting": "等待 PX4 位置和深度点云",
            "prestream": "正在预发送位置 setpoint",
            "arm_pending": "等待 PX4 确认 Offboard 和解锁",
            "takeoff": "正在爬升",
            "route": f"正在飞往航点 {min(self.index + 1, len(self.points))}/{len(self.points)}",
            "complete": "航线完成，保持悬停",
            "landing": f"正在自动降落：{self.landing_reason}",
            "blocked": self.block_reason or "起飞被阻止",
        }.get(self.phase, self.phase)
        if self.phase == "route" and self.local_plan_blocked:
            detail = "局部路线被阻挡，正在悬停并等待重新规划"
        elif self.phase == "route" and self.last_plan_direction not in (None, "center"):
            direction = {
                "right": "右",
                "left": "左",
                "back": "后",
            }.get(self.last_plan_direction, "")
            detail = f"局部避障中：向{direction}移动"
        cloud_age = now - self.cloud_time if self.cloud_time else None
        payload = {
            "phase": self.phase,
            "detail": detail,
            "flight_status": "flying" if self.started else (
                "blocked" if self.phase == "blocked" else "waiting"
            ),
            "cloud_age": cloud_age,
            "cloud_live": cloud_age is not None and cloud_age <= self.args.cloud_timeout,
            "obstacle": self.obstacle,
            "points": self.preview_points,
            "forward_axis": self.args.forward_axis,
            "forward_sign": self.args.forward_sign,
            "stop_distance": self.args.stop_distance,
        }
        try:
            self.telemetry_queue.put_nowait(payload)
        except queue.Full:
            try:
                self.telemetry_queue.get_nowait()
                self.telemetry_queue.put_nowait(payload)
            except (queue.Empty, queue.Full):
                pass

    def _stamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def _yaw_toward(self, target):
        north = float(target[0]) - float(self.position.x)
        east = float(target[1]) - float(self.position.y)
        if math.hypot(north, east) < 1e-6:
            return self._current_yaw()
        return math.atan2(east, north)

    def _current_yaw(self):
        w, x, y, z = (float(value) for value in self.attitude.q)
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if norm < 1e-6:
            return 0.0
        w, x, y, z = (value / norm for value in (w, x, y, z))
        return math.atan2(2.0 * (w * z + x * y),
                          1.0 - 2.0 * (y * y + z * z))

    def _aligned_to_target_yaw(self):
        if self.target_yaw is None:
            return True
        error = math.atan2(
            math.sin(self.target_yaw - self._current_yaw()),
            math.cos(self.target_yaw - self._current_yaw()),
        )
        return abs(error) <= self.args.yaw_tolerance

    def _send_setpoint(self, position):
        mode = OffboardControlMode()
        mode.timestamp = self._stamp()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode_pub = self.mode_pub
        mode_pub.publish(mode)
        sp = TrajectorySetpoint()
        sp.timestamp = mode.timestamp
        sp.position = [float(v) for v in position]
        sp.velocity = [math.nan, math.nan, math.nan]
        sp.acceleration = [math.nan, math.nan, math.nan]
        sp.jerk = [math.nan, math.nan, math.nan]
        sp.yaw = (float("nan") if self.target_yaw is None
                  else float(self.target_yaw))  # <-- MODIFIED
        sp.yawspeed = float("nan")
        self.setpoint_pub.publish(sp)

    def _command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self._stamp()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def _world_to_ned(self, x, y, altitude):
        north = y - self.args.origin_y
        east = x - self.args.origin_x
        down = self.args.takeoff_down - altitude
        return [north, east, down]

    def _tick(self):
        now = time.monotonic()
        self._queue_telemetry(now)
        dt = min(max(now - self.last_tick, 0.0), 0.1)
        self.last_tick = now
        if self.phase == "landing":
            if (self.land_detected is not None
                    and now - self.land_detected_time <= 1.0
                    and self.land_detected.landed
                    and self.vehicle_status is not None
                    and now - self.status_time <= 1.0
                    and self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_DISARMED):  # <-- MODIFIED
                self.landed = True
                self.phase = "landed"
                self.get_logger().info("Landing confirmed and vehicle disarmed; returning to route planning.")
            return
        if self.position is None or now - self.position_time > 1.0:
            if self.started and self.position is not None:
                self._begin_landing("PX4 local position stale")
            return
        if self.phase == "blocked":
            if self.target is not None:
                self._send_setpoint(self.hold or self.target)
            return
        if self.command_rejection is not None and self.phase == "arm_pending":
            command, result = self.command_rejection
            self.block_reason = f"PX4 拒绝命令 {command}，结果码 {result}"
            self.phase = "blocked"
            self.get_logger().error(
                f"START BLOCKED: {self.block_reason}; "
                "route will not advance."
            )
            self._send_setpoint(self.target)
            return
        if self.hold is not None:
            self._send_setpoint(self.hold)
            return
        if self.phase == "route":
            if self.cloud_time == 0.0 or now - self.cloud_time > self.args.cloud_timeout:
                self._begin_landing("depth cloud timed out")
                return
            if not self.cloud_valid:
                self._begin_landing("depth cloud decode failed")
                return
            if self.attitude is None or now - self.attitude_time > self.args.attitude_timeout:
                self._begin_landing("PX4 attitude stale")
                return
        if not self.args.arm:
            return
        if self.started:
            if self.vehicle_status is None or now - self.status_time > 1.0:
                self._begin_landing("PX4 vehicle status stale")
                return
            if (self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD
                    or self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED):
                self._begin_landing("PX4 left Offboard or disarmed")
                return
        if self.phase == "waiting":
            self.target = [float(self.position.x), float(self.position.y), float(self.position.z)]
            self.start_stream_time = now
            self.phase = "prestream"
            self.get_logger().warning("ARM ENABLED: streaming initial position setpoints.")
        if self.phase == "prestream":
            self._send_setpoint(self.target)
            if now - self.start_stream_time >= 1.0:
                self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.arm_request_time = now
                self.phase = "arm_pending"
                self.get_logger().info(
                    "Offboard and arm requested; waiting for PX4 status confirmation."
                )
            return
        # <-- MODIFIED
        if self.phase == "arm_pending":
            self._send_setpoint(self.target)
            if self.vehicle_status is not None and now - self.status_time <= 1.0:
                if (self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                        and self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED):
                    self.started = True
                    self.phase = "takeoff"
                    self.get_logger().info(
                        "PX4 confirmed Offboard and armed; climbing to the configured altitude."
                    )
                    return
            if now - self.arm_request_time > self.args.arm_timeout:
                self.block_reason = (
                    "等待 PX4 确认 Offboard 和解锁超时；检查 PX4 预检、"
                    "GCS 连接及 Offboard 话题"
                )
                self.phase = "blocked"
                self.get_logger().error(
                    f"START BLOCKED: {self.block_reason}; "
                    "route will not advance. Check PX4 preflight/GCS requirements."
                )
            return
        if self.phase == "takeoff":
            takeoff_target = [self.target[0], self.target[1],
                              self.args.takeoff_down - self.args.altitude]
            self._advance_target(takeoff_target, dt)
            self._send_setpoint(self.target)
            if (self._distance_xyz(self.target, takeoff_target) < self.args.acceptance_radius
                    and self._distance(self.position, takeoff_target) < self.args.acceptance_radius):  # <-- MODIFIED
                self.phase = "route"
                self.get_logger().info("Cruise altitude reached; flying to route start.")
            return
        if self.phase == "route" and self.index < len(self.points):
            if now - self.last_plan_time >= self.args.plan_period:
                current_xy = (float(self.position.x), float(self.position.y))
                goal_reached = (
                    self.local_goal is not None
                    and math.dist(current_xy, self.local_goal[:2])
                    < self.args.acceptance_radius
                )
                path_blocked = (
                    self.last_plan_direction in (None, "center")
                    and self._local_goal_blocked(
                        current_xy,
                        self._world_to_ned(
                            *self.points[-1], self.args.altitude
                        )[:2],
                    )
                )
                if self.local_goal is None or goal_reached or path_blocked:
                    self.local_goal = self._plan_local_goal(now)
                    if self.local_plan_blocked:
                        self.local_goal = None
            if self.local_plan_blocked:
                self.target_yaw = self._current_yaw()
                self.target = [
                    float(self.position.x),
                    float(self.position.y),
                    float(self.position.z),
                ]
                self._send_setpoint(self.target)
                return
            if self.bypass_phase == "retreat":
                self.target_yaw = self.pending_retreat_yaw
            elif self.bypass_phase == "align":
                self.target_yaw = self.pending_normal_yaw
                if not self._aligned_to_target_yaw():
                    self._send_setpoint(list(self.bypass_align_position))
                    return
                self.bypass_phase = "right"
                self.local_goal = [
                    self.rightward_target[0],
                    self.rightward_target[1],
                    self.args.takeoff_down - self.args.altitude,
                ]
                self.get_logger().info(
                    "Obstacle-plane normal reached; beginning rightward translation "
                    "with heading held."
                )
            elif self.bypass_phase == "right":
                self.target_yaw = self.pending_normal_yaw
            elif self.local_goal is not None:
                self.target_yaw = self._yaw_toward(self.local_goal)
            if not self._aligned_to_target_yaw():
                self._send_setpoint([
                    float(self.position.x),
                    float(self.position.y),
                    float(self.position.z),
                ])
                return
            self._advance_target(self.local_goal, dt)
            self._send_setpoint(self.target)
            endpoint = self._world_to_ned(*self.points[-1], self.args.altitude)
            if self._distance(self.position, endpoint) < self.args.acceptance_radius:
                self.finished = True
                self.phase = "complete"
                self._begin_landing("route complete")
            return
        if self.phase == "complete":
            self._begin_landing("route complete")

    def _advance_target(self, desired, dt):
        delta = [desired[i] - self.target[i] for i in range(3)]
        distance = math.sqrt(sum(value * value for value in delta))
        step = min(distance, self.args.speed * dt)
        if distance > 1e-6:
            self.target = [
                self.target[i] + delta[i] * step / distance
                for i in range(3)
            ]

    @staticmethod
    def _distance(position, target):
        return math.sqrt(
            (float(position.x) - target[0]) ** 2
            + (float(position.y) - target[1]) ** 2
            + (float(position.z) - target[2]) ** 2
        )

    @staticmethod
    def _distance_xyz(a, b):
        return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))

    def _begin_landing(self, reason):
        if self.phase == "landing":
            return
        self.phase = "landing"
        self.landing_reason = reason
        self.get_logger().error(f"LAND: {reason}; requesting PX4 automatic landing.")
        self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND)


def main():
    parser = argparse.ArgumentParser(description="SITL route flight with rolling depth-cloud avoidance")
    parser.add_argument("--route", default="web/route.json")
    parser.add_argument("--arm", action="store_true",
                        help="explicitly allow Offboard mode and arming")
    parser.add_argument("--cloud-topic", default="/depth_camera/points")
    parser.add_argument("--forward-axis", choices=("x", "y", "z"), default="x",
                        help="point-cloud forward axis; default x for Gazebo camera_link")
    parser.add_argument("--forward-sign", type=float, choices=(-1.0, 1.0), default=1.0)
    parser.add_argument("--stop-distance", type=float, default=2.0)
    parser.add_argument("--min-distance", type=float, default=0.25)
    parser.add_argument("--half-width", type=float, default=0.8)
    parser.add_argument("--half-height", type=float, default=0.8)
    parser.add_argument("--vehicle-radius", type=float, default=0.35,
                        help="horizontal vehicle body radius in meters")
    parser.add_argument("--safety-margin", type=float, default=0.35,
                        help="additional obstacle clearance in meters")
    parser.add_argument("--camera-offset-forward", type=float, default=0.13233)
    parser.add_argument("--camera-offset-right", type=float, default=0.0)
    parser.add_argument("--camera-offset-down", type=float, default=-0.26078)
    parser.add_argument("--sample-step", type=int, default=4,  # <-- MODIFIED
                        help="organized cloud row stride; every column remains in use")  # <-- MODIFIED
    parser.add_argument("--lookahead-distance", type=float, default=2.0)
    parser.add_argument("--lateral-step", type=float, default=1.0)
    parser.add_argument("--plan-period", type=float, default=0.05)  # <-- MODIFIED
    parser.add_argument("--clearance-cap", type=float, default=2.0)
    parser.add_argument("--progress-weight", type=float, default=2.0)
    parser.add_argument("--clearance-weight", type=float, default=0.25)
    parser.add_argument("--offset-weight", type=float, default=0.35)
    parser.add_argument("--smoothness-weight", type=float, default=0.8)
    parser.add_argument("--right-bias", type=float, default=0.15)
    parser.add_argument("--cloud-timeout", type=float, default=1.5)  # <-- MODIFIED
    parser.add_argument("--attitude-timeout", type=float, default=2.0,
                        help="seconds before stale PX4 attitude data is ignored or triggers landing")
    parser.add_argument("--altitude", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=0.5,
                        help="maximum setpoint travel rate in m/s")
    parser.add_argument("--acceptance-radius", type=float, default=0.35)
    parser.add_argument("--yaw-tolerance", type=float, default=0.12,  # <-- MODIFIED
                        help="maximum yaw error in radians before translating")
    parser.add_argument("--arm-timeout", type=float, default=10.0,
                        help="seconds to wait for PX4 Offboard and armed confirmation")
    parser.add_argument("--telemetry-url", default="",
                        help="optional route console endpoint for live point-cloud preview")
    parser.add_argument("--origin-x", type=float, default=0.0,
                        help="Gazebo world X coordinate of PX4 local NED origin")
    parser.add_argument("--origin-y", type=float, default=0.0,
                        help="Gazebo world Y coordinate of PX4 local NED origin")
    parser.add_argument("--takeoff-down", type=float, default=0.0,
                        help="PX4 NED down coordinate at ground/takeoff")
    args = parser.parse_args()
    rclpy.init()
    node = RouteController(args)
    try:
        while rclpy.ok() and not node.landed:  # <-- MODIFIED
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warning("Interrupted; Offboard setpoints stop when the process exits.")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.landed else 1  # <-- MODIFIED


if __name__ == "__main__":
    raise SystemExit(main())  # <-- MODIFIED
