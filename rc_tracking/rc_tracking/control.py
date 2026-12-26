"""Calibration points, robot pose, and target_pose for the robot team. No user interface.

With dry_run (the default) no publisher to the robot exists at all.
"""

import json
import math
import os
import threading
import time
from collections import deque

import cv2
import numpy as np
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from rc_tracking.homography import (CalibrationError, calibrate, load_calibration,
                                    read_points_csv, save_calibration, write_points_csv)

MAX_POINT_AGE = 0.5
STATUS_TIMEOUT = 2.0
ROBOT_TIMEOUT = 2.0
STILL_TIME, STILL_DISTANCE = 1.0, 0.02


class RequestError(ValueError):
    pass


def robot_pose(node, tf_buffer):
    """Latest robot pose on the map, or None when missing or stale."""
    try:
        tf = tf_buffer.lookup_transform('map', 'base_link', Time())
    except TransformException:
        return None
    age = (node.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
    if abs(age) > ROBOT_TIMEOUT:
        return None
    t, q = tf.transform.translation, tf.transform.rotation
    return [t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))]


class Control(Node):
    """`send_enable` also sends tracking_enable; off, the robot team starts and stops itself."""

    def __init__(self, name, send_enable, **kwargs):
        super().__init__(name, **kwargs)
        self.dry_run = self.declare_parameter('dry_run', True).value
        send_enable = self.declare_parameter('send_enable', send_enable).value
        robot = self.declare_parameter('robot', '/robot1').value.rstrip('/')
        self.data_dir = self.declare_parameter('data_dir', 'calibration').value
        self.camera_id = self.declare_parameter('camera_id', 'external_camera').value
        self.map_name = self.declare_parameter('map_name', 'my_map').value

        os.makedirs(self.data_dir, exist_ok=True)
        self.points_path = os.path.join(self.data_dir, 'points.csv')
        self.calibration_path = os.path.join(self.data_dir, 'calibration.yaml')
        self.points = read_points_csv(self.points_path) if os.path.exists(self.points_path) else []

        self.lock = threading.RLock()
        self.new_frame = threading.Condition()
        self.jpeg, self.jpeg_at = None, -math.inf
        self.status, self.status_at = {}, -math.inf
        self.tracking, self.sent, self.stop_repeats = False, 0, 0

        self.pose_pub = self.enable_pub = None
        if not self.dry_run:
            self.pose_pub = self.create_publisher(PoseStamped, f'{robot}/target_pose', 1)
            if send_enable:
                self.enable_pub = self.create_publisher(Bool, f'{robot}/tracking_enable', 10)
        self.robot_history = deque()
        self.create_timer(0.1, self.watch_robot)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            CompressedImage, '/rc/external_annotated/compressed', self.on_image, 1)
        self.create_subscription(String, '/rc/external_status', self.on_status, 1)
        self.create_subscription(PointStamped, '/rc/external_point', self.on_point, 1)
        self.create_timer(0.2, self.repeat_stop)

    def on_image(self, msg):
        with self.new_frame:
            self.jpeg, self.jpeg_at = bytes(msg.data), time.monotonic()
            self.new_frame.notify_all()

    def on_status(self, msg):
        self.status, self.status_at = json.loads(msg.data), time.monotonic()

    def on_point(self, msg):
        """Forward one fresh position; nothing is ever re-sent when the car is not seen."""
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        with self.lock:
            if not self.tracking or age > MAX_POINT_AGE:
                return
            if self.pose_pub:
                pose = PoseStamped(header=msg.header)
                pose.pose.position.x, pose.pose.position.y = msg.point.x, msg.point.y
                pose.pose.orientation.w = 1.0
                self.pose_pub.publish(pose)
            self.sent += 1

    def repeat_stop(self):
        with self.lock:
            if self.stop_repeats:
                self.stop_repeats -= 1
                self.enable_pub.publish(Bool(data=False))

    def robot_pose(self):
        return robot_pose(self, self.tf_buffer)

    def watch_robot(self):
        pose, now = self.robot_pose(), time.monotonic()
        if pose is None:
            self.robot_history.clear()
            return
        self.robot_history.append((now, pose[:2]))
        while now - self.robot_history[0][0] > STILL_TIME + 0.5:
            self.robot_history.popleft()

    def still_robot_position(self):
        """Robot map position, only after it has stood still long enough to be measured."""
        pose, history = self.robot_pose(), list(self.robot_history)
        if pose is None or not history:
            raise RequestError('로봇 위치를 받지 못했습니다')
        if (history[-1][0] - history[0][0] < STILL_TIME
                or any(math.dist(p, pose[:2]) > STILL_DISTANCE for _, p in history)):
            raise RequestError('로봇이 1초 이상 멈춘 뒤 다시 누르세요')
        return pose[0], pose[1]

    def state(self):
        now = time.monotonic()
        alive = now - self.status_at < STATUS_TIMEOUT
        return {
            'dry_run': self.dry_run, 'tracking': self.tracking, 'sent': self.sent,
            'receiver': bool(self.pose_pub and self.pose_pub.get_subscription_count() and (
                self.enable_pub is None or self.enable_pub.get_subscription_count())),
            'camera': now - self.jpeg_at < STATUS_TIMEOUT,
            'detector': alive, 'status': self.status if alive else {},
            'robot': self.robot_pose(),
        }

    def start(self):
        state = self.state()
        if not state['detector']:
            raise RequestError('외부캠 검출 신호가 없습니다')
        if not state['status']['calibrated']:
            raise RequestError(f'보정이 필요합니다: {state["status"]["calibration_error"]}')
        if not self.dry_run and not state['receiver']:
            raise RequestError('로봇 쪽 노드가 연결되어 있지 않습니다')
        with self.lock:
            if self.tracking:
                return
            self.tracking, self.sent, self.stop_repeats = True, 0, 0
            # Sent once: a restarted robot node must not start moving by itself.
            if self.enable_pub:
                self.enable_pub.publish(Bool(data=True))

    def stop(self):
        with self.lock:
            self.tracking = False
            if self.enable_pub:
                self.enable_pub.publish(Bool(data=False))
                self.stop_repeats = 4

    def image_size(self):
        if self.jpeg is None:
            raise RequestError('외부캠 영상이 없습니다')
        height, width = cv2.imdecode(np.frombuffer(self.jpeg, np.uint8), cv2.IMREAD_COLOR).shape[:2]
        return width, height

    def add_point(self, data):
        try:
            u, v, x, y = (float(data[k]) for k in ('u', 'v', 'x', 'y'))
            split = data['split']
        except (KeyError, TypeError, ValueError) as e:
            raise RequestError('픽셀과 지도 x, y를 모두 숫자로 입력하세요') from e
        if not all(map(math.isfinite, (u, v, x, y))) or split not in ('fit', 'check'):
            raise RequestError('값이 잘못되었습니다')
        width, height = self.image_size()
        if not (0 <= u < width and 0 <= v < height):
            raise RequestError('영상 밖의 픽셀입니다')
        with self.lock:
            used = {p[0] for p in self.points}
            name = next(n for n in (f'P{i}' for i in range(1, len(used) + 2)) if n not in used)
            points = [*self.points, (name, u, v, x, y, split)]
            write_points_csv(self.points_path, points)
            self.points = points

    def delete_point(self, name):
        with self.lock:
            points = [p for p in self.points if p[0] != name]
            write_points_csv(self.points_path, points)
            self.points = points

    def run_calibration(self, anchor):
        if anchor not in ('bottom', 'center'):
            raise RequestError('기준 위치가 잘못되었습니다')
        width, height = self.image_size()
        with self.lock:
            result = calibrate(self.points, map_name=self.map_name, camera_id=self.camera_id,
                               width=width, height=height, anchor=anchor)
            save_calibration(self.calibration_path, result)

    def calibration(self):
        try:
            c = load_calibration(self.calibration_path, map_name=self.map_name,
                                 camera_id=self.camera_id)
        except CalibrationError:
            return None
        return {k: c[k] for k in ('check_max_error_m', 'check_mean_error_m', 'corner_max_error_m',
                                  'anchor') if k in c}

    def shutdown(self):
        if self.tracking:
            self.stop()
            time.sleep(0.3)  # let the stop leave before the publisher is gone
        self.destroy_node()
