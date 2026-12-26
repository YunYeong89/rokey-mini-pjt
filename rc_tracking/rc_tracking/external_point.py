"""Turn external-camera detections into the car's map position. Sends nothing to the robot."""

import json
import math
import os

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from rc_tracking.control import robot_pose
from rc_tracking.homography import CalibrationError, contact_pixel, load_calibration, to_map
from rc_tracking.target_filter import TargetFilter


def locate(msg, calibration, target_class, min_score=0.0, robot=None, robot_radius=0.0):
    """Return (map xy or None, floor contact pixel or None, reason) for the car in one frame.

    The detector sometimes calls the TurtleBot a car, so weak boxes and boxes standing where
    the robot is are skipped: the robot must never be sent to its own position.
    """
    cars = sorted((d for d in msg.detections
                   if d.results and d.results[0].hypothesis.class_id == target_class),
                  key=lambda d: -d.results[0].hypothesis.score)
    if not cars:
        return None, None, '차량 미검출'
    if calibration is None:
        return None, None, '보정 없음'
    reason = ''
    for car in cars:
        score = car.results[0].hypothesis.score
        if score < min_score:
            return None, None, reason or f'신뢰도 부족 {score:.2f}'
        c, w, h = car.bbox.center.position, car.bbox.size_x, car.bbox.size_y
        pixel = contact_pixel((c.x - w / 2, c.y - h / 2, c.x + w / 2, c.y + h / 2),
                              calibration['width'], calibration['height'], calibration['anchor'])
        if pixel is None:
            return None, None, '차량이 화면 끝에 걸림'
        xy = to_map(calibration, *pixel)
        if xy is None:
            return None, pixel, '보정 영역 밖'
        if robot and math.dist(xy, robot[:2]) < robot_radius:
            reason = '터틀봇을 차로 본 검출 제외'
            continue
        return xy, pixel, ''
    return None, None, reason


class ExternalPoint(Node):
    def __init__(self, **kwargs):
        super().__init__('external_point', **kwargs)
        self.path = self.declare_parameter('calibration_file', '').value
        self.map_name = self.declare_parameter('map_name', 'my_map').value
        self.camera_id = self.declare_parameter('camera_id', 'external_camera').value
        self.size = (self.declare_parameter('width', 1280).value,
                     self.declare_parameter('height', 720).value)
        self.target_class = self.declare_parameter('target_class', 'car').value
        # Real cars scored 0.66 or more on 56 test pictures, the TurtleBot 0.56.
        self.min_score = self.declare_parameter('min_score', 0.65).value
        self.robot_radius = self.declare_parameter('robot_radius', 0.35).value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Starting values, not measurements: tune them to the real car and camera rate.
        self.filter = TargetFilter(
            max_age=self.declare_parameter('max_age', 0.5).value,
            max_speed=self.declare_parameter('max_speed', 2.0).value,
            noise=self.declare_parameter('noise', 0.2).value,
            reset_after=self.declare_parameter('reset_after', 1.0).value)

        self.calibration, self.calibration_error, self.mtime = None, '', None
        self.reload()
        self.create_timer(1.0, self.reload)

        self.point_pub = self.create_publisher(PointStamped, '/rc/external_point', 1)
        self.marker_pub = self.create_publisher(Marker, '/rc/external_marker', 1)
        self.status_pub = self.create_publisher(String, '/rc/external_status', 1)
        self.create_subscription(Detection2DArray, '/rc/external_detections', self.on_detections, 1)

    def reload(self):
        """Pick up a calibration saved, replaced or removed while running."""
        try:
            mtime = os.stat(self.path).st_mtime_ns
        except OSError:
            mtime = None
        if mtime == self.mtime and (mtime or self.calibration_error):
            return
        self.mtime, self.calibration = mtime, None
        self.filter.reset()
        try:
            if mtime is None:
                raise CalibrationError('보정 파일 없음')
            c = load_calibration(self.path, map_name=self.map_name, camera_id=self.camera_id)
            if (c['width'], c['height']) != self.size:
                raise CalibrationError(f'보정 해상도 {c["width"]}x{c["height"]} 불일치')
            self.calibration, self.calibration_error = c, ''
            self.get_logger().info(f'보정 적용: 검증 최대 오차 {c["check_max_error_m"]:.3f} m')
        except (CalibrationError, KeyError) as e:
            self.calibration_error = str(e)
            self.get_logger().warn(f'좌표를 발행하지 않습니다: {e}')

    def on_detections(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        found, pixel, reason = locate(
            msg, self.calibration, self.target_class, self.min_score,
            robot_pose(self, self.tf_buffer), self.robot_radius)
        xy = None
        if found:
            if not self.filter.add(stamp, found, now):
                reason = '오래된 영상 또는 위치 급변'
            else:
                xy = self.filter.get(now)
                reason = '' if xy else '연속 검출 확인 중'
        if xy:
            self.publish_point(msg.header.stamp, xy)
        self.status_pub.publish(String(data=json.dumps({
            'calibrated': self.calibration is not None,
            'calibration_error': self.calibration_error,
            'xy': xy, 'pixel': pixel, 'reason': reason, 'latency': round(now - stamp, 3),
        }, ensure_ascii=False)))

    def publish_point(self, stamp, xy):
        point = PointStamped()
        point.header.stamp, point.header.frame_id = stamp, 'map'
        point.point.x, point.point.y = xy
        self.point_pub.publish(point)
        marker = Marker(header=point.header, ns='rc_car', type=Marker.SPHERE, action=Marker.ADD)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = *xy, 0.1
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.2
        marker.color.r, marker.color.a = 1.0, 1.0
        marker.lifetime = Duration(seconds=0.5).to_msg()
        self.marker_pub.publish(marker)


def main():
    rclpy.init()
    node = ExternalPoint()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
