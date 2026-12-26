import json

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from rc_tracking.camera_view import PANEL, CameraView
from rc_tracking.homography import load_calibration


class FakePub:
    def __init__(self):
        self.sent, self.count = [], 1

    def publish(self, msg):
        self.sent.append(msg)

    def get_subscription_count(self):
        return self.count


@pytest.fixture
def make(tmp_path):
    rclpy.init()
    nodes = []

    def build(**kw):
        node = CameraView(parameter_overrides=[
            rclpy.parameter.Parameter(k, value=v)
            for k, v in {'data_dir': str(tmp_path), 'robot': '/fake', **kw}.items()])
        nodes.append(node)
        node.on_image(CompressedImage(data=cv2.imencode(
            '.jpg', np.zeros((720, 1280, 3), np.uint8))[1].tobytes()))
        return node
    yield build
    for n in nodes:
        n.destroy_node()
    rclpy.shutdown()


def press(node, keys):
    for k in keys:
        node.on_key(ord(k))


def click(node, u, v):
    node.on_mouse(cv2.EVENT_LBUTTONDOWN, u, v, 0, None)


def status(node, calibrated=True, xy=(1.0, 2.0)):
    node.on_status(String(data=json.dumps({
        'calibrated': calibrated, 'calibration_error': '' if calibrated else '보정 파일 없음',
        'xy': xy, 'pixel': (640, 400), 'reason': '' if xy else '차량 미검출', 'latency': 0.02})))


def car(node):
    p = PointStamped()
    p.header.frame_id, p.header.stamp = 'map', node.get_clock().now().to_msg()
    p.point.x, p.point.y = 1.0, 2.0
    node.on_point(p)


def rviz(node, x, y, frame='map'):
    p = PointStamped()
    p.header.frame_id, p.point.x, p.point.y = frame, x, y
    node.on_clicked_point(p)


def test_calibrates_entirely_from_the_window(make):
    node = make()
    press(node, 'c')
    fit = [(100, 100), (1180, 100), (1180, 650), (100, 650), (640, 360), (640, 120)]
    for u, v in fit:
        click(node, u, v)
        rviz(node, u / 100, v / 100)
        press(node, '\r')
    press(node, 'k')
    assert '이상이 필요' in node.message and node.result is None
    press(node, 't')
    for u, v in [(400, 300), (900, 500), (300, 550)]:
        rviz(node, u / 100, v / 100)
        click(node, u, v)
        press(node, '\r')
    press(node, 'k')
    assert node.result['check_max_error_m'] < 0.01
    load_calibration(node.calibration_path, map_name='my_map', camera_id='external_camera')
    press(node, 'u')
    assert len(node.points) == 8


def test_point_needs_both_halves_and_ignores_bad_input(make):
    node = make()
    click(node, 10, 10)
    assert node.pixel is None
    press(node, 'c')
    click(node, 10, 730)
    rviz(node, 1.0, 1.0, frame='odom')
    assert node.pixel is None and node.position is None
    click(node, 10, 10)
    press(node, '\r')
    assert '모두 필요' in node.message and not node.points


def test_robot_position_is_taken_only_when_standing_still(make, monkeypatch):
    node = make()
    press(node, 'cr')
    assert '받지 못' in node.message and node.position is None
    clock = [100.0]
    monkeypatch.setattr('rc_tracking.control.time.monotonic', lambda: clock[0])

    def drive(x):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.transform.translation.x, tf.transform.rotation.w = x, 1.0
        node.tf_buffer.set_transform(tf, 'test')
        node.watch_robot()
        clock[0] += 0.1
    for i in range(20):
        drive(i * 0.05)
    press(node, 'r')
    assert '멈춘' in node.message and node.position is None
    for _ in range(20):
        drive(1.0)
    press(node, 'r')
    assert node.position == pytest.approx((1.0, 0.0))


def test_sending_is_off_until_s_and_never_sends_enable(make):
    node = make(dry_run=False)
    assert node.enable_pub is None
    node.pose_pub = FakePub()
    status(node)
    car(node)
    assert not node.pose_pub.sent
    press(node, 's')
    car(node)
    assert len(node.pose_pub.sent) == 1
    press(node, 's')
    car(node)
    assert len(node.pose_pub.sent) == 1 and not node.tracking


@pytest.mark.parametrize('calibrated, receivers, why', [(False, 1, '보정'), (True, 0, '연결')])
def test_sending_refused_without_calibration_or_robot(make, calibrated, receivers, why):
    node = make(dry_run=False)
    node.pose_pub = FakePub()
    node.pose_pub.count = receivers
    status(node, calibrated)
    press(node, 's')
    assert not node.tracking and why in node.message


def test_calibrating_turns_sending_off(make):
    node = make()
    status(node)
    press(node, 's')
    assert node.tracking
    press(node, 'c')
    assert not node.tracking


def test_dry_run_creates_no_robot_publisher(make):
    node = make(send_enable=True)
    status(node)
    press(node, 's')
    car(node)
    assert node.sent == 1
    assert not [p.topic_name for p in node.publishers if p.topic_name.startswith('/fake')]


def test_window_draws_in_every_state(make):
    node = make()
    for setup in (lambda: None, lambda: status(node, False), lambda: status(node, xy=None),
                  lambda: status(node), lambda: press(node, 'c')):
        setup()
        assert node.render().shape == (720 + PANEL, 1280, 3)
    press(node, 'cq')
    assert node.quit
