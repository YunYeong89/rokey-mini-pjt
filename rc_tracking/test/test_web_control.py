import json
import os
from pathlib import Path

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from rc_tracking import web_control
from rc_tracking.homography import load_calibration
from rc_tracking.rectangle import MARKS
from rc_tracking.web_control import WebControl, create_app

PACKAGE = Path(__file__).resolve().parent.parent


@pytest.fixture
def make(tmp_path, monkeypatch):
    monkeypatch.setattr(web_control, 'get_package_share_directory', lambda _: str(PACKAGE))
    rclpy.init()
    nodes = []

    def build(**kw):
        values = {'data_dir': str(tmp_path), 'robot': '/fake',
                  'map': str(PACKAGE / 'maps' / 'my_map.yaml'), **kw}
        node = WebControl(parameter_overrides=[
            rclpy.parameter.Parameter(k, value=v) for k, v in values.items()])
        nodes.append(node)
        node.on_image(CompressedImage(data=cv2.imencode(
            '.jpg', np.zeros((720, 1280, 3), np.uint8))[1].tobytes()))
        return node, create_app(node).test_client()
    yield build
    for n in nodes:
        n.destroy_node()
    rclpy.shutdown()


class FakePub:
    def __init__(self, count=1):
        self.sent, self.count = [], count

    def publish(self, msg):
        self.sent.append(msg)

    def get_subscription_count(self):
        return self.count


def live(node, count=1):
    node.pose_pub, node.enable_pub = FakePub(count), FakePub(count)


def ready(node, calibrated=True):
    node.on_status(String(data=json.dumps({
        'calibrated': calibrated, 'calibration_error': '' if calibrated else '보정 파일 없음',
        'xy': None, 'reason': '', 'latency': 0.02})))


def point(node, age=0.0):
    p = PointStamped()
    p.header.frame_id = 'map'
    p.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=age)).to_msg()
    p.point.x, p.point.y = 1.5, -2.0
    return p


def enable(client, on):
    return client.post('/api/tracking', json={'enable': on})


def test_dry_run_is_default_and_has_no_robot_publishers(make):
    node, client = make()
    ready(node)
    assert enable(client, True).status_code == 200
    node.on_point(point(node))
    assert enable(client, False).status_code == 200
    node.repeat_stop()
    topics = [p.topic_name for p in node.publishers]
    assert not [t for t in topics if 'target_pose' in t or 'enable' in t or 'vel' in t], topics
    assert client.get('/api/state').json['sent'] == 1


def test_sends_only_while_tracking_and_only_fresh_points(make):
    node, client = make(dry_run=False)
    live(node)
    ready(node)
    node.on_point(point(node))
    assert not node.pose_pub.sent and not node.enable_pub.sent
    assert enable(client, True).status_code == 200
    p = point(node)
    node.on_point(p)
    node.on_point(point(node, age=2.0))
    assert [m.data for m in node.enable_pub.sent] == [True]
    assert len(node.pose_pub.sent) == 1
    pose = node.pose_pub.sent[0]
    assert pose.header.frame_id == 'map' and pose.header.stamp == p.header.stamp
    assert (pose.pose.position.x, pose.pose.position.y) == (1.5, -2.0)
    enable(client, False)
    for _ in range(10):
        node.repeat_stop()
    node.on_point(point(node))
    assert [m.data for m in node.enable_pub.sent] == [True] + [False] * 5
    assert len(node.pose_pub.sent) == 1


def test_start_is_refused_until_everything_is_ready(make):
    node, client = make(dry_run=False)
    live(node, count=0)
    assert '검출 신호' in enable(client, True).json['error']
    ready(node, calibrated=False)
    assert '보정' in enable(client, True).json['error']
    ready(node)
    r = enable(client, True)
    assert r.status_code == 400 and '연결' in r.json['error']
    assert not node.enable_pub.sent and not node.tracking


def test_non_json_post_cannot_start(make):
    node, client = make()
    ready(node)
    assert client.post('/api/tracking', data='{"enable": true}',
                       content_type='text/plain').status_code == 415
    assert not node.tracking


def flat_rectangle(**sizes):
    return {'pixels': {m: [200 + 800 * a, 60 + 600 * b] for m, (a, b) in MARKS.items()},
            'corners': {'A': [0, 0], 'B': [1.6, 0], 'C': [1.6, -1.2], 'D': [0, -1.2]},
            'sizes': {'width': 1.6, 'height': 1.2, **sizes}}


def test_rectangle_is_kept_and_calibration_written(make, tmp_path):
    node, client = make()
    r = client.post('/api/calibrate', json={'anchor': 'bottom'})
    assert r.status_code == 400 and '찍지 않은' in r.json['error']
    assert client.put('/api/rectangle', json=flat_rectangle()).status_code == 200
    r = client.post('/api/calibrate', json={'anchor': 'bottom'})
    assert r.status_code == 200 and r.json['calibration']['check_max_error_m'] < 0.01
    assert r.json['calibration']['corner_max_error_m'] < 0.01
    c = load_calibration(node.calibration_path, map_name='my_map',
                         camera_id='external_camera')
    assert (c['width'], c['height']) == (1280, 720)
    assert make()[0].rectangle == node.rectangle
    assert not [f for f in os.listdir(tmp_path) if f.endswith('.tmp')]


def test_failed_calibration_keeps_the_previous_file(make):
    node, client = make()
    client.put('/api/rectangle', json=flat_rectangle())
    client.post('/api/calibrate', json={'anchor': 'bottom'})
    before = Path(node.calibration_path).read_bytes()
    client.put('/api/rectangle', json=flat_rectangle(ac=2.5))
    r = client.post('/api/calibrate', json={'anchor': 'bottom'})
    assert r.status_code == 400 and '직사각형' in r.json['error']
    assert Path(node.calibration_path).read_bytes() == before


@pytest.mark.parametrize('bad', [
    {}, [], {'pixels': {}, 'corners': {'A': ['x', 1]}, 'sizes': {}},
    {'pixels': {'A': 5}, 'corners': {}, 'sizes': {}},
    {'pixels': {}, 'corners': {}, 'sizes': {'width': 'wide'}}])
def test_bad_rectangle_is_refused(make, bad):
    node, client = make()
    r = client.put('/api/rectangle', json=bad)
    assert r.status_code == 400 and r.json['error']
    assert node.rectangle == {'pixels': {}, 'corners': {}, 'sizes': {}}


def test_robot_button_needs_a_standing_robot(make):
    _, client = make()
    r = client.get('/api/robot')
    assert r.status_code == 400 and '받지 못' in r.json['error']


def test_robot_pose_is_reported_only_when_fresh(make):
    node, client = make()
    assert client.get('/api/state').json['robot'] is None
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
    tf.transform.translation.x, tf.transform.rotation.w = 3.0, 1.0
    now = node.get_clock().now()
    tf.header.stamp = (now - rclpy.duration.Duration(seconds=5)).to_msg()
    node.tf_buffer.set_transform(tf, 'test')
    assert node.robot_pose() is None
    tf.header.stamp = now.to_msg()
    node.tf_buffer.set_transform(tf, 'test')
    assert node.robot_pose() == pytest.approx([3.0, 0.0, 0.0])


def test_pages_render(make):
    _, client = make()
    for path in ('/', '/guide', '/calibrate', '/map.png', '/snapshot.jpg'):
        assert client.get(path).status_code == 200
