import json
import os

import pytest
import rclpy
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from rc_tracking.external_point import ExternalPoint, locate
from rc_tracking.homography import save_calibration

# 100 px per metre, so expected map positions can be read off the pixels.
CALIBRATION = {
    'map_name': 'my_map', 'camera_id': 'external_camera', 'width': 1280, 'height': 720,
    'anchor': 'bottom', 'H': [[0.01, 0.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 1.0]],
    'polygon_px': [[100, 100], [1180, 100], [1180, 700], [100, 700]], 'check_max_error_m': 0.05,
}


def detections(*rows):
    msg = Detection2DArray()
    for x1, y1, x2, y2, score, name in rows:
        d = Detection2D()
        d.bbox.center.position.x, d.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
        d.bbox.size_x, d.bbox.size_y = float(x2 - x1), float(y2 - y1)
        r = ObjectHypothesisWithPose()
        r.hypothesis.class_id, r.hypothesis.score = name, score
        d.results.append(r)
        msg.detections.append(d)
    return msg


def test_uses_bottom_centre_of_best_car_and_ignores_dummy():
    msg = detections((200, 200, 300, 300, 0.6, 'car'), (400, 300, 600, 400, 0.8, 'car'),
                     (700, 300, 800, 400, 0.99, 'dummy'))
    xy, pixel, _ = locate(msg, CALIBRATION, 'car')
    assert xy == pytest.approx((5.0, 4.0)) and pixel == (500, 400)


@pytest.mark.parametrize('rows, calibration, reason', [
    ([], CALIBRATION, '미검출'),
    ([(400, 300, 600, 400, 0.9, 'dummy')], CALIBRATION, '미검출'),
    ([(400, 300, 600, 400, 0.9, 'car')], None, '보정 없음'),
    ([(0, 300, 200, 400, 0.9, 'car')], CALIBRATION, '화면 끝'),
    ([(20, 20, 60, 60, 0.9, 'car')], CALIBRATION, '영역 밖'),
])
def test_no_position_without_a_trustworthy_box(rows, calibration, reason):
    xy, _, why = locate(detections(*rows), calibration, 'car')
    assert xy is None and reason in why


def test_turtlebot_is_never_reported_as_the_car():
    robot = (400, 300, 600, 400, 0.9, 'car')     # stands at map (5, 4)
    car = (800, 300, 1000, 400, 0.7, 'car')
    here = {'min_score': 0.65, 'robot': [5.1, 4.1, 0.0], 'robot_radius': 0.35}
    xy, _, why = locate(detections(robot), CALIBRATION, 'car', **here)
    assert xy is None and '터틀봇' in why
    assert locate(detections(robot, car), CALIBRATION, 'car', **here)[0] == pytest.approx((9, 4))
    weak = (400, 300, 600, 400, 0.56, 'car')
    xy, _, why = locate(detections(weak), CALIBRATION, 'car', min_score=0.65)
    assert xy is None and '신뢰도' in why


@pytest.fixture
def node(tmp_path):
    rclpy.init()
    path = str(tmp_path / 'calibration.yaml')
    n = ExternalPoint(parameter_overrides=[
        rclpy.parameter.Parameter('calibration_file', value=path)])
    n.points, n.statuses = [], []
    n.point_pub.publish = n.points.append
    n.status_pub.publish = lambda m: n.statuses.append(json.loads(m.data))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def see_car(node, age=0.0, x=400):
    msg = detections((x, 300, x + 200, 400, 0.9, 'car'))
    msg.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=age)).to_msg()
    node.on_detections(msg)
    return msg.header.stamp


def test_publishes_after_three_frames_with_capture_time(node):
    save_calibration(node.path, CALIBRATION)
    node.reload()
    stamps = [see_car(node, age=0.1) for _ in range(3)]
    assert len(node.points) == 1
    p = node.points[0]
    assert p.header.frame_id == 'map' and p.header.stamp == stamps[-1]
    assert (p.point.x, p.point.y) == pytest.approx((5.0, 4.0))


def test_silent_when_uncalibrated_old_repeated_or_missing(node):
    for _ in range(5):
        see_car(node)
    assert not node.points and not node.statuses[-1]['calibrated']
    save_calibration(node.path, CALIBRATION)
    node.reload()
    for _ in range(5):
        see_car(node, age=2.0)
    assert not node.points
    for _ in range(3):
        see_car(node)
    assert len(node.points) == 1
    node.on_detections(Detection2DArray())
    assert len(node.points) == 1 and node.statuses[-1]['xy'] is None


def test_removed_or_mismatched_calibration_stops_publishing(node):
    save_calibration(node.path, CALIBRATION)
    node.reload()
    assert node.calibration
    os.remove(node.path)
    node.reload()
    assert node.calibration is None
    save_calibration(node.path, {**CALIBRATION, 'width': 640})
    node.reload()
    assert node.calibration is None and '해상도' in node.calibration_error
    save_calibration(node.path, {**CALIBRATION, 'map_name': 'other'})
    node.reload()
    assert node.calibration is None and '지도' in node.calibration_error
