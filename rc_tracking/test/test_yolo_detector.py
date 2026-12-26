import time

import cv2
import numpy as np
import pytest
import rclpy
from std_msgs.msg import Header
from vision_msgs.msg import Detection2DArray

from rc_tracking.yolo_detector import YoloDetector, detections_msg, is_wrapped


class Boxes:
    def __init__(self, rows):
        self.xyxy = [r[0] for r in rows]
        self.conf = [r[1] for r in rows]
        self.cls = [r[2] for r in rows]


def test_message_keeps_original_pixels_and_header():
    header = Header(frame_id='cam')
    header.stamp.sec = 12
    msg = detections_msg(header, Boxes([((100, 200, 300, 260), 0.9, 0.0)]), {0: 'car'})
    assert msg.header.stamp.sec == 12 and msg.header.frame_id == 'cam'
    d = msg.detections[0]
    assert (d.bbox.center.position.x, d.bbox.center.position.y) == (200, 230)
    assert (d.bbox.size_x, d.bbox.size_y) == (200, 60)
    assert d.results[0].hypothesis.class_id == 'car'
    assert d.results[0].hypothesis.score == pytest.approx(0.9)
    assert d.header == msg.header


class Model:
    """Stands in for the 87 MB weights; the live run checks the real ones."""

    names = {0: 'car', 1: 'dummy'}

    def predict(self, frame, **kwargs):
        self.kwargs = kwargs

        class Result:
            boxes = Boxes([])

            def cpu(self):
                return self

            def plot(self):
                return frame
        return [Result()]


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def image(tmp_path, size=(720, 1280, 3)):
    path = str(tmp_path / 'frame.png')
    cv2.imwrite(path, np.zeros(size, np.uint8))
    return path


def params(**kw):
    return [rclpy.parameter.Parameter(k, value=v) for k, v in kw.items()]


def test_no_detection_publishes_empty_array_with_capture_time(ros, tmp_path):
    model = Model()
    node = YoloDetector(model=model, parameter_overrides=params(source=image(tmp_path)))
    got = []
    node.create_subscription(Detection2DArray, '/rc/external_detections', got.append, 10)
    before = time.time()
    end = before + 5
    while not node.count_subscribers('/rc/external_detections') and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert node.process_frame()
    while not got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert len(got) == 1 and list(got[0].detections) == []
    stamp = got[0].header.stamp.sec + got[0].header.stamp.nanosec * 1e-9
    assert before <= stamp <= time.time()
    assert got[0].header.frame_id == 'external_camera'
    assert model.kwargs['imgsz'] == 640
    assert not node.process_frame()
    node.destroy_node()


def test_wrong_resolution_is_refused(ros, tmp_path):
    with pytest.raises(RuntimeError, match='해상도'):
        YoloDetector(model=Model(), parameter_overrides=params(
            source=image(tmp_path, (360, 640, 3))))


def test_missing_camera_is_refused(ros):
    with pytest.raises(RuntimeError, match='열 수 없'):
        YoloDetector(model=Model(), parameter_overrides=params(source='/dev/no-such-camera'))


@pytest.mark.parametrize('key, quits', [(-1, False), (ord('q'), True)])
def test_window_shows_the_frame_and_q_quits(ros, tmp_path, monkeypatch, key, quits):
    shown = []
    monkeypatch.setattr(cv2, 'imshow', lambda name, frame: shown.append(frame.shape))
    monkeypatch.setattr(cv2, 'waitKey', lambda delay: key)
    monkeypatch.setattr(cv2, 'destroyAllWindows', lambda: None)
    node = YoloDetector(model=Model(), parameter_overrides=params(
        source=image(tmp_path), show=True))
    assert node.process_frame()
    assert shown == [(720, 1280, 3)] and node.quit is quits
    node.destroy_node()


def floor():
    """A smooth floor with a dark wall on one side, like the real view."""
    frame = np.tile(np.linspace(90, 170, 1280, dtype=np.uint8)[None, :, None], (720, 1, 3))
    frame[:, 1150:] = 60
    return frame


def test_wrapped_frame_is_recognised():
    assert not is_wrapped(floor())
    assert is_wrapped(np.roll(floor(), 96, axis=1))


class Camera:
    """Fake capture whose first `bad` openings deliver wrapped frames."""

    def __init__(self, bad):
        self.bad, self.opened, self.released = bad, 0, 0

    def __call__(self, source):
        self.opened += 1
        return self

    def set(self, *args):
        return True

    def isOpened(self):
        return True

    def get(self, prop):
        return 1280 if prop == cv2.CAP_PROP_FRAME_WIDTH else 720

    def read(self):
        return True, np.roll(floor(), 96 if self.opened <= self.bad else 0, axis=1)

    def release(self):
        self.released += 1


def test_camera_is_reopened_until_the_picture_is_straight(ros, monkeypatch):
    camera = Camera(bad=2)
    monkeypatch.setattr(cv2, 'VideoCapture', camera)
    node = YoloDetector(model=Model(), parameter_overrides=params(source='/dev/fake'))
    assert camera.opened == 3 and camera.released == 2
    node.destroy_node()
    monkeypatch.setattr(cv2, 'VideoCapture', Camera(bad=99))
    with pytest.raises(RuntimeError, match='밀립니다'):
        YoloDetector(model=Model(), parameter_overrides=params(source='/dev/fake'))
