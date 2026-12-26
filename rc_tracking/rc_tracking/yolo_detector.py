"""Publish YOLO boxes from the fixed external camera, stamped at capture time."""

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

WINDOW = 'RC car detector (Q: quit)'

# This USB camera sometimes starts with every frame wrapped sideways by 96 px, and stays so
# until it is reopened. Measured edge strength there: about 44 when wrapped, 1 otherwise.
WRAP_COLUMN, WRAP_EDGE, MAX_OPENS = 96, 8.0, 5


def is_wrapped(frame):
    """True if a full-height edge sits exactly where the wrapped picture is joined."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
    edges = np.median(np.abs(np.diff(gray, axis=1)), axis=0)
    return bool(edges[WRAP_COLUMN - 1] > WRAP_EDGE * (np.median(edges) + 1))


def detections_msg(header, boxes, names):
    """Ultralytics already returns original-image pixels, so nothing is rescaled."""
    msg = Detection2DArray(header=header)
    for box, score, cls in zip(boxes.xyxy, boxes.conf, boxes.cls):
        x1, y1, x2, y2 = map(float, box)
        d = Detection2D(header=header)
        d.bbox.center.position.x, d.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
        d.bbox.size_x, d.bbox.size_y = x2 - x1, y2 - y1
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = names[int(cls)]
        result.hypothesis.score = float(score)
        d.results.append(result)
        msg.detections.append(d)
    return msg


class YoloDetector(Node):
    def __init__(self, model=None, **kwargs):
        super().__init__('external_detector', **kwargs)
        source = self.declare_parameter('source', '/dev/video2').value
        weights = self.declare_parameter('weights', '').value
        self.conf = self.declare_parameter('conf', 0.5).value
        self.frame_id = self.declare_parameter('camera_id', 'external_camera').value
        self.show = self.declare_parameter('show', False).value
        self.quit = False
        size = (self.declare_parameter('width', 1280).value,
                self.declare_parameter('height', 720).value)

        for _ in range(MAX_OPENS):
            self.capture = self.open_camera(source, size)
            if not source.startswith('/dev/') or not self.starts_wrapped():
                break
            self.get_logger().warn('영상이 옆으로 밀려 시작되어 카메라를 다시 엽니다')
            self.capture.release()
        else:
            raise RuntimeError('카메라 영상이 계속 옆으로 밀립니다. USB를 다시 꽂으세요')

        if model is None:
            from ultralytics import YOLO
            model = YOLO(weights)
        self.model = model
        self.pub = self.create_publisher(Detection2DArray, '/rc/external_detections', 5)
        self.image_pub = self.create_publisher(
            CompressedImage, '/rc/external_annotated/compressed', 1)
        self.get_logger().info(f'{source} {size[0]}x{size[1]} 검출 시작')

    @staticmethod
    def open_camera(source, size):
        # Same capture settings as rc_yolo.py, which recorded the training images.
        capture = cv2.VideoCapture(source)
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not capture.isOpened():
            raise RuntimeError(f'카메라를 열 수 없습니다: {source}')
        actual = (int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
                  int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if actual != size:
            capture.release()
            raise RuntimeError(f'카메라 해상도 {actual} != 설정 {size}')
        return capture

    def starts_wrapped(self):
        frames = [frame for ok, frame in (self.capture.read() for _ in range(5)) if ok]
        return sum(map(is_wrapped, frames)) > len(frames) / 2

    def process_frame(self):
        """Detect on one frame; return False when the camera stops."""
        if not self.capture.grab():
            return False
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)
        ok, frame = self.capture.retrieve()
        if not ok:
            return False
        result = self.model.predict(frame, imgsz=640, conf=self.conf, verbose=False)[0].cpu()
        self.pub.publish(detections_msg(header, result.boxes, self.model.names))
        wanted = self.image_pub.get_subscription_count()
        if not (self.show or wanted):
            return True
        annotated = result.plot()
        if self.show:
            cv2.imshow(WINDOW, annotated)
            self.quit = cv2.waitKey(1) & 0xFF in (ord('q'), 27)
        if wanted:
            ok, jpeg = cv2.imencode('.jpg', annotated)
            if ok:
                self.image_pub.publish(CompressedImage(
                    header=header, format='jpeg', data=jpeg.tobytes()))
        return True

    def destroy_node(self):
        self.capture.release()
        if self.show:
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = YoloDetector()
        while rclpy.ok() and not node.quit:
            if not node.process_frame():
                raise RuntimeError('카메라 영상이 끊겼습니다')
            rclpy.spin_once(node, timeout_sec=0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()
