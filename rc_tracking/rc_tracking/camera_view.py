"""Camera window: detections, floor calibration by click, and the switch that sends positions."""

import math
import signal
import subprocess
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from PIL import Image, ImageDraw, ImageFont
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions

from rc_tracking.control import Control, RequestError
from rc_tracking.homography import MIN_CHECK, MIN_FIT, CalibrationError

WINDOW = 'RC car tracking'
PANEL = 132
WHITE, GREY, GREEN, RED, YELLOW = ((255, 255, 255), (170, 176, 184), (90, 220, 130),
                                   (255, 110, 100), (255, 214, 70))


def korean_font(size):
    path = subprocess.run(['fc-match', '-f', '%{file}', 'sans:lang=ko'],
                          capture_output=True, text=True, check=True).stdout
    return ImageFont.truetype(path, size)


class CameraView(Control):
    def __init__(self, **kwargs):
        super().__init__('camera_view', send_enable=False, **kwargs)
        self.anchor = self.declare_parameter('anchor', 'bottom').value
        robot = self.get_parameter('robot').value.rstrip('/')
        self.create_subscription(PointStamped, f'{robot}/clicked_point', self.on_clicked_point, 5)
        self.font, self.small = korean_font(21), korean_font(17)
        self.calibrating = self.quit = False
        self.pixel = self.position = None
        self.split = 'fit'
        self.message, self.message_color = '', WHITE
        self.result = self.calibration()

    def say(self, text, color=WHITE):
        self.message, self.message_color = text, color

    def on_clicked_point(self, msg):
        """RViz Publish Point: a map position without having to move the robot."""
        if self.calibrating and msg.header.frame_id.lstrip('/') == 'map':
            self.position = (msg.point.x, msg.point.y)
            self.say('RViz에서 찍은 지도 위치를 받았습니다')

    def on_mouse(self, event, u, v, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or not self.calibrating or self.jpeg is None:
            return
        width, height = self.image_size()
        if 0 <= u < width and 0 <= v < height:
            self.pixel = (u, v)
            self.say('테이프 픽셀을 골랐습니다')

    def on_key(self, key):
        key = key & 0xFF
        if ord('A') <= key <= ord('Z'):  # Caps Lock
            key += 32
        try:
            if key in (ord('q'), 27):
                self.quit = True
            elif key == ord('c'):
                self.calibrating = not self.calibrating
                self.pixel = self.position = None
                self.say('')
                if self.calibrating and self.tracking:
                    self.stop()
                    self.say('보정을 시작해서 좌표 전송을 껐습니다', YELLOW)
            elif self.calibrating:
                self.on_calibration_key(key)
            elif key == ord('s'):
                if self.tracking:
                    self.stop()
                    self.say('좌표 전송을 껐습니다')
                else:
                    self.start()
                    self.say('좌표 전송을 켰습니다' + (' (연습: 로봇에 보내지 않음)' if self.dry_run else ''),
                             GREEN)
        except (RequestError, CalibrationError) as e:
            self.say(str(e), RED)

    def on_calibration_key(self, key):
        if key == ord('r'):
            self.position = self.still_robot_position()
            self.say('로봇 위치를 기록했습니다')
        elif key == ord('t'):
            self.split = 'check' if self.split == 'fit' else 'fit'
        elif key in (13, 10):
            if self.pixel is None or self.position is None:
                raise RequestError('테이프 클릭과 지도 위치가 모두 필요합니다')
            self.add_point({'u': self.pixel[0], 'v': self.pixel[1],
                            'x': self.position[0], 'y': self.position[1], 'split': self.split})
            self.pixel = self.position = None
            self.say(f'{self.points[-1][0]} 저장', GREEN)
        elif key == ord('u') and self.points:
            name = self.points[-1][0]
            self.delete_point(name)
            self.say(f'{name} 삭제')
        elif key == ord('k'):
            self.run_calibration(self.anchor)
            self.result = self.calibration()
            self.say(f'보정 저장: 검증 최대 오차 {self.result["check_max_error_m"]:.3f} m', GREEN)

    def lines(self, state):
        """Text rows under the picture: (text, colour)."""
        if self.calibrating:
            fit = sum(p[5] == 'fit' for p in self.points)
            pixel = f'{self.pixel[0]}, {self.pixel[1]}' if self.pixel else '테이프를 클릭'
            place = (f'x {self.position[0]:.2f}, y {self.position[1]:.2f} m' if self.position
                     else 'R 또는 RViz Publish Point')
            kind = '보정점' if self.split == 'fit' else '검증점'
            return [
                (f'[바닥 보정] 보정점 {fit}/{MIN_FIT}  검증점 {len(self.points) - fit}/{MIN_CHECK}'
                 f'   다음 점: {kind}   픽셀: {pixel}   지도: {place}', YELLOW),
                (self.message, self.message_color),
                ('클릭 테이프   R 로봇 위치   Enter 저장   T 보정/검증 전환   U 마지막 점 삭제'
                 '   K 계산   C 나가기', GREY)]
        status = state['status']
        if not state['detector']:
            car = ('외부캠 검출 신호 없음', RED)
        elif not status['calibrated']:
            car = (f'좌표 없음: {status["calibration_error"]}', RED)
        elif status['xy']:
            car = (f'RC카 지도 좌표  x {status["xy"][0]:.2f} m, y {status["xy"][1]:.2f} m', WHITE)
        else:
            car = (f'좌표 없음: {status["reason"]}', YELLOW)
        mode = '연습 모드' if self.dry_run else (
            '로봇 연결됨' if state['receiver'] else '로봇 연결 안 됨')
        sending = f'전송 켜짐 {self.sent}회' if self.tracking else '전송 꺼짐'
        return [(f'{car[0]}     |  {sending}  |  {mode}', car[1]),
                (self.message, self.message_color),
                ('S 좌표 전송 켜기/끄기   C 바닥 보정   Q 종료', GREY)]

    def render(self):
        """The window contents, or None before the first camera frame."""
        if self.jpeg is None:
            return None
        frame = cv2.imdecode(np.frombuffer(self.jpeg, np.uint8), cv2.IMREAD_COLOR)
        state = self.state()
        height, width = frame.shape[:2]
        if self.calibrating:
            for name, u, v, _, _, split in self.points:
                self.cross(frame, u, v, (255, 208, 0) if split == 'fit' else (0, 212, 255), name)
            if self.pixel:
                self.cross(frame, *self.pixel, (60, 60, 255), '')
        elif state['detector'] and state['status']['xy']:
            u, v = map(round, state['status']['pixel'])
            x, y = state['status']['xy']
            cv2.circle(frame, (u, v), 6, (60, 60, 255), -1)
            text = f'({x:.2f}, {y:.2f}) m'
            at = (min(max(u - 80, 4), width - 180), min(v + 28, height - 8))
            cv2.putText(frame, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 5)
            cv2.putText(frame, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        panel = Image.new('RGB', (width, PANEL), (24, 28, 34))
        draw = ImageDraw.Draw(panel)
        for i, (text, color) in enumerate(self.lines(state)):
            draw.text((18, 12 + 38 * i), text, font=self.small if i == 2 else self.font, fill=color)
        if not state['camera']:
            cv2.putText(frame, 'NO CAMERA', (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 255), 4)
        return np.vstack([frame, np.asarray(panel)[:, :, ::-1]])

    @staticmethod
    def cross(frame, u, v, color, name):
        cv2.drawMarker(frame, (round(u), round(v)), color, cv2.MARKER_CROSS, 24, 2)
        cv2.putText(frame, name, (min(round(u) + 10, frame.shape[1] - 45), max(round(v) - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupt)
    node = CameraView()
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
        cv2.setMouseCallback(WINDOW, node.on_mouse)
        drawn = -math.inf
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.01)
            if time.monotonic() - drawn < 0.04:
                continue
            drawn = time.monotonic()
            picture = node.render()
            if picture is not None:
                cv2.imshow(WINDOW, picture)
            key = cv2.waitKey(1)
            if key != -1:
                node.on_key(key)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl+C must not interrupt sending the stop.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        cv2.destroyAllWindows()
        node.shutdown()
        rclpy.try_shutdown()
