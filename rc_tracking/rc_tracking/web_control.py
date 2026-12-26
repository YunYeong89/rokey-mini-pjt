"""Optional Flask web control on top of the shared Control node."""

import json
import logging
import math
import os
import signal
import threading

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from flask import Flask, Response, jsonify, render_template, request
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from werkzeug.serving import make_server

from rc_tracking.control import Control, RequestError
from rc_tracking.homography import CalibrationError, save_calibration
from rc_tracking.rectangle import CORNERS, MARKS, calibrate_rectangle


class WebControl(Control):
    def __init__(self, **kwargs):
        super().__init__('web_control', send_enable=True, **kwargs)
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 5000).value
        self.load_map(self.declare_parameter('map', '').value)
        self.rectangle_path = os.path.join(self.data_dir, 'rectangle.json')
        self.rectangle = {'pixels': {}, 'corners': {}, 'sizes': {}}
        if os.path.exists(self.rectangle_path):
            with open(self.rectangle_path, encoding='utf-8') as f:
                self.rectangle = clean_rectangle(json.load(f))

    def load_map(self, path):
        with open(path, encoding='utf-8') as f:
            info = yaml.safe_load(f)
        if info['origin'][2]:
            raise ValueError('회전된 지도 원점은 지원하지 않습니다')
        image = cv2.imread(os.path.join(os.path.dirname(path), info['image']),
                           cv2.IMREAD_GRAYSCALE)
        self.map_info = {'name': self.map_name, 'resolution': info['resolution'],
                         'origin': info['origin'][:2],
                         'width': image.shape[1], 'height': image.shape[0]}
        self.map_png = cv2.imencode('.png', image)[1].tobytes()

    def save_rectangle(self, data):
        rectangle = clean_rectangle(data)
        with self.lock:
            with open(f'{self.rectangle_path}.tmp', 'w', encoding='utf-8') as f:
                json.dump(rectangle, f, indent=1)
            os.replace(f'{self.rectangle_path}.tmp', self.rectangle_path)
            self.rectangle = rectangle

    def calibrate_rectangle(self, anchor):
        if anchor not in ('bottom', 'center'):
            raise RequestError('기준 위치가 잘못되었습니다')
        width, height = self.image_size()
        sizes = self.rectangle['sizes']
        result = calibrate_rectangle(
            self.rectangle['pixels'], self.rectangle['corners'],
            sizes.get('width'), sizes.get('height'),
            [sizes[k] for k in ('ac', 'bd') if k in sizes],
            map_name=self.map_name, camera_id=self.camera_id,
            width=width, height=height, anchor=anchor)
        save_calibration(self.calibration_path, result)

    def frames(self):
        last = None
        while True:
            with self.new_frame:
                self.new_frame.wait_for(lambda: self.jpeg is not last, timeout=5)
                last = self.jpeg
            if last:
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + last + b'\r\n'


def clean_rectangle(data):
    """Keep known, finite numbers only; empty fields are simply left out."""
    def number(value):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError
        return value
    try:
        return {
            'pixels': {m: [number(x) for x in data['pixels'][m]][:2]
                       for m in MARKS if data['pixels'].get(m)},
            'corners': {c: [number(x) for x in data['corners'][c]][:2]
                        for c in CORNERS if data['corners'].get(c)},
            'sizes': {k: number(data['sizes'][k])
                      for k in ('width', 'height', 'ac', 'bd') if data['sizes'].get(k)}}
    except (AttributeError, KeyError, TypeError, ValueError) as e:
        raise RequestError('값을 숫자로 입력하세요') from e


def create_app(node):
    app = Flask(__name__, template_folder=os.path.join(
        get_package_share_directory('rc_tracking'), 'web'))

    @app.errorhandler(RequestError)
    @app.errorhandler(CalibrationError)
    def bad_request(error):
        return jsonify(error=str(error)), 400

    def rectangle():
        return jsonify(rectangle=node.rectangle, calibration=node.calibration())

    @app.get('/')
    def monitor():
        return render_template('monitor.html', map=node.map_info)

    @app.get('/calibrate')
    def calibrate_page():
        return render_template('calibrate.html', map=node.map_info, marks=MARKS)

    @app.get('/guide')
    def guide_page():
        return render_template('guide.html')

    @app.get('/map.png')
    def map_png():
        return Response(node.map_png, mimetype='image/png')

    @app.get('/snapshot.jpg')
    def snapshot():
        if node.jpeg is None:
            raise RequestError('외부캠 영상이 없습니다')
        return Response(node.jpeg, mimetype='image/jpeg', headers={'Cache-Control': 'no-store'})

    @app.get('/video')
    def video():
        return Response(node.frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

    @app.get('/api/state')
    def state():
        return jsonify(node.state())

    # get_json() insists on a JSON content type, so other sites cannot post here.
    @app.post('/api/tracking')
    def tracking():
        if request.get_json().get('enable') is True:
            node.start()
        else:
            node.stop()
        return jsonify(node.state())

    @app.get('/api/rectangle')
    def get_rectangle():
        return rectangle()

    @app.put('/api/rectangle')
    def put_rectangle():
        node.save_rectangle(request.get_json())
        return rectangle()

    @app.get('/api/robot')
    def robot():
        return jsonify(position=node.still_robot_position())

    @app.post('/api/calibrate')
    def run_calibration():
        node.calibrate_rectangle(request.get_json().get('anchor'))
        return rectangle()

    return app


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    # Signals stay ours so that a stop can still be sent on the way out.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupt)
    logging.getLogger('werkzeug').setLevel(logging.WARNING)  # the page polls 5 times a second
    node = WebControl()
    try:
        server = make_server(node.host, node.port, create_app(node), threaded=True)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        mode = 'DRY RUN, 로봇에 보내지 않음' if node.dry_run else '로봇 전송 가능'
        node.get_logger().info(f'http://{node.host}:{node.port} ({mode})')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl+C must not interrupt sending the stop.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.shutdown()
        rclpy.try_shutdown()
