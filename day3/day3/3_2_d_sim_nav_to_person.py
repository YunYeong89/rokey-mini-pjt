import rclpy
import rclpy.duration
import rclpy.signals
import rclpy.time
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, TwistStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from rclpy.qos import DurabilityPolicy, QoSProfile
from cv_bridge import CvBridge
import numpy as np
import tf2_ros
import tf2_geometry_msgs
from ultralytics import YOLO
import math
import threading
import time
import cv2
from collections import deque

from day3.approach_utils import (DEFAULT_MODEL, INITIAL_POSITION, INITIAL_YAW_DEG, STOP_DISTANCE,
                                 approach_goal, median_depth_m)


class YoloPersonNavGoal(Node):
    def __init__(self):
        super().__init__('nav_to_person')

        # move:=false 이면 좌표만 출력하고 로봇은 움직이지 않는다
        self.move = self.declare_parameter('move', False).value
        self.target_class = self.declare_parameter('target_class', 'car').value.lower()
        self.conf = self.declare_parameter('conf', 0.6).value
        self.stop_distance = self.declare_parameter('stop_distance', STOP_DISTANCE).value
        # 이보다 먼 타깃은 거리를 잘못 잰 것으로 보고 무시한다 (m)
        self.max_distance = self.declare_parameter('max_distance', 4.0).value
        model_path = self.declare_parameter('model', DEFAULT_MODEL).value
        # 타깃이 화면에서 사라지면 사라진 쪽으로 제자리 회전하며 찾는다
        self.search = self.declare_parameter('search', True).value
        self.search_speed = self.declare_parameter('search_speed', 0.25).value  # rad/s
        self.search_turns = self.declare_parameter('search_turns', 2.0).value  # 최대 바퀴 수

        # web:=true 이면 웹에서 tracking_enable 이 올 때까지 움직이지 않고 기다린다
        self.enabled = not self.declare_parameter('web', False).value

        # Internal state
        self.bridge = CvBridge()
        self.K = None
        self.frame = None            # (rgb, depth, header), 처리하면 None
        self.last_frame_time = time.time()
        self.candidate = None        # 최근 감지한 타깃의 map 좌표
        self.trusted = None          # 마지막으로 믿은 타깃 좌표
        self.trusted_time = 0.0
        self.stable_count = 0        # 같은 자리에서 연속으로 감지한 횟수
        self.goal_target = None      # 마지막 goal 을 만들 때의 타깃 좌표
        self.goal_handle = None
        self.goal_pending = False
        self.cancel_sent = False
        self.shutdown_requested = False
        self.logged_intrinsics = False

        # 추적과 탐색 상태. offset 은 화면 중심에서의 가로 위치 (-0.5 왼쪽 끝 ~ 0.5 오른쪽 끝)
        self.track_id = None
        self.history = deque()       # 최근 0.5초의 (시각, offset)
        self.offset = 0.0
        self.last_seen = 0.0
        self.side = 1                # 사라진 쪽: 1 왼쪽, -1 오른쪽 (양의 회전 = 왼쪽)
        self.at_edge = False
        self.confirmed = False       # 타깃을 확실히 본 적이 있어야 탐색한다
        self.searching = False
        self.turned = 0.0
        self.last_yaw = None

        # 웹에서 받은 차 위치
        self.web_target = None       # 아직 처리하지 않은 위치 (map 좌표)
        self.web_time = 0.0          # 위치를 받은 시각
        self.web_done = None         # 마지막으로 처리한 위치. 같은 위치가 반복되면 무시한다
        self.web_retry = 0.0         # goal 이 실패했을 때 다시 시도할 수 있는 시각
        self.goal_source = 'camera'  # 마지막 goal 을 만든 쪽: 'camera' 또는 'web'
        # 웹 시작 명령 뒤의 출발 준비 단계. None 이면 준비가 끝나 움직여도 된다
        # 'check' 도킹 확인 -> 'undocking' -> 'settling' 라이다 대기 -> 'localizing' 초기 위치 확인
        # 'failed' 이면 웹에서 false 를 보낸 뒤 다시 true 를 보낼 때까지 움직이지 않는다
        self.prep = None
        self.prep_time = 0.0
        self.pose_tries = 0
        self.docked = None           # dock_status 를 아직 못 받았으면 None
        self.undock_handle = None
        self.undock_pending = False
        self.at_dock_front = False   # 언도킹은 끝났지만 초기 위치를 아직 설정하지 않음

        self.last_strong = 0.0       # 카메라로 타깃을 확실히(conf 이상) 본 시각

        self.model = YOLO(model_path)
        self.get_logger().info(
            f"move={self.move}, target={self.target_class}, stop={self.stop_distance} m, "
            f"model={model_path}")
        if not self.enabled:
            self.get_logger().info("Waiting for tracking_enable from web.")

        # ROS 2 TF and Nav2 setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # Nav2 와 같은 경로(velocity_smoother -> collision_monitor)로 회전 명령을 보낸다.
        # 이 노드가 갑자기 죽어도 velocity_smoother 가 1초 뒤 로봇을 멈춘다.
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)

        self.undock_client = ActionClient(self, Undock, 'undock')
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        # 로봇이 마지막 값을 저장해 두므로(TRANSIENT_LOCAL) 나중에 켜도 현재 도킹 상태를 바로 받는다
        self.create_subscription(DockStatus, 'dock_status', self.dock_callback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Display
        self.display_frame = None
        self.display_thread = threading.Thread(target=self.display_loop, daemon=True)
        self.display_thread.start()

        # ROS 2 subscriptions (상대 이름이라 __ns:=/robot1 이 앞에 붙는다)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.camera_info_callback, 10)
        self.rgb_sub = Subscriber(self, CompressedImage, 'oakd/rgb/image_raw/compressed')
        self.depth_sub = Subscriber(self, Image, 'oakd/stereo/image_raw')
        self.ts = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], queue_size=10, slop=0.1)
        self.ts.registerCallback(self.synced_callback)

        # 웹에서 오는 명령: 추적 시작/정지, 차 위치 (map 좌표, m)
        self.create_subscription(Bool, 'tracking_enable', self.enable_callback, 10)
        self.create_subscription(PoseStamped, 'target_pose', self.target_pose_callback, 10)

        # Periodic detection and goal logic
        self.create_timer(0.1, self.process_frame)
        self.create_timer(0.1, self.search_step)
        self.create_timer(0.2, self.web_step)
        self.create_timer(0.2, self.prep_step)
        self.last_feedback_log_time = 0

    def camera_info_callback(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        if not self.logged_intrinsics:
            self.get_logger().info(f"Camera intrinsics received: fx={self.K[0,0]:.2f}, fy={self.K[1,1]:.2f}, "
                                   f"cx={self.K[0,2]:.2f}, cy={self.K[1,2]:.2f}")
            self.logged_intrinsics = True

    def synced_callback(self, rgb_msg, depth_msg):
        try:
            rgb = cv2.imdecode(np.frombuffer(rgb_msg.data, np.uint8), cv2.IMREAD_COLOR)
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            if rgb is None or rgb.shape[:2] != depth.shape[:2]:
                self.get_logger().error("RGB and depth sizes differ.", throttle_duration_sec=5.0)
                return
            self.frame = (rgb, depth, depth_msg.header)
            self.last_frame_time = time.time()
        except Exception as e:
            self.get_logger().error(f"Image conversion failed: {e}")

    def enable_callback(self, msg):
        """웹의 시작/정지 명령. 같은 값이 반복해서 와도 한 번만 처리한다."""
        if msg.data == self.enabled:
            return
        self.enabled = msg.data
        self.stable_count = 0
        self.confirmed = False
        self.turned = 0.0
        self.history.clear()
        self.web_done = None
        self.web_retry = 0.0
        self.trusted = None
        if self.enabled:
            self.get_logger().info("Tracking enabled by web.")
            if time.time() - self.web_time > 10.0:
                self.web_target = None
            if self.move:
                self.set_prep('check')
            return
        self.get_logger().info("Tracking disabled by web. Stopping.")
        self.web_target = None
        self.prep = None
        if self.undock_handle is not None:
            self.undock_handle.cancel_goal_async()
        if self.searching:
            self.searching = False
            self.rotate(0.0)
        if self.goal_handle is not None and not self.cancel_sent:
            self.cancel_sent = True
            self.goal_handle.cancel_goal_async()

    def dock_callback(self, msg):
        self.docked = msg.is_docked

    def set_prep(self, state):
        self.prep = state
        self.prep_time = time.time()

    def prep_step(self):
        """웹 시작 명령 뒤 출발 준비: 도킹되어 있으면 언도킹하고 초기 위치를 설정한다."""
        if self.prep in (None, 'failed'):
            return
        elapsed = time.time() - self.prep_time
        if self.prep == 'check':
            if self.undock_pending or self.undock_handle is not None:
                return  # 취소한 언도킹이 끝나기를 기다린다
            if self.docked is None:
                self.get_logger().warn("Waiting for dock_status.", throttle_duration_sec=3.0)
            elif self.docked:
                if not self.undock_client.server_is_ready():
                    self.get_logger().warn("undock action is not available.", throttle_duration_sec=3.0)
                    return
                self.get_logger().info("Docked. Undocking first.")
                self.set_prep('undocking')
                self.undock_pending = True
                self.undock_client.send_goal_async(Undock.Goal()).add_done_callback(self.undock_response)
            elif self.at_dock_front:
                self.set_prep('settling')
            else:
                self.get_logger().info("Not docked. Starting.")
                self.prep = None
        elif self.prep == 'undocking':
            if elapsed > 60.0:
                self.prep_failed("Undock timed out.")
                if self.undock_handle is not None:
                    self.undock_handle.cancel_goal_async()
        elif self.prep == 'settling':
            if elapsed > 5.0:  # 라이다가 다시 돌기 시작할 때까지 기다린다 (nav_to_pose.py 와 같은 시간)
                self.pose_tries = 1
                self.publish_initial_pose()
                self.set_prep('localizing')
        elif self.prep == 'localizing' and elapsed > 2.0:
            if self.at_initial_pose():
                self.at_dock_front = False
                self.get_logger().info("Undocked and localized. Starting.")
                self.prep = None
            elif self.pose_tries >= 5:
                self.prep_failed("Initial pose was not applied. Is localization running?")
            else:
                self.pose_tries += 1
                self.publish_initial_pose()
                self.set_prep('localizing')

    def prep_failed(self, reason):
        self.prep = 'failed'
        self.get_logger().error(f"{reason} Not moving. Send tracking_enable false, then true to retry.")

    def undock_response(self, future):
        self.undock_pending = False
        handle = future.result()
        if not handle.accepted:
            if self.prep == 'undocking':
                self.prep_failed("Undock was rejected.")
            return
        self.undock_handle = handle
        handle.get_result_async().add_done_callback(self.undock_result)
        if self.prep != 'undocking':  # 수락을 기다리는 사이에 정지 명령이 왔다
            handle.cancel_goal_async()

    def undock_result(self, future):
        self.undock_handle = None
        res = future.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED and not res.result.is_docked
        if ok:
            self.docked = False
            self.at_dock_front = True
        if self.prep != 'undocking':
            if not ok:
                self.get_logger().warn("Undock was interrupted. Check the robot pose in RViz before restarting.")
            return
        if ok:
            self.get_logger().info("Undocked. Waiting 5 s before setting the initial pose.")
            self.set_prep('settling')
        else:
            self.prep_failed(f"Undock failed (status {res.status}).")

    def publish_initial_pose(self):
        yaw = math.radians(INITIAL_YAW_DEG)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = INITIAL_POSITION
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25  # RViz 의 2D Pose Estimate 와 같은 값
        msg.pose.covariance[35] = 0.0685
        self.initial_pose_pub.publish(msg)

    def at_initial_pose(self):
        """AMCL 이 초기 위치를 받아들여 로봇 위치가 그 근처로 나오는지 확인한다."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except Exception:
            return False
        yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
        turn = math.remainder(yaw - math.radians(INITIAL_YAW_DEG), 2 * math.pi)
        return (math.dist((tf.translation.x, tf.translation.y), INITIAL_POSITION) < 0.5
                and abs(turn) < 0.5)

    def target_pose_callback(self, msg):
        """웹이 알려준 차 위치를 저장한다. 방향은 쓰지 않고 로봇이 차를 바라보게 한다."""
        x, y = msg.pose.position.x, msg.pose.position.y
        if msg.header.frame_id.lstrip('/') != 'map' or not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().warn(
                f"Ignored target_pose: frame_id='{msg.header.frame_id}', x={x}, y={y} (need frame_id 'map')",
                throttle_duration_sec=2.0)
            return
        self.web_target = (x, y)
        self.web_time = time.time()

    def web_step(self):
        """카메라로 차가 안 보일 때만 웹이 알려준 위치 앞으로 간다."""
        now = time.time()
        if self.web_target is None or not self.enabled:
            return
        if self.prep is not None:  # 언도킹하는 동안 받은 위치는 버리지 않는다
            self.web_time = now
            return
        same = self.web_done is not None and math.dist(self.web_target, self.web_done) < 0.3
        # 10초 지난 위치, 카메라가 이미 보고 있는 경우, 이미 처리한 위치는 버린다
        if now - self.web_time > 10.0 or now - self.last_strong < 1.5 or same:
            self.web_target = None
            return
        if self.goal_pending or now < self.web_retry:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"Robot position unknown: {e}", throttle_duration_sec=2.0)
            return
        target = self.web_target
        robot = (tf.transform.translation.x, tf.transform.translation.y)
        goal, dist = approach_goal(target, robot, self.stop_distance)
        if self.move and goal is not None and not self.action_client.server_is_ready():
            self.get_logger().warn("navigate_to_pose is not available. Is Nav2 active?",
                                   throttle_duration_sec=2.0)
            return
        self.get_logger().info(
            f"Web target at map ({target[0]:.2f}, {target[1]:.2f}), {dist:.2f} m away")
        self.web_target = None
        self.web_done = target
        if not self.move:
            self.get_logger().info("[move:=false] would go to the web target")
            return
        if self.searching:
            self.searching = False
            self.rotate(0.0)
        self.confirmed = False
        if goal is None:
            self.start_search()  # 이미 근처인데 안 보이므로 돌면서 찾는다
            return
        self.goal_target = target
        self.send_goal(goal, 'web')

    def start_search(self):
        if not self.search:
            return
        self.get_logger().info("Near the web target but it is not visible. Turning to search.")
        self.confirmed = False
        self.turned = 0.0
        self.last_yaw = None
        self.searching = True

    def process_frame(self):
        if self.K is None or self.frame is None:
            if time.time() - self.last_frame_time > 2.0:
                self.get_logger().warn("Waiting for camera images (undocked?)", throttle_duration_sec=5.0)
            return
        rgb, depth, header = self.frame
        self.frame = None

        # 화면 끝에서 잘린 타깃은 신뢰도가 떨어지므로 낮은 값까지 받아 방향 판단에만 쓴다
        results = self.model.track(rgb, conf=min(0.2, self.conf), persist=True, tracker='bytetrack.yaml',
                                   verbose=False)[0]
        frame = rgb.copy()
        best = None
        weak = None
        for det in results.boxes:
            label = self.model.names[int(det.cls[0])]
            conf = float(det.conf[0])
            x1, y1, x2, y2 = map(int, det.xyxy[0].tolist())
            tid = int(det.id[0]) if det.id is not None else None
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"{label} ID:{tid} {conf:.2f}", (x1, y1 - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            if conf < self.conf:
                if tid is not None and tid == self.track_id:
                    weak = (x1, x2)
            elif label.lower() == self.target_class:
                # 따라가던 번호를 우선하고, 없으면 신뢰도가 가장 높은 것을 고른다
                key = (tid is not None and tid == self.track_id, conf)
                if best is None or key > best[0]:
                    best = (key, tid, x1, y1, x2, y2)
        self.display_frame = frame

        if not self.enabled or self.prep is not None:  # 화면만 보여주고 움직이지 않는다
            self.stable_count = 0
            return
        if best is None:
            self.stable_count = 0
            if weak is not None and not self.searching:
                self.update_side(*weak, rgb.shape[1])
            return
        _, self.track_id, x1, y1, x2, y2 = best
        u, v = (x1 + x2) // 2, (y1 + y2) // 2
        self.update_side(x1, x2, rgb.shape[1])
        if self.searching:
            self.last_strong = time.time()
            self.stable_count = 0
            return  # 회전을 멈춘 뒤에 위치를 계산한다
        # 가까운 물체는 거리값이 많이 비고 배경 거리가 섞이므로 절반 이상 있어야 믿는다
        z = median_depth_m(depth, u, v, min_valid=0.5)
        if not 0.2 < z < 5.0:
            self.last_strong = time.time()
            self.stable_count = 0
            self.get_logger().warn("No valid depth at target center.", throttle_duration_sec=2.0)
            return

        pt = PointStamped()
        pt.header = header
        pt.point.x = (u - self.K[0, 2]) * z / self.K[0, 0]
        pt.point.y = (v - self.K[1, 2]) * z / self.K[1, 1]
        pt.point.z = z
        try:
            pt_map = self.tf_buffer.transform(pt, 'map', timeout=rclpy.duration.Duration(seconds=0.5))
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"TF transform to map failed: {e}")
            return
        target = (pt_map.point.x, pt_map.point.y)
        robot = (tf.transform.translation.x, tf.transform.translation.y)

        goal, dist = approach_goal(target, robot, self.stop_distance)
        if dist > self.max_distance:
            self.stable_count = 0
            self.get_logger().warn(
                f"Ignored target {dist:.2f} m away (max_distance {self.max_distance} m).",
                throttle_duration_sec=2.0)
            return
        now = time.time()
        self.last_strong = now

        # 한 번의 잘못된 감지로 움직이지 않도록 같은 자리에서 5번 연속 보여야 한다.
        # 최근 위치에서 1 m 넘게 튀었으면 거리를 잘못 쟀을 수 있어 15번 확인한다
        jumped = (self.trusted is not None and now - self.trusted_time < 10.0
                  and math.dist(target, self.trusted) > 1.0)
        near = self.candidate is not None and math.dist(target, self.candidate) < 0.3
        self.stable_count = self.stable_count + 1 if near else 1
        self.candidate = target

        self.get_logger().info(
            f"{self.target_class} at map ({target[0]:.2f}, {target[1]:.2f}), {dist:.2f} m away",
            throttle_duration_sec=0.5)
        if self.stable_count < (15 if jumped else 5):
            return
        self.trusted = target
        self.trusted_time = now
        self.confirmed = True
        self.turned = 0.0
        self.web_done = None  # 다시 놓치면 웹 위치를 새로 받아들인다
        if goal is None:
            self.get_logger().info("Close enough to target.", throttle_duration_sec=2.0)
            return
        if not self.move:
            self.get_logger().info(f"[move:=false] would go to ({goal[0]:.2f}, {goal[1]:.2f})",
                                   throttle_duration_sec=0.5)
            return
        # 이동 중에는 타깃이 0.3 m 이상 움직였을 때만 goal 을 갱신한다
        active = self.goal_pending or self.goal_handle is not None
        if active and math.dist(target, self.goal_target) < 0.3:
            return
        if not self.goal_pending:
            self.goal_target = target
            self.send_goal(goal)

    def update_side(self, x1, x2, width):
        """타깃의 화면 위치와 움직임으로 어느 쪽으로 나갈지 계속 갱신한다."""
        now = time.time()
        self.last_seen = now
        self.offset = (x1 + x2) / 2 / width - 0.5
        self.history.append((now, self.offset))
        while now - self.history[0][0] > 0.5:
            self.history.popleft()
        t0, o0 = self.history[0]
        speed = (self.offset - o0) / (now - t0) if now - t0 > 0.05 else 0.0
        predicted = self.offset + 0.5 * speed  # 0.5초 뒤의 예상 위치
        self.side = 1 if predicted < 0 else -1
        self.at_edge = x1 < 0.05 * width or x2 > 0.95 * width or abs(predicted) > 0.4

    def search_step(self):
        """타깃이 사라졌으면 사라진 쪽으로 돌고, 화면 가운데에 다시 들어오면 멈춘다."""
        if not self.enabled or self.prep is not None:
            return
        now = time.time()
        lost = now - self.last_seen
        active = self.goal_pending or self.goal_handle is not None
        name = 'left' if self.side > 0 else 'right'

        if not self.searching:
            if not self.confirmed:
                return
            # 화면 가장자리로 나갔으면 바로, 가운데에서 놓쳤으면 (가림, 인식 실패) 기다렸다가 찾는다.
            # 이동 중이면 2초 넘게 못 봤을 때 멈추고 찾는다
            if lost < (0.7 if self.at_edge else 2.0 if active else 3.0):
                return
            if not self.search:  # 회전 탐색을 끈 경우: 가던 goal 만 취소한다
                if lost > 2.0 and self.goal_handle is not None and not self.goal_pending:
                    self.confirmed = False
                    self.cancel_sent = True
                    self.goal_handle.cancel_goal_async()
                    self.get_logger().warn("Target lost. Stopping.")
                return
            self.confirmed = False
            if not self.move:
                self.get_logger().info(f"[move:=false] target lost, would turn {name}")
                return
            self.get_logger().info(f"Target lost. Turning {name} to search.")
            self.searching = True
            self.last_yaw = None

        if active:  # 가던 goal 을 먼저 취소하고, 끝난 뒤에 돈다
            if self.goal_handle is not None and not self.cancel_sent:
                self.cancel_sent = True
                self.goal_handle.cancel_goal_async()
            return
        if now - self.last_frame_time > 1.0:
            self.rotate(0.0)
            self.get_logger().warn("No camera images. Search paused.", throttle_duration_sec=2.0)
            return

        seen = lost < 0.4
        if seen and abs(self.offset) < 0.2:
            self.rotate(0.0)
            self.searching = False
            self.confirmed = True
            self.history.clear()
            self.get_logger().info("Target found again.")
            return
        if self.turned > 2 * math.pi * self.search_turns:
            self.rotate(0.0)
            self.searching = False
            self.turned = 0.0
            self.get_logger().warn("Target not found. Stopped turning; waiting for it to appear.")
            return

        try:
            q = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time()).transform.rotation
            yaw = 2 * math.atan2(q.z, q.w)
            if self.last_yaw is not None:
                self.turned += abs(math.remainder(yaw - self.last_yaw, 2 * math.pi))
            self.last_yaw = yaw
        except Exception:
            self.turned += self.search_speed * 0.1  # TF 가 없으면 명령값으로 추정

        if seen:  # 화면 끝에 보이면 천천히 가운데로 맞춘다
            self.rotate(math.copysign(min(0.3, self.search_speed), -self.offset))
        else:
            self.rotate(self.side * self.search_speed)

    def rotate(self, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = float(speed)
        self.cmd_pub.publish(msg)

    def send_goal(self, goal_xyyaw, source='camera'):
        gx, gy, yaw = goal_xyyaw
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = gx
        pose.pose.position.y = gy
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose

        if not self.action_client.server_is_ready():
            self.get_logger().warn("navigate_to_pose is not available. Is Nav2 active?")
            return
        self.get_logger().info(f"Sending goal to: ({gx:.2f}, {gy:.2f})")
        self.goal_pending = True
        self.goal_source = source
        self._send_goal_future = self.action_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def feedback_callback(self, feedback_msg):
        now = time.time()
        if now - self.last_feedback_log_time > 1.0:
            self.get_logger().info(f"Distance remaining: {feedback_msg.feedback.distance_remaining:.2f} m")
            self.last_feedback_log_time = now

    def goal_response_callback(self, future):
        self.goal_pending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn("Goal was rejected.")
            self.allow_web_retry()
            return
        self.get_logger().info("Goal accepted.")
        self.cancel_sent = False
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.goal_result_callback(f, handle))
        if not self.enabled:  # 수락을 기다리는 사이에 정지 명령이 왔다
            self.cancel_sent = True
            handle.cancel_goal_async()

    def allow_web_retry(self):
        """웹 위치로 가지 못했으면 3초 뒤부터 같은 위치도 다시 받아들인다."""
        if self.goal_source == 'web':
            self.web_done = None
            self.web_retry = time.time() + 3.0

    def goal_result_callback(self, future, handle):
        if handle is not self.goal_handle:
            return  # 새 goal 로 바뀐 이전 goal 의 결과
        self.goal_handle = None
        self.stable_count = 0
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Reached target.")
            if (self.goal_source == 'web' and self.enabled and self.move
                    and time.time() - self.last_strong > 1.5):
                self.start_search()
        else:
            self.get_logger().warn(f"Goal finished with status: {future.result().status}")
            self.allow_web_retry()

    def cancel_goal(self):
        """종료할 때 로봇이 계속 가지 않도록 진행 중인 goal 을 취소한다."""
        self.move = False
        return self.goal_handle.cancel_goal_async() if self.goal_handle else None

    def display_loop(self):
        while rclpy.ok() and not self.shutdown_requested:
            if self.display_frame is not None:
                cv2.imshow("YOLO Detection", self.display_frame)
                key = cv2.waitKey(1)
                if key == 27:  # ESC
                    self.shutdown_requested = True
                    break
            time.sleep(0.01)
        cv2.destroyAllWindows()


def main():
    # Ctrl+C 에서도 goal 취소를 보낼 수 있도록 rclpy 의 기본 시그널 처리를 끈다
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = YoloPersonNavGoal()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.shutdown_requested:
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.move = False
        node.search = False
        if node.searching:
            node.searching = False
            node.rotate(0.0)
        deadline = time.time() + 2.0
        node.prep = None
        while (node.goal_pending or node.undock_pending) and time.time() < deadline:
            executor.spin_once(timeout_sec=0.1)
        if node.undock_handle is not None:
            executor.spin_until_future_complete(node.undock_handle.cancel_goal_async(), timeout_sec=2.0)
            node.get_logger().info("Undock canceled.")
        future = node.cancel_goal()
        if future is not None:
            executor.spin_until_future_complete(future, timeout_sec=2.0)
            node.get_logger().info("Navigation goal canceled.")
        node.shutdown_requested = True
        node.display_thread.join(timeout=2.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

# YOLO로 타깃(기본값 car)을 찾아 depth 와 TF 로 map 좌표를 구하고, 타깃 앞 stop_distance 지점으로 Nav2 goal 을 보낸다.
# 타깃이 화면에서 사라지면 사라진 쪽으로 제자리 회전하며 다시 찾는다 (search:=false 로 끌 수 있음).
# 웹 연동: tracking_enable (std_msgs/Bool) 로 시작/정지, target_pose (geometry_msgs/PoseStamped, map 좌표) 로 차 위치를 받는다.
# web:=true 로 실행하면 tracking_enable 이 true 가 될 때까지 기다린다. 이때 도킹되어 있으면 언도킹하고 초기 위치를 설정한 뒤 출발한다.
# 카메라에 차가 보이면 카메라를 우선한다.
# 원본은 시뮬레이션용(person)이며, 실제 로봇의 토픽과 depth 단위(mm)에 맞게 수정했다. ESC 로 종료한다.
