"""3_2_d, 3_3_* 코드가 함께 쓰는 로봇 설정값과 접근 계산."""
import math
import os
import time

import numpy as np

# nav_to_pose.py 와 같은 값: 언도킹 직후 로봇의 map 좌표
INITIAL_POSITION = [-0.048, 0.008]
INITIAL_YAW_DEG = 179.4

STOP_DISTANCE = 0.7    # 타깃 앞에서 멈출 거리 (m)
GOAL_TOLERANCE = 0.25  # nav2.yaml 의 xy_goal_tolerance

DEFAULT_MODEL = os.path.expanduser(
    '~/turtlebot4_ws/models/finetune_20261223_214617/best.pt')


def prepare_robot(navigator):
    """도킹 확인 -> 언도킹 -> 초기 위치 설정 -> Nav2 대기 (nav_to_pose.py 와 같은 순서)."""
    if not navigator.getDockedStatus():
        navigator.info('Docking before initializing pose')
        navigator.dock()
    navigator.undock()
    time.sleep(5.0)
    navigator.setInitialPose(navigator.getPoseStamped(INITIAL_POSITION, INITIAL_YAW_DEG))
    time.sleep(1.0)
    navigator.waitUntilNav2Active()


def median_depth_m(depth_mm, u, v, radius=5, min_valid=0.2):
    """(u, v) 주변에서 유효한 depth 의 중앙값 (m). 유효한 값의 비율이 min_valid 보다 작으면 0.0."""
    h, w = depth_mm.shape[:2]
    patch = depth_mm[max(0, v - radius):min(h, v + radius + 1),
                     max(0, u - radius):min(w, u + radius + 1)]
    valid = patch[patch > 0]
    if patch.size == 0 or valid.size < min_valid * patch.size:
        return 0.0
    return float(np.median(valid)) / 1000.0


def approach_goal(target_xy, robot_xy, stop_distance=STOP_DISTANCE):
    """
    타깃 앞 stop_distance 지점의 (x, y, yaw[rad]) 와 타깃까지의 거리를 돌려준다.

    이미 충분히 가까우면 목표 대신 None 을 돌려준다.
    """
    dx, dy = target_xy[0] - robot_xy[0], target_xy[1] - robot_xy[1]
    dist = math.hypot(dx, dy)
    if dist <= stop_distance + GOAL_TOLERANCE:
        return None, dist
    k = stop_distance / dist
    return (target_xy[0] - k * dx, target_xy[1] - k * dy, math.atan2(dy, dx)), dist
