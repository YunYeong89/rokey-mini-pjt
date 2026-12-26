# rokey-mini-pjt

TurtleBot4가 YOLO로 RC카를 찾아 따라가는 ROS 2 패키지입니다. 웹 컴퓨터가 보낸 출발 명령과 차 위치를 받아 움직일 수 있습니다.

## 동작

1. 웹에서 출발 명령(`tracking_enable: true`)이 옵니다.
2. 도킹되어 있으면 언도킹하고 초기 위치를 설정합니다.
3. 웹이 보낸 차 위치(`target_pose`)의 0.7 m 앞까지 이동합니다.
4. 로봇 카메라에 차가 보이면 웹 위치 대신 카메라로 따라갑니다.
5. 차를 놓치면 사라진 쪽으로 제자리에서 돌며 찾습니다 (최대 두 바퀴).

핵심 코드는 [`3_2_d_sim_nav_to_person.py`](day3/day3/3_2_d_sim_nav_to_person.py)입니다. 원본이 시뮬레이션에서 사람을 찾는 코드여서 파일 이름이 이렇지만, 실제 로봇과 RC카에 맞게 고쳤습니다.

## 준비물

- Ubuntu 24.04, ROS 2 Jazzy, TurtleBot4 패키지(`turtlebot4_navigation`, `turtlebot4_viz`), Nav2
- TurtleBot4 (네임스페이스 `/robot1`, OAK-D 카메라)
- Python 패키지: `ultralytics`, `lap`, `numpy<2`
- **YOLO 가중치 파일(`.pt`)**: 저장소에 없습니다. 클래스 이름에 `car`가 있어야 합니다 (대소문자 무관).
- **지도 파일(`my_map.yaml`, `my_map.pgm`)**: 저장소에 없습니다. 두 파일을 같은 폴더에 두세요.

## 설치

```bash
# Python 가상환경 (처음 한 번)
python3 -m venv --system-site-packages ~/venvs/rokey_venv
source ~/venvs/rokey_venv/bin/activate
pip install ultralytics lap "numpy<2"

# 코드 받기
git clone https://github.com/YunYeong89/rokey-mini-pjt.git
mkdir -p ~/rokey_ws/src
cp -r rokey-mini-pjt/day3 ~/rokey_ws/src/

# 빌드: 가상환경을 켠 상태에서 해야 실행할 때 ultralytics 를 찾습니다
source /opt/ros/jazzy/setup.bash
cd ~/rokey_ws
colcon build --packages-select day3
```

코드를 고칠 때마다 다시 빌드해야 합니다.

### 환경에 맞게 바꿀 값

[`approach_utils.py`](day3/day3/approach_utils.py)에 있습니다.

| 값 | 의미 |
|---|---|
| `DEFAULT_MODEL` | 기본 가중치 파일 경로 (실행할 때 `-p model:=`로도 지정 가능) |
| `INITIAL_POSITION`, `INITIAL_YAW_DEG` | 언도킹 직후 로봇의 지도 좌표(m)와 방향(도). **도크나 지도가 바뀌면 반드시 다시 재서 바꾸세요.** |

## 실행

터미널을 새로 열 때마다 먼저 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source /etc/turtlebot4_discovery/setup.bash   # discovery server 를 쓰는 경우
source ~/venvs/rokey_venv/bin/activate
source ~/rokey_ws/install/setup.bash
```

### 1. 언도킹

도킹 중에는 라이다가 꺼져서 위치를 잡을 수 없고 Nav2도 켜지지 않습니다. **먼저 도크 밖으로 나와야 합니다.**

```bash
ros2 action send_goal /robot1/undock irobot_create_msgs/action/Undock "{}"
```

### 2. 위치 추정과 RViz (터미널 각각)

```bash
ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robot1 map:=$HOME/my_map.yaml
```
```bash
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot1
```

localization 터미널에 `Managed nodes are active`가 나오면, RViz의 **2D Pose Estimate**로 로봇의 위치와 방향을 지정합니다. 라이다 점이 지도의 벽과 겹치면 됩니다.

### 3. Nav2

```bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot1
```

`Managed nodes are active`가 나올 때까지 기다립니다.

### 4. (선택) 다시 도킹

자동 언도킹부터 시작하려면 Nav2가 켜진 뒤에 도킹합니다.

```bash
ros2 action send_goal /robot1/dock irobot_create_msgs/action/Dock "{}"
```

### 5. 추적 코드

```bash
ros2 run day3 3_2_d_sim_nav_to_person --ros-args \
  -r __ns:=/robot1 -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static \
  -p move:=true -p web:=true -p model:=/가중치/경로/best.pt
```

`Waiting for tracking_enable from web.`이 나오면 출발 명령을 기다리는 상태입니다. **`Ctrl+C`를 누르면 이동을 취소하고 종료합니다.**

| 하고 싶은 것 | 옵션 |
|---|---|
| 웹 명령을 받아 출발 (자동 언도킹 포함) | `-p move:=true -p web:=true` |
| 웹 없이 차가 보이면 바로 추적 | `-p move:=true` |
| 움직이지 않고 인식과 좌표만 확인 | 둘 다 빼기 |

## 웹에서 보내는 토픽

| 토픽 | 형식 | 의미 |
|---|---|---|
| `/robot1/tracking_enable` | `std_msgs/msg/Bool` | `true` 출발, `false` 정지 |
| `/robot1/target_pose` | `geometry_msgs/msg/PoseStamped` | 차 위치. `frame_id`는 `map`, `x`와 `y`는 지도 좌표(m). 방향은 쓰지 않습니다. |

```bash
# 출발
ros2 topic pub --once /robot1/tracking_enable std_msgs/msg/Bool "{data: true}"

# 차 위치
ros2 topic pub --once /robot1/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: -1.822, y: 0.020}, orientation: {w: 1.0}}}"

# 정지
ros2 topic pub --once /robot1/tracking_enable std_msgs/msg/Bool "{data: false}"
```

- 추적 코드를 새로 실행하면 출발 명령도 다시 보내야 합니다.
- 위치만 보내면 움직이지 않습니다. 출발 명령 전에 받은 위치는 10초가 지나면 버립니다.
- 차가 보이는 동안 위치를 1초에 한 번 정도 계속 보내면 가장 최근 위치로 갑니다.
- 토픽을 직접 보내려면 웹 컴퓨터의 `ROS_DOMAIN_ID`와 discovery server 설정이 로봇과 같아야 합니다.

## 옵션

명령 끝에 `-p 이름:=값`으로 붙입니다.

| 이름 | 기본값 | 의미 |
|---|---|---|
| `move` | `false` | 로봇을 실제로 움직일지 |
| `web` | `false` | 웹의 출발 명령을 기다릴지 |
| `model` | `DEFAULT_MODEL` | YOLO 가중치 파일 |
| `target_class` | `car` | 따라갈 클래스 이름 |
| `conf` | `0.6` | 인식 신뢰도 기준 |
| `stop_distance` | `0.7` | 차 앞에서 멈출 거리 (m) |
| `max_distance` | `4.0` | 카메라로 본 차가 이보다 멀면 무시 (m) |
| `search` | `true` | 놓쳤을 때 돌면서 찾을지 |
| `search_speed` | `0.25` | 찾을 때 회전 속도 (rad/s) |
| `search_turns` | `2.0` | 최대 회전 바퀴 수 |

## 문제 해결

| 증상 | 원인과 해결 |
|---|---|
| `Waiting for tracking_enable from web.`에서 멈춤 | 출발 명령을 보내세요. |
| `Waiting for camera images` | 도킹 중이면 카메라가 꺼져 있을 수 있습니다. 언도킹하세요. |
| `Close enough to target.` | 이미 가깝습니다 (기본 0.95 m 이내). 차를 더 멀리 두세요. |
| `Ignored target ... m away` | `max_distance`보다 멉니다. 차를 가까이 두거나 값을 늘리세요. |
| `No valid depth at target center.` | 거리를 재지 못했습니다. 차가 너무 가까우면 자주 나옵니다. |
| `navigate_to_pose is not available` | Nav2가 아직 켜지지 않았습니다. |
| `Not moving. Send tracking_enable false, then true to retry.` | 언도킹이나 초기 위치 설정이 실패했습니다. 원인을 해결하고 `false`, `true`를 차례로 보내세요. |
| Nav2나 localization이 `Configuring ...`에서 10초 넘게 멈춤 | 노드 사이의 응답이 사라진 것입니다. `Ctrl+C`로 끄고 다시 실행하세요. |
| 2D Pose Estimate를 찍어도 변화가 없음 | 도킹 중이라 라이다가 꺼져 있습니다. 언도킹하고 5초 뒤 다시 찍으세요. |

## 주의

- 로봇이 갑자기 출발하거나 회전할 수 있으니 주변을 비우고, 언제든 멈출 수 있게 준비하세요.
- 다른 물건을 차로 잘못 인식하면 그쪽으로 갈 수 있습니다.
- 자동 언도킹과 거리 오류 방지 기능은 시뮬레이션으로 테스트했으며, 실제 로봇에서는 충분히 검증하지 않았습니다.

## 다른 파일

| 실행 이름 | 기능 |
|---|---|
| `nav_to_pose` | 언도킹 후 정해진 위치로 이동 |
| `nav_through_poses`, `follow_waypoints` | 여러 지점을 거쳐 이동 |
| `3_3_a_depth_checker` | 화면에서 클릭한 곳의 거리 표시 |
| `3_3_b_depth_to_3d`, `3_3_b_depth_to_3d_ts` | 클릭한 곳의 지도 좌표 출력 |
| `3_3_c_depth_to_nav_goal`, `3_3_d_depth_to_nav_goal_ts` | 클릭한 곳 앞까지 이동 |

이 프로그램들은 시작하자마자 도킹이나 언도킹을 하며 움직일 수 있습니다.

`3_2_d`와 `3_3` 코드는 [kimandreas/to_students](https://github.com/kimandreas/to_students/tree/main/day3)의 day3 코드를 수정한 것입니다.
