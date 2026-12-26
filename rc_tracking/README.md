# rc_tracking: 외부 카메라 RC카 위치 전송

외부 고정 카메라로 RC카를 찾아 지도 좌표로 바꾸고 터틀봇에 보냅니다.

## 빌드

```bash
cd ~/Workspace/rokey-mini-pjt
colcon build --symlink-install --packages-select rc_tracking
source install/setup.bash
```

## 실행

```bash
ros2 launch rc_tracking tracking.launch.py                  # 연습 모드, 로봇에 보내지 않음
ros2 launch rc_tracking tracking.launch.py dry_run:=false   # 실제 전송 가능
```

카메라 창에서 키를 누릅니다. 한글 입력 상태면 키가 안 먹을 수 있으니 영문으로 바꾸세요.

| 키 | 동작 |
|---|---|
| `S` | 좌표 전송 켜기/끄기. 시작할 때는 항상 꺼져 있음 |
| `C` | 바닥 보정 들어가기/나가기 |
| `Q`, `Esc` | 종료 |

`S`로 전송을 꺼도 로봇이 이미 받은 목표까지는 계속 갈 수 있습니다. 로봇 정지는 로봇 쪽에서 하세요.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `dry_run` | `true` | `false`일 때만 로봇용 토픽을 만듭니다 |
| `send_enable` | `false` | 로봇 노드를 `web:=true`로 실행하면 `true`. 시작/정지 신호도 보냅니다 |
| `robot` | `/robot1` | 로봇 namespace |
| `map_name` | `my_map` | 로봇이 쓰는 지도 이름. 다르면 이전 보정을 쓰지 않습니다 |
| `anchor` | `bottom` | 차량 기준점. 수직에 가까운 카메라는 `center`도 비교 |

## 카메라 검출만 실행

```bash
ros2 launch rc_tracking external_detector.launch.py
```

검출 화면이 창으로 뜹니다. 창에서 `Q` 또는 `Esc`를 누르면 종료합니다. 창 없이 실행하려면 `show:=false`를 붙입니다.

## 웹 관제 실행 (선택)

```bash
ros2 launch rc_tracking web_control.launch.py                  # 연습 모드, 로봇에 보내지 않음
ros2 launch rc_tracking web_control.launch.py dry_run:=false   # 실제 전송
ros2 launch rc_tracking web_control.launch.py local:=true      # 로봇이 꺼져 있을 때, 화면과 클릭 작업만
```

브라우저에서 <http://127.0.0.1:5000>을 엽니다.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `dry_run` | `true` | `false`일 때만 로봇용 토픽을 만듭니다 |
| `detector` | `true` | `external_detector`가 이미 실행 중이면 `false` |
| `robot` | `/robot1` | 로봇 namespace |
| `local` | `false` | `true`면 이 PC 안에서만 통신합니다. 디스커버리 서버가 로봇에 있어서, 로봇이 꺼져 있으면 이 옵션 없이는 카메라 영상도 웹에 나오지 않습니다. 로봇 위치는 받을 수 없습니다 |
| `host` | `127.0.0.1` | 다른 기기에서 접속하려면 `0.0.0.0`. 로그인이 없어 같은 네트워크의 누구나 시작 버튼을 누를 수 있습니다 |
| `port` | `5000` | 웹 포트 |
| `data_dir` | `rc_tracking/calibration` | 보정점과 보정 결과 위치 |

## 바닥 보정

```bash
ros2 launch rc_tracking web_control.launch.py
```

카메라는 한 프로그램만 쓸 수 있으니 `tracking.launch.py`는 끄고 실행하세요.

1. <http://127.0.0.1:5000/guide>를 보면서 바닥에 직사각형을 붙입니다. 네 변의 가운데와 중심에는 X를 붙입니다.
2. 가로(A-B), 세로(A-D), 두 대각선을 줄자로 잽니다. 두 대각선이 같아야 직사각형입니다.
3. <http://127.0.0.1:5000/calibrate>에서 안내하는 순서대로 9곳을 클릭하고 길이를 넣습니다.
4. 로봇 중심을 꼭짓점 A, B, C, D에 차례로 세우고 **로봇 위치**를 누릅니다. 좌표를 직접 넣어도 됩니다.
5. **계산하고 저장**을 누릅니다. 꼭짓점 오차와 검증점 오차의 합이 0.20 m를 넘으면 저장되지 않습니다.

카메라, 해상도, 지도가 바뀌면 `calibration/`의 `rectangle.json`과 `calibration.yaml`을 지우고 다시 보정하세요. 카메라가 움직인 것은 자동으로 알 수 없습니다. 차량 좌표는 네모와 그 바깥 0.5 m(변 길이의 절반이 더 짧으면 그만큼)까지만 보냅니다.

카메라 창의 `C`는 네모 없이 점을 하나씩 찍는 방식입니다. 보정점 6개, 검증점 3개 이상이 필요합니다.

## 토픽

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/robot1/target_pose` | `geometry_msgs/PoseStamped` | 로봇으로. `map` 기준 차량 위치, 방향은 의미 없음 |
| `/robot1/tracking_enable` | `std_msgs/Bool` | 로봇으로. 시작/정지, `send_enable:=true` 또는 웹에서만 |
| `/rc/external_point` | `geometry_msgs/PointStamped` | 내부. 촬영 시각을 유지한 차량 위치 |
| `/rc/external_marker` | `visualization_msgs/Marker` | RViz 표시용 |

`target_pose`는 전송이 켜져 있고 차량이 새로 확인될 때만 나갑니다. 차량이 안 보이면 마지막 위치를 다시 보내지 않습니다.

터틀봇을 RC카로 잘못 보는 경우를 막으려고, 점수가 0.65보다 낮거나(`min_score`) 로봇 위치에서 0.35 m 안에 있는(`robot_radius`) 검출은 보내지 않습니다. 로봇 위치를 받지 못하면 점수로만 거릅니다.

`external_point`의 `max_speed`(2.0 m/s) 등은 실측값이 아닌 초깃값입니다. RC카 속도를 잰 뒤 조정하세요.

## 테스트

```bash
source install/setup.bash   # 빼먹으면 ~/turtlebot4_ws의 예전 패키지를 시험합니다
python3 -m pytest rc_tracking/test
```
