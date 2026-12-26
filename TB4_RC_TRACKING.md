# TurtleBot 4로 RC카 추적하기 | Claude Code 작업서

## 시작 프롬프트

> 이 작업서를 읽고 현재 ROS 2 워크스페이스에서 0단계부터 진행해 줘. 기존 YOLO 가중치, 추론 코드와 launch를 최대한 유지해. 먼저 실제 입력·출력과 누락된 정보를 표로 정리하고, 확인된 부분부터 1~4단계를 순서대로 구현해. 보정값이나 센서가 없어도 순수 함수와 모의 입력으로 테스트할 부분은 끝내 줘. 실제 측정값을 지어내지 말고 미보정 시 이동을 차단해. 기본값은 dry_run=true로 하고 실로봇 이동, 도킹 해제, 실제 액션 전송, 실행 중인 시스템 설정 변경은 하지 마. 단계마다 변경 파일, 테스트 결과, 내가 실기에서 확인할 명령과 통과 기준을 한국어로 적어 줘.

**목표** 외부 고정 카메라가 바닥 위 RC카 한 대를 감지하면 TurtleBot 4가 장애물을 돌아 관측 위치까지 접근한다. 로봇 카메라 중앙에 차를 두고 약 1.5 m를 유지한다. 접근 완료 후 일반 주행 중 2 m 이내를 목표로 한다. 시야 상실 시 재포착하고, 근거가 없으면 멈춘다. 실내 평지와 저속 시연을 가정한다. 아래 숫자는 현장 조정용 초깃값이다.

## 0단계 | 기존 환경 확인

워크스페이스 루트에서 시작한다. 설치된 ROS와 overlay를 source한 터미널에서 다음을 확인한다. ROS 그래프가 비어 있으면 정적 분석 결과와 미확인 사항을 구분한다.

```bash
echo "$ROS_DISTRO"
echo "$ROS_DOMAIN_ID"
colcon list
ros2 node list
ros2 topic list -t
ros2 action list -t
ros2 pkg prefix turtlebot4_navigation
ros2 run tf2_ros tf2_echo map base_link
```

마지막 명령은 확인 후 Ctrl+C로 종료한다. 프레임 이름과 namespace는 실기 기준으로 바꾼다. 필요한 토픽만 골라 아래 명령을 쓴다. 영상 전체를 echo하지 않는다.

```bash
ros2 topic info -v <topic>
ros2 topic echo <detection_topic> --once
ros2 interface show <package/msg/Type>
ros2 topic hz <topic>
```

- 두 YOLO의 입력 해상도와 출력 형식, 원본 픽셀 복원 여부, class ID, confidence, 촬영 시각, 미검출 표현을 확인한다. 이미 원본 좌표로 복구하는 라이브러리에 역변환을 두 번 적용하지 않는다. 영상만 출력하면 기존 추론 결과에서 bbox, score, class, 원본 header를 발행하는 최소 어댑터를 추가한다.
- 외부 PC와 로봇의 시계, use_sim_time, ROS_DOMAIN_ID, QoS 호환성을 점검한다. 위치 관측의 유효 시간은 촬영 시각 기준이다. 수신 단절은 별도로 단조 시계로 감시한다. 과거 관측을 현재 시각으로 재발행하지 않는다.
- map → odom → 실제 베이스 프레임과 카메라 optical frame 연결, LaserScan, odom, RGB CameraInfo, RGB 정렬 depth 유무, Nav2 NavigateToPose / ComputePathToPose / Spin, 최종 속도 명령 경로와 타입을 확인한다. 설치된 액션 정의와 launch 인자를 따른다.

### 운영자가 먼저 확인할 지도와 주행

Humble/Jazzy 표준 설치 예시다. 이미 실행 중인 노드는 중복 실행하지 않는다. 고정 장애물은 두고 이동 물체를 치운 뒤 SLAM 지도를 만든다. 지도가 있으면 생성·저장을 건너뛴다.

```bash
# 터미널 A
ros2 launch turtlebot4_navigation slam.launch.py
# 매핑이 끝나면 다른 터미널에서 실행
mkdir -p "$HOME/maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/rc_room"
```

yaml과 이미지 파일을 확인하고 SLAM을 종료한다. 아래는 각각 별도 터미널에서 실행한다.

```bash
ros2 launch turtlebot4_navigation localization.launch.py map:="$HOME/maps/rc_room.yaml"
ros2 launch turtlebot4_navigation nav2.launch.py
# Humble
ros2 launch turtlebot4_viz view_robot.launch.py
# Jazzy에서는 위 RViz 명령 대신 아래 명령
ros2 launch turtlebot4_viz view_navigation.launch.py
```

RViz에서 2D Pose Estimate로 초기 위치와 방향을 지정한다. 스캔과 벽이 맞는지 보고, 안전한 시험 공간에서 운영자가 Nav2 Goal로 장애물 너머 지점을 선택해 우회하는지 확인한다. 실시간 SLAM이 필수면 AMCL과 같은 map → odom 변환을 동시에 발행하지 않는다. 루프 폐쇄 뒤 외부캠 보정을 재검증한다.

## 1단계 | 외부캠에서 map 좌표 얻기

1. 카메라 각도·줌·해상도를 고정한다. 바닥에 테이프를 6~10곳 붙여 모서리와 중앙을 고르게 덮는다. 보정용과 별개로 검증점 3개 이상을 둔다.
2. 각 점의 영상 픽셀 (u,v)와 지도 (x,y) m를 같은 순서로 기록한다. 예를 들어 터틀봇 베이스 중심의 바닥 투영점을 테이프 위에 맞춘 후 정지 상태에서 TF의 x,y를 기록하고 로봇을 치운 뒤 영상에서 테이프를 클릭한다. RViz에서 위치가 분명한 지점은 Fixed Frame을 map으로 두고 Publish Point와 /clicked_point를 이용해도 된다. 지도 이미지 픽셀을 m로 사용하지 않는다.
3. 보정 도구와 CSV 예시 헤더를 제공한다. 열은 id,u_px,v_px,x_m,y_m,split 이며 split은 fit 또는 check다. 렌즈 왜곡을 보정한다면 기준점과 추론 입력에 같은 보정을 적용한다. 일직선 배치, 좁은 범위, 잘못된 행렬, 과도한 잔차를 거부한다.
4. 아래 식을 사용한다. RANSAC 임계값은 목적 좌표 단위인 m다. 카메라가 비스듬하면 bbox 하단 중앙을 접지점 근사로, 수직에 가까우면 중앙도 시험하고 별도 검증 오차가 작은 쪽을 채택한다.

```python
H, inliers = cv2.findHomography(uv_fit, xy_fit, cv2.RANSAC, 0.10)
# H와 inliers를 검증한 뒤 실행
u, v = (x1 + x2) / 2, y2
xy = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float64), H)[0, 0]
```

5. 실제 RC카를 검증점에 여러 방향으로 놓아 중심 기준 오차를 측정한다. 예시 목표는 최대 0.20 m 이하다. 잘린 bbox, 가려진 하단, 보정 영역 밖, 위치 급변은 무효 처리한다. 점프 판정에는 관측 간격과 실측 최대 RC카 속도, 측정 오차를 반영한다. 장시간 유실 후에는 새 관측 3개로 다시 초기화할 수 있게 한다.
6. 보정 파일에 지도 이름, 카메라 ID, 해상도, H, 유효 다각형과 검증 오차를 남긴다. /rc/external_point에 geometry_msgs/PointStamped를 촬영 시각과 map 프레임으로 발행한다. RViz Marker에 짧은 수명을 준다. 미검출 시 마지막 점의 수명을 늘리지 않는다.

## 2단계 | 로봇 시야와 거리

- 우선 외부 좌표와 현재 로봇 위치의 평면 거리로 추적한다. 로봇 YOLO는 화면 중앙 정렬과 재포착 판정에 쓴다. 전방 장착, 정류 영상에서 왼쪽이 양의 회전이면 오차각은 atan2(cx - u_center, fx)다. 렌즈가 정면과 다르면 TF로 방향을 보정한다. CameraInfo가 없으면 화면 폭 대비 편차를 보고 작은 각도로만 돌린다.
- 외부캠 사각지대에서도 전진하려면 로봇에서 독립적인 거리 추정이 필요하다. RGB와 촬영 시각 및 픽셀이 정렬된 depth가 있으면 bbox 중앙부의 유효한 깊이 중앙값을 쓴다. 0, NaN, 무한대, 배경 혼입과 표본 부족을 걸러낸다. 16UC1은 보통 mm, 32FC1은 m이므로 드라이버 기준을 확인한다.
- 정류 RGB와 일치하는 내부 파라미터로 X=(u-cx)Z/fx, Y=(v-cy)Z/fy를 구한다. (X,Y,Z)를 촬영 시각의 optical frame에서 TF로 map에 변환한다. 카메라 Z를 로봇과 차 사이의 평면 거리로 그대로 쓰지 않는다. 깊이값은 차 표면까지이므로 실제 중심까지의 차이를 검증한다.
- Depth가 없으면 로봇 카메라에도 1단계 방식으로 픽셀 → base_link 바닥 좌표 보정을 별도로 할 수 있다. 이때 로봇을 고정하고 전방 거리와 좌우 거리를 실측한다. 운행 중에는 촬영 시각의 TF로 map에 변환한다. 두 카메라의 H는 공유하지 않는다.
- 양쪽 위치가 유효하면 검증 오차가 작은 소스를 우선하고 전환에 연속 관측 조건을 둔다. 큰 불일치는 이동을 멈추고 로그에 남긴다. 거리 정보가 모두 없고 bbox만 보이면 정렬만 한다.

## 3단계 | 관측 위치와 장애물 우회

로봇 R, RC카 T, 거리 d=norm(R-T), 목표 간격 s=1.5 m. 시야가 트이고 d가 충분히 클 때 G=T+s*(R-T)/d, yaw=atan2(Ty-Gy,Tx-Gx)를 사용한다. d가 0에 가깝거나 이미 가까우면 이 식으로 뒤로 이동하지 않는다. yaw를 단위 쿼터니언으로 변환한다.

- 직선상 후보가 막혔거나 가려지면 T 중심 반지름 1.5 m 원 위에 로봇 쪽부터 ±30°, ±60°, ±90° 등 대체 후보를 만든다. 후보마다 차를 향해 yaw를 다시 계산한다. 필요하면 반경 1.3~1.7 m에서 추가한다.
- 지도 밖, 미확인 셀, 로봇 footprint 충돌, 장애물 여유 부족 후보를 제외한다. 후보에서 차 직전까지 정적 지도 광선 검사를 해 벽 뒤를 거른다. 차 자체와 팽창 비용을 시야를 막는 벽으로 오인하지 않는다. 실제 가림은 로봇 카메라로 확인한다.
- 가까운 후보부터 제한된 개수만 비동기 ComputePathToPose로 검사한다. 경로의 종점 오차와 RC카 주변 진입 금지 반경 침범도 확인한다. 차가 움직이면 실행 중인 경로도 재검사한다. 유효 후보 중 경로가 짧고 이전 목표와 가까운 곳을 택한다. 실패하면 정지하고 재평가한다.
- **거리 1.5 m인데 벽이 사이에 있는 경우** 정면 정렬로 끝내지 않는다. 안전하게 우회할 관측점으로 이동한다. 반대로 시야가 열려 있고 가까우면 회전만 한다.
- 초기에는 Nav2만 이동을 담당한다. 별도 /cmd_vel 발행 없이 NavigateToPose와 충돌 검사를 켠 Spin을 쓴다. Nav2의 회전·후진 복구 동작도 확인한다. 필요시 시연 설정에서 검증되지 않은 후진 복구를 제외한다. 전환 시 이전 종류의 액션을 취소하고 종료를 확인한다. 늦게 도착한 이전 goal의 콜백은 ID로 구분한다.
- 판단은 10 Hz, 이동 목표 갱신은 최대 1 Hz부터 시작한다. 마지막으로 전송한 목표 기준 위치 변화 0.25 m 이상 또는 경로 무효 시 재계획한다. 도착 후 추적 재개와 최초 발행은 변화량 제한에서 제외한다. 정지·취소는 즉시 처리한다. 도착 허용 오차는 유지 구간 폭과 함께 시험한다.

## 4단계 | 감지 상실과 재포착

| 상태 | 동작과 전환 |
|---|---|
| WAIT | 외부 위치가 새 프레임 3개 연속 유효하면 시작한다. |
| APPROACH | 외부 위치로 관측점에 접근한다. 로봇 시야에 들어오면 TRACK으로 바꾼다. |
| TRACK | 1.7 m 이상이면 접근을 시작하고 1.5 m까지 오면 이동을 취소해 HOLD로 간다. 로봇 영상이 끊겨도 외부 위치가 유효하면 APPROACH로 복귀한다. |
| HOLD | 시야가 열려 있으면 전진하지 않는다. 중앙 오차가 10°를 넘을 때만 작은 회전으로 정렬하고 5° 안에서 멈춘다. 횡이동해도 거리만 보고 무시하지 않는다. |
| SEARCH | 유효 위치가 모두 만료되면 주행을 취소한다. 로봇 영상에 차가 보이면 중앙 정렬만 한다. 안 보이면 마지막 방향으로 정지 상태에서 좌우 탐색한다. 새 위치가 확인되면 즉시 복귀한다. |
| LOST | 약 8초 탐색 후 정지 대기한다. 새 관측 3개가 일치하면 복귀한다. 오래된 위치로 전진하지 않는다. |
| SAFE_STOP | 너무 가까움, 필수 센서 또는 TF 이상, 안전 정지 요청, 취소 실패 시 속도 출력을 차단하고 액션을 취소한다. 원인 해소와 운영자 재개 후에만 이동한다. |

- 관측 만료는 0.5초부터 시작해 실제 촬영 주기와 지연을 측정해서 조정한다. 끊긴 동안 유효 시간 내라도 새 목표를 만들지 않는다. 새 프레임 3개는 타이머 호출 3회와 구분한다. 마지막으로 본 방향은 현재 자세에서 다시 계산한다.
- 외부 좌표가 있는데 도착 후에도 차가 안 보이면 예상 방향으로 제한 회전한다. 계속 안 보이면 다른 관측점을 한두 번만 시도한 뒤 정지한다. 동일한 실패 목표를 무한 반복하지 않는다.
- 0.8 m 이하는 초기 근접 정지 예시다. 실측 제동거리, 두 차체 크기, 오차와 지연에 맞춰 키운다. 자동 후진은 사용하지 않는다. 추적 프로세스가 죽어도 이미 보낸 Nav2 목표가 계속 실행될 수 있다. 독립적인 heartbeat 감시와 마지막 속도 경로의 정지 수단을 확인하고 시험한다. 액션 취소만으로 비상 정지를 대체하지 않는다.
- 낮은 RC카나 장애물이 LiDAR 평면 아래에 있으면 scan에 나타나지 않을 수 있다. RViz에서 확인하고 고정 장애물은 지도에 반영하거나 감지되는 높이로 바꾼다. 동적 물체는 검증된 카메라 거리 감시 등 별도 보호 수단을 둔다. 감시가 불가능하면 해당 조건의 실주행을 제외한다.

## 완료 조건과 인수 테스트

기존 구조에 맞춰 ROS 2 패키지, 파라미터 YAML, launch, 보정 도구, RViz 표시, 순수 함수 테스트와 README를 작성한다. 실제 토픽과 예시 토픽을 구분한다. dry_run에서 이동·회전 액션과 속도 발행이 0건인지 검사한다. 모의 테스트와 실제 주행 결과를 구분한다.

| 시험 | 기대 결과 |
|---|---|
| R=(0,0), T=(4,0) | G=(2.5,0), yaw=0 |
| R=(0,0), T=(0,4) | G=(0,2.5), yaw=π/2 |
| 1.5 m에서 좌우로 천천히 이동 | 정렬만 수행하고 전후로 떨리지 않음 |
| 로봇캠만 가림 | 외부 관측으로 우회 또는 정렬 후 재포착 |
| 외부캠만 가림 | 로봇의 거리 추정이 유효할 때만 추종 |
| 둘 다 가림 또는 오래된 메시지 반복 | 주행 취소, 제한 탐색 후 정지, 새 관측으로 복귀 |
| 벽 뒤, 직선 후보 차단, 경로 없음 | 옆 후보로 우회하거나 정지 |
| 추적 노드 종료, scan 단절, TF 만료 | 독립 감시를 통해 실제 출력이 멈추고 자동 재출발하지 않음 |

운영자가 비상 정지 수단을 준비하고 통제된 공간에서 무구동 검증 → 정지 RC카 → 저속 직선 → 횡이동 → 장애물 한 개 → 동시 가림 순으로 시험한다. 예시로 터틀봇 상한 0.15 m/s, RC카 0.05~0.10 m/s부터 시작한다. 실제 Nav2 속도 제한 적용 여부를 확인한다. 초기 접근과 추적 구간을 나눠 거리, 각도, 상태, 좌표 출처, 관측 나이, 목표, 실패 사유를 기록한다. 추적 구간 중 2 m 초과 시간, 거리 미측정 시간, 재포착 소요 시간과 최소 거리를 따로 보고한다. 줄자나 바닥 표식으로 거리 오차도 확인한다.

## 참고 문서

- [TurtleBot 4 SLAM](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/generate_map.html)
- [TurtleBot 4 Navigation](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/navigation.html)
- [OpenCV Homography](https://docs.opencv.org/4.8.0/d1/de0/tutorial_py_feature_homography.html)
- [ROS REP 118 Depth Images](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0118.rst)
- [Nav2 Dynamic Object Following](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_dynamic_point_following/navigation2_dynamic_point_following/)
- [Nav2 Collision Monitor](https://docs.nav2.org/jazzy/tutorials/general_tutorials/using_collision_monitor/using_collision_monitor/)
