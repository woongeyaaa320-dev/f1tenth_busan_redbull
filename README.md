# F1TENTH 공통 자율주행 스택

ROS 2 Humble에서 실차와 F1TENTH Gym이 같은 경로·플래너·제어기·차량
파라미터를 사용하도록 구성한 저장소입니다. 실행할 때 핵심 차이는
`mode:=sim`과 `mode:=real`입니다.

## 공통 구조

```text
algorithms/planning          raceline, LiDAR 정적 장애물 회피, AEB
algorithms/control           Pure Pursuit, UNICORN L1, ForzaETH MAP, MPC/MPCC
algorithms/f1tenth_bringup    공통 launch, track/vehicle/AMCL 설정
onboard                      실차 map 및 입출력 설정 스냅샷
```

공통 제어 출력은 `AckermannDriveStamped`입니다. 환경별 차이는 필요한
입출력 어댑터에만 남깁니다.

| 항목 | 시뮬레이션 | 실차 |
|---|---|---|
| 차량/센서 | Gym bridge | VESC + URG LiDAR |
| base frame | `ego_racecar/base_link` | `base_link` |
| odometry | `/ego_racecar/odom` | `/odom` |
| 제어 출력 | `/drive` | `/auto` → mux → VESC |
| 초기 자세 | raceline에서 자동 설정 | RViz `2D Pose Estimate` |

위 어댑터 외에는 동일한 소스와 설정을 사용합니다. 실제 타이어 마찰,
조향 영점, actuator 지연, encoder 오차는 bag 데이터로 측정해 Gym 모델을
보정해야 합니다.

## 시뮬레이션

처음 한 번:

```bash
git clone https://github.com/Kimz1xq/f1tenth.git
cd f1tenth
xhost +SI:localuser:root
docker compose up -d --build
docker compose exec sim bash
```

컨테이너 안에서:

```bash
cd /sim_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  f1tenth_gym_ros localization planning control f1tenth_bringup
source install/setup.bash

cd /sim_ws/src/f1tenth_gym_ros
./run_autonomy.sh \
  mode:=sim track:=track03 controller:=pure_pursuit \
  speed:=5.0 maximum_speed:=20.0 \
  obstacles:=true obstacle_seed:=-1 rviz:=true
```

## 실차

노트북에서 온보드 컨테이너 접속:

```bash
ssh -tt jeonbotdae@192.168.1.7 \
  'docker start f1tenth >/dev/null 2>&1 || true; docker exec -it f1tenth bash'
```

온보드 컨테이너에서 환경 설정:

```bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export ROS2CLI_NO_DAEMON=1
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/shared_dir/autonomy_ws/install/setup.bash
```

터미널 1 — 하드웨어(조이스틱/VESC/LiDAR):

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

터미널 2 — localization + planning + controller:

```bash
cd /home/misys/shared_dir
./run_autonomy.sh \
  mode:=real track:=track03 controller:=pure_pursuit \
  speed:=1.0 maximum_speed:=20.0
```

이 명령이 map server와 공통 `amcl_common.yaml`도 자동 실행합니다. 별도의
map server/AMCL lifecycle 명령은 입력하지 않습니다. 실차에서는
`base_frame_id:=base_link`, `/odom`, `/auto` 어댑터만 자동 선택되며 시작
자세는 RViz `2D Pose Estimate`로 지정합니다.

실차 속도는 1 m/s부터 단계적으로 올립니다. `maximum_speed`는 소프트웨어
명령 허용 상한일 뿐이며 VESC·배터리·모터·기어·타이어의 안전 한계를
해제하지 않습니다.

## 시작·정지

모든 제어기는 비활성 상태로 시작합니다.

```bash
ros2 service call /control/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /control/enable std_srvs/srv/SetBool "{data: false}"
```

## 제어기 선택

launch의 `controller:=` 값만 변경합니다.

```text
pure_pursuit   기본 기하학적 경로 추종
unicorn_l1     HMCL-UNIST의 adaptive L1/Pure-Pursuit 계열 전략
forza_map      ForzaETH Model- and Acceleration-based Pursuit
mpc            선형 kinematic bicycle MPC
mpcc           contour/lag error 기반 nonlinear MPCC
```

UNICORN L1과 ForzaETH MAP은 MPC가 아닙니다. 먼저 PP 계열을 기준선으로
검증하고 같은 map/raceline/speed/obstacle seed에서 CTE, lap time, 충돌,
AEB 횟수를 비교합니다.

참고 구현은 [F1TENTH Adaptive Pure Pursuit](https://github.com/f1tenth-dev/pure_pursuit),
[UNICORN Racing Stack](https://github.com/HMCL-UNIST/unicorn-racing-stack),
[ForzaETH Race Stack](https://github.com/ForzaETH/race_stack)입니다. 이 저장소는
해당 저장소 전체를 복사하지 않고 ROS 2 Humble 공통 입출력 규약에 맞춘
어댑터와 필요한 제어 전략만 유지합니다.

## 현재 재현 기준선

`track03`, 실차와 같은 0.12초 조향 지연·2.5 m/s² 가속 제한, Pure Pursuit
조건에서 확인한 값입니다.

| 조건 | 결과 | 실제 최고속도 | emergency stop |
|---|---:|---:|---:|
| 요청 5.0 m/s, 장애물 없음, 2랩 | PASS | 4.21 m/s | 0.00 s |
| 요청 5.0 m/s, 정적 장애물 2개/랩, 3랩 | PASS | 3.41 m/s | 0.12 s |

장애물은 seed 42에서 시작해 랩마다 43, 44로 재배치했습니다. 이 결과는
충돌 없는 기준선이며 고속 회피 튜닝 완료를 뜻하지 않습니다. `track03`은
약 23 m의 짧고 굽은 코스이므로 10 m/s 성능을 검증하기에는 부적합합니다.
더 높은 속도는 대회 크기 맵에서 같은 검증 절차로 확인해야 합니다.

별도의 411 m 고속 검증 맵에서는 Pure Pursuit가 10.0 m/s 명령에 실제
최고 9.97 m/s, 실제 경로오차 최대 0.44 m로 30초 주행했습니다. 하지만
AMCL 오차가 고속에서 크게 누적됐으므로 이는 제어기 단독 검증 결과이며,
실차 10 m/s 허가 기준이 아닙니다. UNICORN L1은 같은 조건에서 8.8초 후
경로오차 한계를 넘어 현재 고속 기준선으로 채택하지 않았습니다.

## Sim-to-real 검증

공통 파라미터와 출력 구조 검사:

```bash
./scripts/verify_sim2real.py
```

온보드 컨테이너와 소스 해시 비교:

```bash
./scripts/compare_onboard.sh jeonbotdae@192.168.1.7
```

런타임 확인:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
timeout 5 ros2 topic hz /scan
timeout 5 ros2 topic hz /planning/path
ros2 run tf2_ros tf2_echo map base_link
```

시뮬레이션 TF의 base frame은 `ego_racecar/base_link`입니다. 정상 트리는
`map → odom → base_link → laser`이며 namespace만 환경에 따라 다릅니다.

## 새 맵

맵마다 launch 파일을 만들지 않습니다. 다음 파일을 추가하고
`algorithms/f1tenth_bringup/config/tracks.yaml`에 한 번 등록합니다.

```text
maps/<track>.pgm
maps/<track>.yaml
algorithms/planning/waypoints/<track>_raceline.csv
```

차량 공통 모델은
`algorithms/f1tenth_bringup/config/vehicle_model.yaml`, AMCL 공통 모델은
`algorithms/f1tenth_bringup/config/amcl_common.yaml`에서 관리합니다.

## 변경 후 검사

```bash
./scripts/verify_sim2real.py
PYTHONPATH="$PWD:$PWD/algorithms/planning:$PWD/algorithms/control" \
  python3 -m pytest -q \
  test/test_static_obstacles.py \
  algorithms/planning/test/test_local_planner_core.py
```

## 변경 이력

날짜순으로, 언제/왜/어느 파일의 어느 부분을 어떻게 바꿨는지 정리합니다.
자세한 근거와 재현 과정은 각 커밋 메시지에 그대로 남아있습니다
(`git log --format="%H %ci %s"`).

### 2026-08-24 18:33 — 동적(움직이는) 장애물 회피 추가
**왜**: 2대가 동시에 주행할 때 상대 차량을 피할 수 있어야 함(Head-to-Head 대비).
- `algorithms/planning/planning/local_obstacle_planner_node.py`: 상대 차량의
  odometry를 등속도 예측하여 Frenet 스윕 영역으로 매 계획 주기마다 즉시
  반영하는 동적 장애물 트래킹 추가. 마진/탐지거리/속도제한이 접근속도에
  비례해서 커짐 (`dynamic_*` 파라미터).
- `algorithms/control/control/opponent_driver_node.py` (신규): 상대 차량을
  레이싱라인으로 등속 주행시키는 최소 구현(pure-pursuit).
- `algorithms/f1tenth_bringup/launch/autonomy.launch.py`,
  `launch/gym_bridge_launch.py`: `opponent`/`opponent_speed`/
  `opponent_start_offset`, `num_agent` 인자 추가.
- `config/sim.yaml`: `obstacle_width` 0.12→0.20 (정사각형 20x20cm 장애물).
- **미해결로 남긴 이슈**: 상대 차량 본체가 정적 장애물용 스캔 클러스터
  트래커에도 잡혀서, 지나칠 때 0.1~0.2초마다 새 트랙 ID가 생기고 좌우
  판정이 순간적으로 뒤집히는 문제 발견 (뒤에 원시 클러스터 반영/사전감속
  작업으로 완화됨).

### 2026-08-25 10:35 — 정적 장애물 회피 마진 버그 수정
**왜**: `obstacle_seed=42`에서 매번 첫 장애물과 충돌. 이전 세션에서
`obstacle_width`를 0.12→0.20으로 키웠는데 관련 반경/여유값을 안 맞춰서 발생.
- `algorithms/planning/config/params.yaml`: `obstacle_default_radius`
  0.11→0.13, `obstacle_max_radius` 0.12→0.15 (새 정사각형 장애물의 실제
  외접원 반경 ~0.1414m보다 작았음). `vehicle_clearance_radius` 0.17→0.22m
  (실제 차량 반폭 0.155m 기준 여유가 1.5cm뿐이었음). `minimum_required_clearance`
  0.04m 신설.
- `algorithms/planning/planning/local_obstacle_planner_node.py`:
  `candidate_is_safe()`가 `surface_points` 있을 때 반경-원 검사를
  생략하던 것을 항상 같이 검사하도록 수정 (물체가 처음엔 일부만 보여서
  발생). `minimum_required_clearance`를 명시적 통과 기준으로 추가
  (기존엔 0mm 초과면 통과 — 이론상 2mm 여유짜리 경로도 실제로 커맨드됨).

### 2026-08-25 10:57 — 시뮬레이터 CycloneDDS로 전환
**왜**: 실차(f1tenth-onboard)가 CycloneDDS로 바뀌어서, 노트북에서 실차와
같은 ROS 그래프(`ROS_DOMAIN_ID=30`)를 와이파이로 공유해 RViz/진단을 보려면
동일 DDS가 필요함.
- `Dockerfile`: `ros-humble-rmw-cyclonedds-cpp` 추가 (재빌드 필요).
- `docker-compose.yml`: `.env`의 `CYCLONEDDS_NETWORK_INTERFACE`(노트북마다
  다른 와이파이 인터페이스명)를 안 넣으면 명시적으로 실패하도록 처리.
- `.env.example` 신규, `usage.md` 안내 추가.

### 2026-08-25 13:10 — L1 lookahead 하한 상향, 장애물 3랩마다 재배치
**왜**: 2.0m/s에서 코너/회피 시 조향이 계속 좌우로 흔들리는 문제(조향
한계값에 반복적으로 부딪힘) 재현.
- `algorithms/control/control/unicorn_l1_node.py`: `t_clip_min` 0.70→1.00m.
  실측 텔레메트리로 "적응형" L1 거리 공식이 2.0m/s에서는 거의 항상 0.70m
  바닥에 붙어있던 것(=사실상 고정 0.70m)을 확인, 이게 과잉조향의 원인이었음.
- `f1tenth_gym_ros/gym_bridge.py`, `config/sim.yaml`: 장애물이 매 랩마다
  재배치되던 것을 `randomize_obstacles_lap_interval`(기본 3)로 N랩마다
  한 번만 바뀌도록 변경.

### 2026-08-25 13:55 — 장애물 여유값·L1 하한을 속도에 비례하게
**왜**: 2.0m/s에서 검증한 마진/하한이 3.0m/s로 올리자 다시 깨짐(같은
`obstacle_seed=43` 장애물과 충돌). 원인: 추종 오차와 필요 여유가 속도에
비례해서 커지는데, 곡률 기반 동적 속도제한도 고정값 마진도 이걸 반영 안 함.
- `algorithms/planning/planning/local_obstacle_planner_node.py` +
  `config/params.yaml`: `effective_obstacle_margin()`에
  `speed_clearance_gain * max(0, 속도-기준속도)` 항 추가 (baseline=2.0,
  gain=0.15).
- `algorithms/control/control/unicorn_l1_node.py`: `t_clip_min`도 동일하게
  `t_clip_min_speed_gain`(0.4) 비례항 추가.

### 2026-08-25 15:50 — 코너별 횡G 분리, 사전감속, 통과폭 현실화
**왜**: 트랙 전체에 횡G 상수 하나만 쓰면 "급코너에서 안전"과 "완만한
구간에서 빠름"을 동시에 만족 못 함. 5.0m/s에서 반복 재현: 완만한 구간은
문제없는데 급코너 구간에서 충돌.
- `algorithms/control/control/unicorn_l1_node.py`,
  `algorithms/planning/planning/local_obstacle_planner_node.py`: 지점의
  실제 곡률에 따라 `tight_lateral_acceleration`↔`max_lateral_acceleration`
  사이를 보간하는 `curvature_scaled_lateral_limit()` 추가 (트랙 좌표
  하드코딩 없이 곡률만으로 판단).
- `local_obstacle_planner_node.py`: 벽 여유 판정(`minimum_required_clearance`)
  도 장애물 여유처럼 속도에 비례하게 확장. 죽어있던 `aeb_critical_reaction_time`
  파라미터를 실제로 연결해서, 이미 겹친 상태가 확인 프레임 수만큼 지속되면
  즉시 정지하도록 수정. **새로 추가한 사전감속**: 확정된 회피 경로가 없어도
  (탐색 중이거나 미확인 장애물이어도) 남은 거리 기반으로 속도를 연속적으로
  낮추는 로직 신설 (AEB 제동거리 공식과 동일한 형태를 상시 적용) — 경로가
  확정되면 다시 풀림.
- `config/sim.yaml`: 장애물 통과 가능폭(`obstacle_passage_offset/radius`)을
  차량 반폭 수준에서 실전 대회 수준의 여유 있는 폭으로 확대.

### 2026-08-25 17:23 — Head-to-Head 환경 구성
**왜**: 본격적인 Head-to-Head(2대 동시 주행, 정적 장애물 3개, 10랩 시점에
장애물 제거, 20랩 승부) 준비 시작.
- `algorithms/f1tenth_bringup/launch/autonomy.launch.py`: `start_pose`/
  `opponent_start_pose`("x,y,yaw") 오버라이드 신규 — 대회 고정 출발선은
  런치 시점부터 지정해야 함(장애물 배치가 그 시점 위치 기준으로 여유를
  검증하기 때문에, 런치 후에 위치만 옮기면 보호가 안 됨).
- `algorithms/planning/config/params.yaml`: `dynamic_obstacle_radius`
  0.20→0.33m (상대 차량이 우리와 같은 실제 차체 크기인데 작은 소품
  기준값이 적용되고 있었음).
- `config/sim.yaml`: `random_obstacle_count` 2→3.
- `launch/gym_bridge.rviz`: 상대 차량 3D 모델이 안 보이고 라이다 점으로만
  보이던 문제 — `/opp_robot_description` RobotModel 디스플레이 추가.
  `launch/opp_racecar.xacro`: 상대 차량 색상을 진짜 빨강(1,0,0)으로
  (기존엔 주황에 가까웠음).
