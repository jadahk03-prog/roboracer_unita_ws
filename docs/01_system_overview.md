# 01. 시스템 구조: 런치, 노드, 토픽

경로는 저장소 루트 기준입니다. `TT` = `src/stack_master/launch/time_trials.launch.xml`.

## 1. 런치 트리 (time trials)

```
time_trials.launch.xml
├── localization.launch.xml          (localization:=true, teleop:=false로 전달)
│   ├── hardware.launch.xml
│   │   ├── robot_state_publisher    (URDF: albomb_description)
│   │   ├── urg_node                 (Hokuyo → /scan, sensors.yaml)
│   │   ├── vesc_driver_node         (ns /vesc, vesc.yaml)
│   │   ├── ackermann_to_vesc_node   (/vesc/ackermann_cmd → 모터/서보 명령)
│   │   ├── vesc_to_odom_node        (/vesc/odom, TF odom→base_link)
│   │   └── joy_node                 (/joy)
│   ├── map_server + lifecycle_manager  (maps/<map>/<map>.yaml)
│   ├── particle_filter              (pf.yaml → /pf/pose/odom)
│   ├── ekf_localization             (ekf_pf.yaml → /car_state/odom, TF map→odom)
│   ├── raceline_publisher           (global_waypoints.json → /global_waypoints)
│   └── frenet_odom_republisher      (→ /car_state/odom_frenet)
├── sector_tuner                     (maps/<map>/speed_scaling.yaml → /global_waypoints_scaled)
├── ot_interpolator                  (config/car/ot_sectors_time_trials.yaml, n_sectors 0)
├── state_machine                    (state_machine_params.yaml + planners/*.yaml)
├── controller_manager               (controller.yaml)
├── [obstacles] detect               (perception.yaml)
├── [obstacles] tracking             (perception.yaml)
├── [obstacles] spline_node          (perception.yaml, 출력 remap → static_otwpnts)
├── [relocalize] lap_analyser, auto_relocalizer
├── [qual] qual_scheduler, qual_hud
└── simple_mux                       (조이스틱 게이트)
```

주의:
- `time_trials`는 **`base_system.launch.xml`을 포함하지 않습니다**. `base_system`은 별도의 오래된 진입점이며 같이 실행하면 노드 이름이 겹칩니다.
- `use_sim_time:=true`로 time_trials를 실행해도 hardware 드라이버가 뜹니다. 시뮬레이터(`unita_gym_bridge_launch.py`)와 time_trials를 연결해 주는 relay는 현재 없습니다(`/car_state/odom`, `/vesc/*`가 시뮬레이터에 없음).

### 주요 런치 인자 (`TT`:128-176)

| 인자 | 기본값 | 효과 |
|---|---|---|
| `map` | (필수) | `maps/<map>/` 폴더 선택 |
| `obstacles` | true | detect·tracking·spline_node 실행, state_machine `timetrials_only = not obstacles` |
| `localization` | true | localization(+hardware) 포함 |
| `braking` | true | `ackermann_to_vesc` 브레이크 제어 |
| `relocalize` / `relocalize_every_n_laps` | true / 3 | N랩마다 `/initialpose` 자동 재발행 |
| `qual` 계열 | false | 예선용 랩 기반 sector scaling 변경 |
| `joy_max_speed` | 5.0 | 수동 주행 최고속도 |
| `rviz` / `foxglove` | false / false | 시각화 |

### head_to_head와의 차이 (요약)
- `tracking` → `h2h_tracking_node`(같은 노드 이름, 정적/동적 분리 토픽 추가)
- `spline_node` → `h2h_spline_node`(`/tracking/static_obstacles` 사용)
- 추가 노드: `lane_change_planner/change_avoidance_node`(동적 회피), `opp_prediction`, `recovery_node`, `update_waypoints`
- `state_machine` → `h2h_state_machine`(+`h2h_state_machine_params.yaml`), `controller_manager` → `h2h_controller_manager`
- `ot_interpolator`가 **맵의** `ot_sectors.yaml`을 사용

## 2. 노드-토픽 그래프 (time trials, obstacles:=true)

```mermaid
flowchart LR
  subgraph HW[hardware]
    urg[urg_node]
    vescd[vesc_driver]
    v2o[vesc_to_odom]
    a2v[ackermann_to_vesc]
    joy[joy_node]
  end
  subgraph LOC[localization]
    pf[particle_filter]
    ekf[ekf_localization]
    rp[raceline_publisher]
    fo[frenet_odom_republisher]
  end
  subgraph PER[perception]
    det[detect]
    trk[tracking]
  end
  st[sector_tuner]
  oti[ot_interpolator]
  sp[spline_node]
  sm[state_machine]
  cm[controller_manager]
  mux[simple_mux]

  urg -- "/scan" --> pf & det & cm
  vescd -- "/vesc/sensors/imu/raw" --> ekf & pf & v2o
  v2o -- "/vesc/odom" --> ekf & pf & cm
  pf -- "/pf/pose/odom" --> ekf
  ekf -- "/car_state/odom" --> fo & sm & cm
  rp -- "/global_waypoints" --> st & oti & fo & sm & cm & sp
  st -- "/global_waypoints_scaled" --> sm & det & trk & sp & oti
  st -- "/sector_t_clip_min" --> cm
  oti -- "/global_waypoints/overtaking" --> sm
  fo -- "/car_state/odom_frenet" --> sm & cm & sp
  det -- "/detect/raw_obstacles" --> trk
  trk -- "/tracking/obstacles" --> sm & sp
  sp -- "/planner/avoidance/static_otwpnts" --> sm
  sm -- "/behavior_strategy" --> cm
  cm -- "/vesc/high_level/ackermann_cmd" --> mux
  joy -- "/joy" --> mux
  mux -- "/vesc/ackermann_cmd" --> a2v
```

## 3. 핵심 토픽 표

| 토픽 | 타입 | 발행 | 구독 | 비고 |
|---|---|---|---|---|
| `/scan` | LaserScan | urg_node | particle_filter, detect, controller(FTG) | frame `ego_racecar/laser` |
| `/vesc/odom` | Odometry | vesc_to_odom | EKF, PF, controller, ackermann_to_vesc | |
| `/vesc/sensors/imu/raw` | Imu | vesc_driver | EKF, PF, vesc_to_odom, controller(`/imu/data` remap) | |
| `/pf/pose/odom` | Odometry | particle_filter | EKF | TF 브로드캐스트 안 함 |
| `/car_state/odom` | Odometry | EKF | state_machine, controller, frenet_odom_republisher | |
| `/car_state/odom_frenet` | Odometry | frenet_odom_republisher | state_machine, controller, spline_node, lap_analyser | pose.x=s, pose.y=d, twist.x=vs (**레이스라인 기준** Frenet) |
| `/global_waypoints` | WpntArray | raceline_publisher (1 Hz, latched) | 거의 전부 | IQP 레이스라인 원본 속도 |
| `/global_waypoints_scaled` | WpntArray | sector_tuner (2 Hz) | state_machine, detect, tracking, spline_node | 섹터별 `scaling` 적용 속도 |
| `/sector_t_clip_min` | Float32MultiArray | sector_tuner | controller | **모든** 섹터에 `t_clip_min`이 있을 때만 발행 |
| `/global_waypoints/overtaking` | WpntArray | ot_interpolator | state_machine | state_machine은 이 토픽을 받을 때까지 시작 안 함 |
| `/detect/raw_obstacles` | ObstacleArray | detect | tracking | 프레임별 id, 속도 0 |
| `/tracking/obstacles` | ObstacleArray | tracking | state_machine, spline_node | 영구 id, vs/vd, `is_static` |
| `/planner/avoidance/static_otwpnts` | OTWpntArray | spline_node (remap) | state_machine | 정적 회피 경로 |
| `/planner/avoidance/otwpnts` | OTWpntArray | **time trials에서는 없음** | state_machine | 동적 회피 경로 (h2h에서 lane_change) |
| `/behavior_strategy` | BehaviorStrategy | state_machine | controller | `local_wpnts`, `state`, `trailing_targets` |
| `/local_waypoints` | WpntArray | state_machine | (시각화) | |
| `/state_machine` | String | state_machine | – | 현재 상태 문자열 (디버깅용) |
| `/vesc/high_level/ackermann_cmd` | AckermannDriveStamped | controller | simple_mux | |
| `/vesc/ackermann_cmd` | AckermannDriveStamped | simple_mux | ackermann_to_vesc | 최종 차량 명령 |
| `/initialpose` | PoseWithCovarianceStamped | RViz/Foxglove, auto_relocalizer | PF, lap_analyser | |
| `/lap_data` | LapData | lap_analyser | relocalizer, qual_scheduler | |

## 4. TF 트리 (실차, localization)

```
map ──(EKF)──► odom ──(vesc_to_odom)──► ego_racecar/base_link ──(URDF)──► ego_racecar/laser, ego_racecar/imu ...
```
- `detect`는 `map ← ego_racecar/laser`를 **가장 최근 TF**로 조회합니다(스캔 시각이 아님). 0.15 s 이상 차이 나면 경고를 냅니다.
- PF가 수렴하기 전(`/initialpose` 전)에는 `map` 프레임이 없어 detect가 아무것도 못 봅니다.

## 5. 제어 경로와 조이스틱

- `controller_manager`(50 Hz): `/behavior_strategy.local_wpnts`를 따라가는 **L1 pure pursuit**. 상태가 `FTGONLY`이면 Follow-The-Gap으로 전환합니다.
- 속도는 `local_wpnts.vx_mps`에서 옵니다 → 즉 `speed_scaling.yaml` → sector_tuner → state_machine → controller 순서로 전달됩니다.
- `/behavior_strategy`가 `behavior_timeout_sec`(0.5 s)보다 오래되면 정지합니다(L1 경로에서만).
- **simple_mux는 토글 방식**입니다(`simple_mux_node.py:313-355`). 버튼을 *누르는 순간* 모드가 바뀌고 떼도 유지됩니다.
  - **RB** → 자율주행, **LB** → 수동, **B** → 정지(0 명령), 같은 버튼 다시 → 정지
  - 첫 버튼 입력 전에는 **아무것도 발행하지 않습니다**(0 명령이 아님).
  - 명령이 0.2 s 이상 오래되면 0으로 대체합니다.
  - `TT` 주석의 "버튼을 누르고 있어야 한다"는 설명은 현재 코드와 다릅니다.

## 6. 맵 폴더 (`src/stack_master/maps/<map>/`)

| 파일 | 만드는 곳 | 쓰는 곳 |
|---|---|---|
| `<map>.png`, `<map>.yaml` | mapping (`/finish_mapping`) | map_server, **detect(grid 모드, 반드시 png)** |
| `centerline.csv`, `track_meta.yaml` | raceline_generator | raceline_generator 재실행 시 |
| `global_waypoints.json` | raceline_generator | raceline_publisher |
| `speed_scaling.yaml` | raceline_generator / sector_slicer | sector_tuner, **state_machine이 직접 읽음**(only_FTG 구간) |
| `ot_sectors.yaml` | ot_sector_slicer | head_to_head만 (time_trials는 `ot_sectors_time_trials.yaml` 사용) |

- `speed_scaling.yaml`의 섹터 경계는 **웨이포인트 인덱스**입니다. 레이스라인을 다른 시작 자세로 다시 만들면 모든 경계가 밀립니다.
- 웨이포인트 간격 0.1 m가 state_machine에 하드코딩되어 있습니다(`state_machine_node.py:177`).
