# 04. 서로 맞물린 파라미터와 알려진 문제

## 1. 같이 바꿔야 하는 값

### 1.1 "레이스라인을 벗어날 거리" (README의 "One distance, three names")

| 이름 | 파일 | 현재 값 |
|---|---|---|
| `spline_node.raceline_clearance_m` | `config/car/perception.yaml:246` | 0.30 |
| `spline_node.evasion_distance` | `config/car/perception.yaml:378` | 0.30 |
| `gb_ego_width_m/2 + global_tracking.lateral_width_m` | `state_machine_params.yaml:46` + `planners/global_tracking.yaml:26` | 0.14 + 0.16 = 0.30 ✓ |

현재는 세 값이 일치합니다. 하나만 바꾸면 차가 피할 수 있는 장애물 뒤에서 따라가기만 할 수 있습니다.

### 1.2 정적 회피 채택 여유 (숨은 4·5번째 값)

| 관계 | 값 | 영향 |
|---|---|---|
| `evasion_distance` vs `gb_ego_width_m/2 + static_avoidance_planner.lateral_width_m` | 0.30 vs 0.28 | 여유 2 cm, 채택 불안정 |
| `min_path_clearance_m` vs 위 0.28 | 0.20 vs 0.28 | 플래너가 만든 경로를 상태머신이 거부 |
| `boundary_margin` | 0.19 | 차 반폭(0.14) 이상이어야 함 |
| `spline_node.lookahead` vs `interest_horizon_m` | 10 vs 20 m | 10~20 m 구간에서는 경로 없이 TRAILING이 먼저 시작될 수 있음 |
| `path_hold_s` vs `static_avoidance_planner.latest_threshold` | 1.0 vs 1.0 s | 1 s 된 경로가 현재 장애물 위치로 재검사됨 |

### 1.3 인지 ↔ 플래너
- `detect.max_detect_d_m`(0.9) = `spline_node.trajectory_threshold`(0.6) + `detect.max_size_m`/2(0.3)
- tracking의 프레임 기반 값은 `rate_detect`(20 Hz)에 묶여 있습니다: `max_missed_frames` 40 = 2 s, `static_position_samples` 10 = 0.5 s

### 1.4 차량 / 제어
| 값 | 위치 |
|---|---|
| wheelbase 0.324 | `controller.yaml`, `vesc.yaml`, URDF `albomb_core.xacro` |
| 조향 한계 0.2954 | `controller.yaml steer_max`, `TT`·`head_to_head`의 `joy_max_steer`, `joy_teleop.yaml` (vesc.yaml 서보 값에서 유도) |
| 라이다 오프셋 0.259 | URDF, `ftg_laser_offset_x` (시뮬레이터 `sim.yaml`은 0.275) |
| 웨이포인트 간격 0.1 m | state_machine 하드코딩(`state_machine_node.py:177`) ↔ 레이스라인 생성 간격 |
| 속도 상한 8 m/s | `vesc.yaml speed_max` 35400 erpm ÷ 4425 — map_win2 레이스라인(×0.9)은 최대 약 10.4 m/s 요구 |
| `t_clip_min` | `controller.yaml`(fallback), 맵 `speed_scaling.yaml`(섹터별 우선), `qual_scheduler`(덮어씀) |

## 2. 코드상 버그 / 주의점

| # | 위치 | 내용 |
|---|---|---|
| 1 | `state_machine_node.py:895-901` | `_check_close_to_raceline_heading(threshold_deg)`가 인자가 있으면 헤딩이 아니라 `|cur_d| < deg2rad(20)`(0.349)를 비교합니다. 결과적으로 RACELINE 외 상태의 "레이스라인 근처" 판정은 \|d\| < 0.05만 보고, 헤딩은 확인하지 않습니다 |
| 2 | `state_machine_node.py:960` | `_check_getting_closer`가 가장 가까운 장애물이 아니라 tracker 순서상 첫 장애물을 사용합니다 |
| 3 | `tracking_node.py:216` | `is_static`에 히스테리시스가 없습니다. 주석에는 "latched"라고 되어 있지만 실제로는 고정되지 않습니다 |
| 4 | `Controller.py:258-266` | "AEB"가 경로 이탈 시 정지하지 않고 2.0 m/s로 설정합니다 |
| 5 | `detect.cpp` `dynParamCb` | `rate_detect`, `on_track_mode` 변경 요청에 성공으로 응답하지만 실제로는 무시합니다 |
| 6 | `state_machine_params.py` | `rate`를 실시간으로 바꾸면 `node.rate_hz`가 갱신되지 않아, FTG 타이머와 OVERTAKE TTL의 틱 수가 이전 rate 기준으로 남습니다 |
| 7 | `state_machine` | `use_force_trailing`이 초기화(반전 적용)와 콜백(그대로 적용)에서 다르게 처리됩니다 |
| 8 | `controller_manager.py:376-396` | `save_params`가 `controller.yaml`의 주석을 모두 지웁니다 |
| 9 | `simple_mux_node.py:202-213` | `_clip()`이 호출되지 않아, 런치에서 넘기는 서보 파라미터가 효과가 없습니다 |
| 10 | `ekf_pf.yaml` | 자이로가 `/vesc/odom`과 `imu0` 두 경로로 중복 융합될 가능성이 있습니다(추정) |
| 11 | `sector_tuner.py:274-276` | 시작 직후 한 틱 동안 속도가 두 번 스케일될 수 있습니다. 또 시작 시 `scaling`은 `global_limit`로 clip되지 않습니다 |
| 12 | `auto_relocalizer` | 재초기화 위치를 레이스라인 위(d=0)로 잡기 때문에, 옆으로 벗어나 있던 차는 그만큼 오차를 안고 재초기화됩니다 |

## 3. 실제 코드와 다른 주석·문서

- `static_avoidance_planner.yaml` 3-19행: `lateral_width_m` 0.05 / 0.02를 설명하지만 실제 값은 **0.14**입니다
- `perception.yaml` 222-225, 358-376행: 오래된 floor 값을 가정하고 있습니다
- `global_tracking.yaml` 21-25행: h2h에서 0.10으로 덮어쓴다고 되어 있지만 실제로는 덮어쓰지 않습니다
- `state_machine_params.yaml`: `static_overtake_max_speed_mps` 주석은 6.0, 값은 10.0, 코드 기본값은 3.0입니다. `TT` 주석은 "3 m/s 미만"이라고 되어 있습니다
- `time_trials.launch.xml` 100-110행: 조이스틱 버튼을 "누르고 있어야" 한다고 되어 있지만 실제 동작은 토글입니다
- `time_trials.launch.xml` 65-66행: qual 수치가 실제 인자 기본값과 다릅니다
- `controller.yaml`: `ftg_use_map`이 "OFF"라고 되어 있지만 실제 값은 true입니다. FOV 설명 "±45°"는 실제로 ±40°입니다
- `base_system.launch.xml`, `hardware.launch.xml` 헤더 설명이 오래되었습니다
- `spline_node.py:254`: latest_threshold를 0.25 s로 언급하지만 실제 값은 1.0 s입니다

## 4. 사용되지 않는 것

- 파라미터: `overtaking_horizon_m`, `emergency_break_horizon`, `lateral_width_ot_m`, `splini_hyst_timer_sec`, `splini_ttl`, `pred_splini_ttl`, 플래너 yaml의 `is_closed`
- 노드: `spline_planner/dynamic_avoidance_node`(런치 없음), `opponent_publisher`(`/tracking/obstacles`가 아닌 `/perception/obstacles`로 발행)
- time trials에서 도달하지 않는 상태: RECOVERY, START, ATTACK
