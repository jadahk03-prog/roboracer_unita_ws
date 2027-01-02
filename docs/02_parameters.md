# 02. 파라미터 지도

## 1. 어떤 파일이 어떤 노드에 들어가나

| 파일 | 노드 | 비고 |
|---|---|---|
| `src/stack_master/config/car/perception.yaml` | `detect`, `tracking`, `spline_node` | **세 노드가 한 파일을 공유**합니다. 노드 이름 키(`detect:`, `tracking:`, `spline_node:`)가 다르면 조용히 코드 기본값이 쓰입니다 |
| `src/stack_master/config/car/state_machine_params.yaml` | `state_machine` | 최상위 파라미터 |
| `src/state_machine/config/planners/*.yaml` | `state_machine` | `<planner>.<key>`로 선언 (global_tracking, static_avoidance_planner, dynamic_avoidance_planner, recovery_planner, start_planner) |
| `src/stack_master/config/car/controller.yaml` | `controller_manager` | L1, 트레일링, FTG |
| `src/stack_master/maps/<map>/speed_scaling.yaml` | `sector_tuner` (+state_machine이 파일 직접 읽음) | 섹터별 `scaling`, `t_clip_min`, `only_FTG` |
| `src/stack_master/config/car/ot_sectors_time_trials.yaml` | `ot_interpolator` | `n_sectors: 0` → time trials에서 추월 섹터 없음 |
| `src/stack_master/config/car/pf.yaml` | `particle_filter` | |
| `src/stack_master/config/car/ekf_pf.yaml` | `ekf_localization` | (`config/common/ekf.yaml`은 실차에서 안 씀) |
| `src/stack_master/config/car/vesc.yaml`, `sensors.yaml`, `joy_teleop.yaml` | 하드웨어 | |
| `src/stack_master/config/car/h2h_*.yaml` | head-to-head 전용 오버레이 | |

`--symlink-install` 빌드라면 yaml을 고친 뒤 **다시 launch만 하면 반영**됩니다(재빌드 불필요).

## 2. 실시간 튜닝 (`ros2 param set`)

| 노드 | 실시간 반영 | 반영 안 됨 (재시작 필요) |
|---|---|---|
| detect | 클러스터/크기/FOV/`max_detect_d_m`/`filter_kernel_size` | `rate_detect`, `on_track_mode`, `map` (**set은 성공으로 응답하지만 무시됨**) |
| tracking | 전부 (매 콜백마다 `get_parameter`) | – |
| spline_node | 전부 | `rate_hz` |
| state_machine | 최상위 대부분 + `static_avoidance_planner.lateral_width_m` 같은 점 표기 키 | `start_planner.*`, `rate` 변경 시 FTG/TTL 틱 수 불일치 |
| controller_manager | L1, FTG 파라미터 | `wheelbase`, `wheelbase_front`, `wheelbase_rear`, `steer_max`, `behavior_timeout_sec` |
| simple_mux | `limiter_enabled`, `limiter_max_accel`, `limiter_max_jerk`, `limiter_max_decel` | 나머지 |
| sector_tuner | `SectorN.scaling`, `SectorN.t_clip_min`, `SectorN.only_FTG` | |

예시:
```bash
ros2 param set /state_machine static_avoidance_planner.lateral_width_m 0.10
ros2 param set /spline_node evasion_distance 0.30
ros2 param set /sector_tuner Sector1.scaling 0.8
```

## 3. 노드별 주요 파라미터 (현재 값)

### detect (`perception.yaml`)
| 파라미터 | 값 | 코드 기본값 | 의미 |
|---|---|---|---|
| `rate_detect` | 20 Hz | 20 | 검출 주기. tracking의 프레임 기반 값들(`max_missed_frames` 등)의 시간 기준 |
| `on_track_mode` | grid | grid | `grid`: 맵 png 침식 후 free 셀 안의 점만 사용 / `frenet`: 레이스라인 d 범위 사용 |
| `filter_kernel_size` | 10 px | 2 | grid 모드 침식 커널 (벽에서 약 k/2 px 안쪽 제거) |
| `boundaries_inflation` | 0.15 m | 0.10 | **frenet 모드에서만** 유효 |
| `detect_fov_deg` | 220° | 360 | 라이다 사용 각도 |
| `max_viewing_distance` | 9.0 m | 9.0 | 최대 거리 |
| `min_size_n` | 8 | 4 | 클러스터 최소 점 수 |
| `min_size_m` / `max_size_m` | 0.20 / 0.60 m | 같음 | 박스 축별 최소(바닥값)/최대(초과 시 제거) |
| `max_detect_d_m` | 0.90 m | 0.90 | 장애물 중심의 \|d\| 상한 (= spline `trajectory_threshold` 0.6 + `max_size_m`/2) |
| `lambda_deg`, `sigma`, `new_cluster_threshold_m` | 10°, 0.03, 0.40 m | 같음 | adaptive breakpoint 클러스터링 |

### tracking (`perception.yaml`)
| 파라미터 | 값 | 코드 기본값 | 의미 |
|---|---|---|---|
| `association_distance` | 0.8 m | 0.8 | (Δs, Δd) 최근접 매칭 게이트 |
| `max_missed_frames` | 40 (=2 s) | 8 | 이 이상 못 보면 트랙 삭제 |
| `velocity_smoothing` | 0.65 | 0.65 | 속도 EMA 가중치(이전 값) |
| `static_speed_threshold` | 0.15 m/s | 0.15 | **정적 판정 속도** |
| `static_min_samples` | 6 | 6 | 정적 판정 최소 샘플 수 |
| `static_position_samples` | 10 | 10 | 정적 장애물 위치 median 윈도우 |
| `extent_max_m` / `extent_decay_mps` | 0.50 / 0.05 | 같음 | 크기 상한 / 크기 감쇠 |
| `publish_static` | true | true | false면 정적 트랙 미발행 |

### spline_node (정적 회피, `perception.yaml`의 `spline_node:` 블록)
[03_obstacle_avoidance.md](03_obstacle_avoidance.md#3-정적-장애물-회피) 참고.

### state_machine (`state_machine_params.yaml`)
| 파라미터 | 값 | 코드 기본값 | 의미 |
|---|---|---|---|
| `rate` | 50 Hz | 80 | 루프 주기 |
| `ot_planner` | lane_change | lane_change | 어떤 회피 토픽을 구독할지 |
| `gb_ego_width_m` | 0.28 m | 0.4 | 차폭. 모든 free 체크에서 /2 만큼 뺌 |
| `interest_horizon_m` | 20 m | 20 | 이 거리 안의 장애물만 고려 |
| `gb_horizon_m` | 15 m | 15 | OVERTAKE 유지 판단 거리 |
| `static_overtake_max_speed_mps` | 10.0 | 3.0 | 정적 회피 진입 속도 상한 (사실상 꺼짐) |
| `static_overtake_better_by_m` | 0.05 m | 0.05 | 회피 경로가 레이스라인보다 이만큼 여유 있어야 채택 |
| `overtaking_ttl_sec` | 1.0 s | 3.0 | 장애물이 사라진 후 OVERTAKE 유지 시간 |
| `ftg_active` / `ftg_speed_mps` / `ftg_timer_sec` | true / 0.5 / 3.0 | false / 0.5 / 3.0 | TRAILING 중 0.5 m/s 미만 3 s → FTGONLY |
| `force_RACELINE` | false | false | 강제 레이스라인 |

사용되지 않는 파라미터(값을 바꿔도 효과 없음): `overtaking_horizon_m`, `emergency_break_horizon`, `lateral_width_ot_m`, `splini_hyst_timer_sec`, `splini_ttl`, `pred_splini_ttl`.

### state_machine 플래너별 (`src/state_machine/config/planners/`)
| 키 | global_tracking | static_avoidance | dynamic_avoidance | 의미 |
|---|---|---|---|---|
| `lateral_width_m` | 0.16 | **0.14** | 0.2 | free 체크에 요구되는 추가 여유 |
| `free_scaling_reference_distance_m` | 1 | 2.0 | 2.0 | 요구 여유 = lateral_width × clip(거리/ref, 0, 1) |
| `max_horizon` | 20 | 10 | 10 | 이 거리 이상 장애물 무시 |
| `latest_threshold` | 0.1 s | 1.0 s | 0.25 s | 경로 최대 나이 |
| `on_spline_front_horizon_thres_m` | 0.5 | 0.5 | 2.0 | 경로 끝이 차보다 이만큼 앞에 있어야 함 |
| `on_spline_min_dist_thres_m` | 0.5 | 1.5 | 0.5 | 차가 경로에서 이 거리 안에 있어야 함 |
| `hyst_timer_sec` / `killing_timer_sec` | 4 / 10 | 4 / 10 | 6 / 10 | 캐시 경로 유지/폐기 |
| `vel_planner_safety_factor` | – | 0.6 | – | 회피 경로 속도 프로파일 안전계수 |
| `max_speed_mps` | – | 2.0 | – | 회피 경로 속도 상한 |

### controller_manager (`controller.yaml`, 주요 값)
| 파라미터 | 값 | 의미 |
|---|---|---|
| `t_clip_min` / `t_clip_max` | 1.2 / 8.0 m | L1 거리 하한/상한 (맵 섹터에 `t_clip_min`이 있으면 그쪽 우선) |
| `m_l1`, `q_l1` | 0.67, 0.0 | L1 = m·v + q − curvature_factor·κ·v² |
| `curvature_factor` | 0.145 | 곡률에 따른 L1 감소 |
| `steer_max` | 0.2954 rad | 최종 조향 제한 |
| `wheelbase` | 0.324 m | |
| `wheelbase_front` / `wheelbase_rear` | 0.1786 / 0.1454 m | 앞/뒤 축에서 무게중심까지 거리. `calc_future_position()`만 씀. 합이 `wheelbase`와 1 mm 넘게 다르거나 줄이 없으면 경고 후 예전 비율(52/48)로 돌아감 |
| `KP` / `KI` / `KD` | 0.8 / 0 / 0.05 | 헤딩 PID |
| `AEB_thres` | 0.5 m | 로컬 경로에서 이만큼 벗어나면 **2.0 m/s로 감속**(정지 아님) |
| `trailing_gap`, `trailing_vel_gain` | 2.5 m, 0.25 | 목표 간격 = gain·v + gap |
| `trailing_p_gain` / `trailing_d_gain` | 1.35 / 1.0 | 트레일링 속도 PID |
| `blind_trailing_speed` | 1.5 m/s | 대상이 안 보일 때 하한 |
| `ftg_max_speed` / `ftg_max_steer` | 1.5 m/s / 0.4 rad | FTG 모드 (0.4는 `steer_max`보다 큼) |
| `behavior_timeout_sec` | 0.5 s | 상태머신 메시지가 끊기면 정지 |

### simple_mux 명령 리미터 (`command_limiter.yaml`, 기본 꺼짐)
| 파라미터 | 값 | 의미 |
|---|---|---|
| `limiter_enabled` | false | 꺼져 있으면 명령이 그대로 통과 |
| `limiter_max_accel` | 0.0 m/s² | 속도 명령의 상승 한도. 0 = 제한 없음 |
| `limiter_max_jerk` | 0.0 m/s³ | 상승률의 변화 한도. 0 = 제한 없음 |
| `limiter_max_decel` | 0.0 m/s² | 일반 감속의 한도. 0 = 제한 없음 |

자율주행 명령에만 적용됩니다. 정지 명령(0), estop, watchdog, 조이스틱은 늦추지 않습니다. 원본은 `/vesc/high_level/ackermann_cmd`, 적용 후는 `/vesc/ackermann_cmd`에서 비교합니다.

⚠️ `save_params: true`로 설정하면 `controller.yaml`을 `yaml.dump`로 덮어써 **주석이 전부 사라집니다**.
