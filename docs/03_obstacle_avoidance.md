# 03. 정적 / 동적 장애물 회피

> **결론 먼저**
> - time trials(`obstacles:=true`)에서 실제로 동작하는 회피는 **정적 회피(spline_node) 하나**입니다.
> - **동적 회피 경로를 만드는 노드는 time trials에서 실행되지 않습니다.** 움직이는 장애물은 TRAILING(따라가기)으로 처리되고, spline_node가 경로를 만들면 그 경로로 피해 갑니다.
> - 정적 회피는 "경로는 만들지만 잘 채택되지 않는" 문제가 있습니다. 원인은 [4절](#4-정적-회피가-잘-채택되지-않는-이유)에 정리했습니다.

## 1. 전체 흐름

```mermaid
flowchart TD
  scan["/scan"] --> det["detect<br/>(클러스터링 + L-shape 박스)"]
  det -- "/detect/raw_obstacles<br/>(프레임별 id, 속도 0)" --> trk["tracking<br/>(id 유지, vs/vd, is_static)"]
  trk -- "/tracking/obstacles" --> sp["spline_node<br/>(정적 회피 경로)"]
  trk -- "/tracking/obstacles" --> sm["state_machine"]
  sp -- "/planner/avoidance/static_otwpnts" --> sm
  dyn["(동적 회피 플래너)<br/>time trials에서 미실행"] -. "/planner/avoidance/otwpnts" .-> sm
  sm -- "/behavior_strategy<br/>(local_wpnts, state, trailing_targets)" --> cm["controller_manager"]
```

공통 입력: `/car_state/odom_frenet`(차의 s, d, vs), `/global_waypoints_scaled`(레이스라인과 트랙 폭 d_left/d_right).

## 2. 장애물 인지 (공통)

### detect (`src/perception/src/detect.cpp`)
1. `/scan`에서 FOV(±110°)와 거리(≤9 m) 안의 빔만 남기고 map 좌표로 변환합니다.
2. **트랙 안 점만 남깁니다**: grid 모드에서는 맵 png를 `filter_kernel_size`(10 px)로 침식한 free 영역 안의 점만 사용합니다. 맵을 만들 때 트랙 위에 있던 물체는 보이지 않습니다.
3. adaptive breakpoint로 클러스터링하고, 점이 `min_size_n`(8)개 미만인 클러스터는 버립니다.
4. L-shape 박스를 맞춘 뒤 `max_size_m`(0.6 m)를 넘으면 버리고, 각 축을 `min_size_m`(0.2 m)로 바닥값 처리합니다.
5. 중심의 |d| > `max_detect_d_m`(0.9 m)이면 버립니다.
6. 발행 필드: `s_start/s_end`, `s_center/d_center`, **`d_left/d_right`는 폭이 아니라 장애물 좌우 경계의 절대 d 값**입니다. `vs=vd=0`, `is_static=false`.

### tracking (`src/perception/perception/tracking_node.py`)
- 최근접 매칭(`association_distance` 0.8 m)으로 id를 유지합니다. `max_missed_frames`(40 = 2 s) 동안 못 보면 삭제합니다.
- 속도: Δs/Δt, Δd/Δt에 EMA(`velocity_smoothing` 0.65)를 적용합니다.
- **정적/동적 판정** (`tracking_node.py:216-218`):
  ```
  is_static = (샘플 수 ≥ static_min_samples(6)) AND (hypot(vs, vd) < static_speed_threshold(0.15 m/s))
  ```
  - 매 프레임 다시 계산합니다. **히스테리시스가 없어서** 0.15 m/s 근처에서 깜빡일 수 있습니다(h2h 트래커에는 히스테리시스가 있음).
  - 새 트랙은 처음 5프레임(약 0.25 s) 동안 항상 동적으로 나갑니다.
- 정적이면 위치를 최근 10개 샘플의 median으로 고정하고, 크기는 `extent_max_m`(0.5 m)로 제한합니다.

| 인지 단계 핵심 파라미터 | 파일 | 값 |
|---|---|---|
| `detect.filter_kernel_size` | perception.yaml | 10 px |
| `detect.max_detect_d_m` | perception.yaml | 0.90 m |
| `detect.min_size_n` / `min_size_m` / `max_size_m` | perception.yaml | 8 / 0.20 / 0.60 |
| `tracking.static_speed_threshold` | perception.yaml | 0.15 m/s |
| `tracking.static_min_samples` | perception.yaml | 6 |
| `tracking.max_missed_frames` | perception.yaml | 40 |

## 3. 정적 장애물 회피

### 3.1 spline_node가 경로를 만드는 과정 (`src/planner/spline/spline/spline_node.py`, 20 Hz)

| 단계 | 내용 | 사용 파라미터 (`perception.yaml` → `spline_node`) |
|---|---|---|
| ① 범위 | 차 앞 s 기준으로 `lookahead` 안의 장애물 | `lookahead` 10 m |
| ② 후보 | d_center가 차~레이스라인 띠에서 가까운 것 | `trajectory_threshold` 0.6 m |
| ③ 막힘 판정 | 레이스라인과 장애물 가장자리 간격 < 0.30이면 "막힘". 막힌 게 없으면 경로 없음 | `raceline_clearance_m` 0.30 |
| ④ 코리도 | 첫 막힘 장애물부터 가까운 장애물들을 묶음 | `corridor_link_gap_m` 8.0, `corridor_link_d_tol_m` 0.30, `corridor_max_len_m` 8.0 |
| ⑤ 횡방향 목표 | 왼쪽: max(d_left)+0.30, 오른쪽: min(d_right)−0.30 | `evasion_distance` 0.30 |
| ⑥ 복귀 구간 | 다음 장애물 앞에서 레이스라인으로 복귀 | `retreat_clearance_m` 0.5, `retreat_floor_m` 1.0, `retreat_scale` 1.4 |
| ⑦ 측면 거부 | 코리도에 안 묶인 장애물과 경로 중심 간격 < 0.20이면 그쪽 거부 | `min_path_clearance_m` 0.20 |
| ⑧ 방향 선택 | 트랙 경계 여유 ≥ 0.19인 쪽, 여유 큰 쪽(이전 방향에 0.1 히스테리시스) | `boundary_margin` 0.19, `side_hysteresis_m` 0.1 |
| ⑨ 접근 단축 | 경로가 트랙을 벗어나면 접근 구간을 줄임(최소 1.2 m) | `approach_floor_m` 1.2 |
| ⑩ 출력 | 0.1 m 간격 샘플, 실패 시 마지막 경로를 1.0 s 동안 재발행 | `spline_resolution` 0.10, `path_hold_s` 1.0 |

spline_node는 `is_static`을 **보지 않습니다**. 움직이는 장애물도 현재 위치 기준으로 경로를 만듭니다.

### 3.2 state_machine이 경로를 채택하는 조건 (`state_machine_node.py:1523-1554`)

RACELINE / TRAILING 상태에서 아래 네 가지가 **모두** 참이면 OVERTAKE로 전환합니다(상태 문자열은 동적과 같은 `OVERTAKE`).

| 조건 | 내용 | 파라미터 |
|---|---|---|
| `slow_enough` | 현재 속도 < 상한 | `static_overtake_max_speed_mps` 10.0 (사실상 항상 참) |
| `closing` | `cur_vs − obs.vs > −0.5` (가까워지는 중) | 하드코딩 |
| `have_path` | 경로가 있고 1.0 s 이내, 경로 끝이 0.5 m 이상 앞, 차가 경로에서 1.5 m 이내 | `static_avoidance_planner.latest_threshold` 1.0, `on_spline_*` |
| `worth_driving` | 경로가 free이면 채택. 아니면 레이스라인도 막혀 있고 회피 경로가 0.05 m 이상 나을 때만 채택 | `static_overtake_better_by_m` 0.05, `static_overtake_min_clearance_m` 0.0 |

**path_free 판정** (`_check_free_frenet`, `state_machine_node.py:1108-1316`):
```
free_dist = (경로 d와 장애물 [d_right, d_left] 사이 거리) − gb_ego_width_m / 2
요구 여유  = lateral_width_m × clip(장애물까지 거리 / free_scaling_reference_distance_m, 0, 1)
free_dist < 요구 여유 이면 막힘
```
현재 값(static_avoidance_planner: `lateral_width_m` 0.14, ref 2.0 / `gb_ego_width_m` 0.28)에서는 **경로가 장애물 가장자리로부터 0.28 m 이상** 떨어져 있어야 통과합니다.

OVERTAKE 유지: 경로가 계속 유효하고(`hyst_timer_sec` 4 s 동안 캐시 유지, 10 s 후 폐기) 15 m(`gb_horizon_m`) 안에 장애물이 있으면 유지합니다. 장애물이 사라진 뒤에도 `overtaking_ttl_sec`(1.0 s) 동안 유지합니다.

### 3.3 정적 회피 디버깅에 볼 토픽

| 토픽 | 확인할 것 |
|---|---|
| `/tracking/obstacles` | 장애물 s/d, `is_static`, d_left/d_right |
| `/tracking/static_dynamic_marker_pub` | RViz에서 초록=정적, 빨강=동적 |
| `/planner/avoidance/static_otwpnts` | 경로가 실제로 나오는지 |
| `/planner/avoidance/markers` | 경로 시각화 |
| `/state_machine` | RACELINE / TRAILING / OVERTAKE / FTGONLY |
| `/state_machine/debug` | free 판정 근거(JSON) |
| 로그 `static avoidance refused: ...` | 어떤 조건에서 거부되었는지 |

## 4. 정적 회피가 잘 채택되지 않는 이유

README의 "Static avoidance plans but rarely commits" 현상은 코드상 다음 두 가지로 설명됩니다.

1. **여유가 2 cm뿐입니다.** spline_node는 장애물 가장자리 + `evasion_distance` **0.30 m**에 경로를 놓습니다. 그런데 state_machine은 `gb_ego_width_m/2 + lateral_width_m` = 0.14 + 0.14 = **0.28 m**를 요구합니다. 장애물 경계가 프레임마다 2 cm만 흔들려도, 또는 1 s 전 경로를 현재 장애물 위치로 다시 검사할 때 거부될 수 있습니다.
2. **플래너와 상태머신의 기준이 다릅니다.** 코리도에 묶이지 않은 장애물에 대해 spline_node는 0.20 m(`min_path_clearance_m`) 간격이면 경로를 발행합니다. 하지만 state_machine은 0.28 m를 요구합니다. 그래서 **0.20 ~ 0.28 m 간격의 경로는 만들어지지만 항상 거부됩니다.**

추가로, 거부 로그는 `path_free`만 출력하고 `worth_driving` 판정 결과는 보여주지 않습니다. 또 `static_avoidance_planner.yaml` 주석은 아직 0.05 / 0.02 값을 설명하고 있어 실제 값(0.14)과 다릅니다.

조정 방향(검증 필요):
- `static_avoidance_planner.lateral_width_m`을 낮추거나 `evasion_distance`를 키워 둘의 차이를 넓힙니다.
- `min_path_clearance_m`을 `gb_ego_width_m/2 + static lateral_width_m`(0.28) 이상으로 맞춥니다.

## 5. 동적 장애물 회피

### 5.1 time trials에서의 실제 동작
- `/planner/avoidance/otwpnts`를 발행하는 노드가 없습니다. `spline_planner/dynamic_avoidance_node`는 **어느 런치 파일에서도 실행되지 않습니다.**
- 동적 OVERTAKE 진입에 필요한 `_check_ot_sector`는 `ot_sectors_time_trials.yaml`의 `n_sectors: 0` 때문에 항상 false입니다.
- 그래서 움직이는 장애물이 레이스라인을 막으면 다음 순서로 처리됩니다.
  1. **TRAILING**: 컨트롤러가 트레일링 PID로 속도를 맞춥니다. 목표 간격은 `trailing_vel_gain·v + trailing_gap` = 0.25·v + 2.5 m입니다.
  2. spline_node가 정적 회피 경로를 만들면 3.2절의 조건으로 **OVERTAKE**(정적 경로)를 시도합니다.
  3. 0.5 m/s 미만으로 3 s 이상 갇혀 있으면 **FTGONLY**(Follow-The-Gap)로 전환합니다.
- 예측(`/opponent_prediction/obstacles_pred`)이 없으므로 동적 장애물도 현재 박스 위치로 free 판정합니다(`dyn/nopred` 분기).

### 5.2 동적 회피에 관여하는 토픽·파라미터

| 구분 | 이름 | 값 / 위치 |
|---|---|---|
| 토픽 | `/tracking/obstacles` (`vs`, `vd`, `is_static`) | tracking |
| 토픽 | `/behavior_strategy.trailing_targets` | state_machine → controller |
| 토픽 | `/planner/avoidance/otwpnts` | time trials: 발행자 없음 / h2h: lane_change_planner |
| 토픽 | `/ot_section_check`, `/ot_preferred_side` | state_machine (추월 허용 구간 여부) |
| 상태머신 | `overtake_min_closing_mps` | 2.5 m/s (예측이 있을 때 TTC 계산) |
| 상태머신 | `dynamic_avoidance_planner.*` | lateral_width 0.2, latest 0.25 s, hyst 6 s |
| 상태머신 | `ftg_active`, `ftg_speed_mps`, `ftg_timer_sec` | true, 0.5, 3.0 |
| 컨트롤러 | `trailing_gap`, `trailing_vel_gain`, `trailing_p/i/d_gain` | 2.5, 0.25, 1.35/0/1.0 |
| 컨트롤러 | `blind_trailing_speed` | 1.5 m/s |
| 인지 | `static_speed_threshold`, `velocity_smoothing` | 0.15 m/s, 0.65 |
| 섹터 | `ot_sectors_time_trials.yaml: n_sectors` | 0 (추월 구간 없음) |

### 5.3 동적 회피를 켜려면 (참고)
state_machine 로직상 동적 OVERTAKE 진입에는 아래 네 가지가 모두 필요합니다.
1. 현재 s가 `ot_flag: true`인 추월 섹터 안에 있어야 합니다. 맵의 `ot_sectors.yaml`을 쓰거나 time trials 파일에 섹터를 추가합니다.
2. 가까워지는 중이어야 합니다(`cur_vs − obs.vs > −0.5`).
3. `/planner/avoidance/otwpnts` 경로가 0.25 s 이내여야 합니다.
4. 그 경로가 free여야 합니다.

`dynamic_avoidance_node`는 속도를 고려하지 않고 현재 위치만 피하는 단순 스플라인이며, `require_overtaking_permission` 기본값이 False입니다. 또 spline_node와 **같은 토픽 이름**을 쓰므로 remap 없이 같이 띄우면 안 됩니다. head-to-head는 `lane_change_planner/change_avoidance_node` + `opp_prediction` 조합을 사용합니다.

## 6. 상태 전이 요약 (`src/state_machine/state_machine/state_transitions.py`)

```mermaid
stateDiagram-v2
  RACELINE --> TRAILING: 장애물이 레이스라인을 막음, 회피 불가
  RACELINE --> OVERTAKE: 회피 경로 채택 (정적 or 동적)
  TRAILING --> OVERTAKE: 회피 경로 채택
  TRAILING --> FTGONLY: vs < 0.5 m/s 가 3 s 지속
  TRAILING --> RACELINE: 장애물 없음 & |d| < 0.05
  OVERTAKE --> RACELINE: 경로 무효 & TTL(1 s) 경과
  FTGONLY --> RACELINE: 레이스라인 근처 & free
  FTGONLY --> OVERTAKE: 회피 경로 채택
```

- RACELINE 상태에서 "레이스라인 근처"는 |d| < `gb_ego_width_m`(0.28)이고, 다른 상태에서는 |d| < 0.05입니다.
- `speed_scaling.yaml`의 `only_FTG: true` 섹터에서는 상태와 관계없이 FTGONLY입니다.
- time trials에서 RECOVERY와 START는 발행자가 없어 도달하지 않습니다(`recovery_planner.enabled: false`).
