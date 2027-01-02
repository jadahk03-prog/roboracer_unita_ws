# 차량 동역학 분석 도구

주행 bag에서 가속·제동·횡방향 성능과 피칭에 따른 LiDAR 벽 유실을 계산하고,
`ax_max_machines.csv`, `b_ax_max_machines.csv`, `ggv.csv` 후보를 만듭니다.

- 읽기만 합니다. ROS 토픽을 발행하지 않고 차를 움직이지 않습니다.
- `src/`, `install/`, `build/` 아래에는 쓰지 않습니다. 기존 CSV는 사람이 직접 교체합니다.
- 측정하지 않은 속도의 값은 만들지 않습니다.
- 질량, 항력계수, v_max, ERPM 계수, 휠베이스는 차량 설정 파일에서 직접 읽습니다.

## 실행

```bash
cd ~/roboracer_unita_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash   # 평소 쓰는 venv도 활성화
cd tools/vehicle_dynamics

# 전체 보고서, 그림, CSV 후보 (bag 여러 개를 한 번에 주면 합쳐서 통계를 냅니다)
python analyze_vehicle_dynamics.py ../../data/bags/BAG1 ../../data/bags/BAG2

# CSV 후보만 (LiDAR를 읽지 않음)
python generate_vehicle_csv.py ../../data/bags/BAG1 ../../data/bags/BAG2 --fill-from-existing
```

결과는 `output/<bag>_<시각>/`에 생깁니다. MCAP과 SQLite3를 모두 읽습니다. 같은 차량
설정으로 기록한 bag만 합치세요. 질량, 타이어, VESC 설정이 바뀌면 따로 분석합니다.

| 파일 | 내용 |
|---|---|
| `report.md`, `summary.json`, `*.png` | 보고서, 같은 내용의 수치, 그림 |
| `*_bins.csv` | 모든 속도의 통계. 신뢰도가 낮은 구간도 포함 |
| `ax_max_machines.csv` 등 | 기준을 넘은 속도만 담은 후보 |
| `filled/*.csv` | 미측정 구간을 기존 CSV로 채워 플래너가 읽을 수 있게 한 것 (`--fill-from-existing`) |

## 데이터 기록

```bash
ros2 bag record -s mcap -o data/bags/dyn_$(date +%Y%m%d_%H%M%S) \
  /vesc/sensors/core /vesc/sensors/imu/raw /vesc/odom \
  /vesc/ackermann_cmd /vesc/high_level/ackermann_cmd \
  /vesc/commands/motor/speed /vesc/commands/motor/brake \
  /car_state/odom /car_state/odom_frenet /pf/pose/odom \
  /local_waypoints /behavior_strategy /scan /map /tf /tf_static
```

시작할 때 **3초 이상 완전히 정지**합니다. IMU 바이어스를 여기서 구합니다. 없는 토픽이
있으면 그 토픽이 필요한 분석만 건너뛰고 보고서에 적습니다.

| 측정 | 방법 | 필요한 양 |
|---|---|---|
| 직선 가속 | 정지 → 현재 속도보다 0.5 m/s 이상 높은 명령을 유지 | 속도마다 3회 이상, 6회 권장 |
| 제동 | 여러 속도에서 직선으로 제동. 2.25~3.75 m/s와 4.5 m/s 이상이 비어 있음 | 시작 속도마다 6회 |
| 타력 주행 | 제동 없이 속도가 줄도록 둠 | 3회 |
| 횡방향 | 반지름 1~1.5 m 원을 좌우로 돌며 속도를 0.25 m/s씩 올림. 앞이 밀리기 시작하면 2~3초 유지 | 방향마다 3회 이상 |

같은 노면, 충전 상태, 타이어로 합니다. 바퀴가 막힌 채 명령을 유지하지 마세요.

## 값의 뜻

**이벤트.** 명령이 실제보다 높은(낮은) 상태가 끊기지 않은 한 구간입니다. 한 번의 가속에서
나온 표본 50개는 측정 1회로 셉니다.

**재현된 값.** 이벤트의 상위 25 %(최소 3개)가 도달한 값입니다. 최댓값 하나로 정하지
않습니다. 이벤트 3개 미만은 "낮음"이며 CSV에 넣지 않습니다.

**항력.** 플래너(`trajectory_planning_helpers`, `vel_planner`)가 항력을 따로 계산하므로
두 번 들어가지 않게 맞춥니다. 실행할 때마다 플래너 함수를 불러 이 규칙을 확인합니다.

| 표 | 플래너의 계산 | 표에 넣는 값 |
|---|---|---|
| `ax_max_machines` | a = 표 − 항력 | 측정 가속도 **+** (0.0136 / 3.95)·v² |
| `b_ax_max_machines` | a = 표 + 항력 | 측정 감속도 **−** (0.0136 / 3.95)·v² |

**ggv의 ax는 제동 능력입니다.** 레이스라인 최적화는 `b_ax_max_machines.csv`를 읽지 않아서
제동을 제한하는 값이 이 열뿐입니다. 가속은 `ax_max_machines`가 따로 제한합니다.

**관측과 한계.** 횡가속도 `v × yaw rate`는 차가 낸 값일 뿐입니다. 조향을 유지했는데 yaw
rate가 따라오지 않는 구간이 이벤트 3개 이상일 때만 한계로 보고 `ggv.csv`에 넣습니다.
같은 속도의 제동 측정도 있어야 한 행이 됩니다.

**LiDAR 유실.** 실내에서는 벽을 넘은 빔이 inf가 아니라 뒤의 물체를 맞힙니다. 그래서
지도에서 계산한 벽 거리와 비교합니다. 지도에 벽이 없는 방향은 세지 않고, 같은 위치에서
가속하지 않을 때의 유실을 뺍니다. 피칭의 영향이 작은 측면 빔이 대조군입니다.

## CSV 적용

1. `report.md`의 "주의"를 모두 읽고 `filled/`의 파일을 기존 파일과 비교합니다.
   ```bash
   cd ~/roboracer_unita_ws
   OUT=tools/vehicle_dynamics/output/폴더이름
   DYN=src/stack_master/config/car/veh_dyn_info
   diff $DYN/b_ax_max_machines.csv $OUT/filled/b_ax_max_machines.csv
   ```
2. 백업한 뒤 필요한 파일만 복사합니다.
   ```bash
   cp -r $DYN ~/veh_dyn_info_backup_$(date +%Y%m%d)
   cp $OUT/filled/b_ax_max_machines.csv $DYN/
   ```
3. `ax_max_machines`나 `ggv`를 바꿨다면 레이스라인을 새 지도 이름으로 다시 만듭니다.
   `b_ax_max_machines`는 주행 중 속도 계산에만 쓰이므로 레이스라인과 무관합니다.
4. 스택을 다시 시작하고 낮은 속도부터 확인합니다.

`filled/`가 아닌 후보를 그대로 복사하지 마세요. `ax_max_machines`와 `ggv`는 마지막 속도가
v_max(40 m/s)보다 낮으면 `calc_vel_profile`이 RuntimeError를 냅니다. 레이스라인 생성이
실패하고, 주행 중에는 회피 경로를 계산하는 순간 `state_machine`이 죽습니다.

## 한계

- 가속도는 0.22초 창으로 평활합니다. 더 짧은 변화는 낮게 나옵니다.
- 센서리스 모터라 0.5 m/s 아래는 쓰지 않습니다.
- 피치각은 자이로 적분이라 빠른 변화만 맞습니다. 정지 상태의 기울기는 알 수 없습니다.
- IMU 방향이 URDF와 반대로 보이면 분석에서만 바로잡고 보고서에 적습니다. URDF는 그대로입니다.
- 미끄러진 제동의 거리는 바퀴 속도로 재므로 실제보다 짧습니다.

## 시험

```bash
python -m pytest -p no:cacheprovider tests
```
