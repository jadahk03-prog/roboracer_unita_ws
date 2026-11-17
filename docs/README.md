# roboracer_unita_ws 구조 문서

팀원이 코드를 처음 볼 때 **"어떤 노드가 어떤 토픽으로 연결되고, 어떤 파라미터가 어디서 오는지"**를 빠르게 파악하기 위한 문서입니다.
모든 내용은 `comp` 브랜치 코드(2026-11 기준)를 직접 읽고 정리했습니다. 줄 번호는 이후 수정으로 조금씩 밀릴 수 있습니다.

| 문서 | 내용 |
|---|---|
| [01_system_overview.md](01_system_overview.md) | 런치 트리, 노드-토픽 그래프, 핵심 토픽 표, TF 트리, 맵 폴더 |
| [02_parameters.md](02_parameters.md) | 파라미터 파일 지도, 노드별 주요 파라미터, 실시간 튜닝 가능 여부 |
| [03_obstacle_avoidance.md](03_obstacle_avoidance.md) | **정적/동적 장애물 회피**: 데이터 흐름, 사용 토픽·파라미터, 판정 로직 |
| [04_couplings_and_issues.md](04_couplings_and_issues.md) | 서로 값이 맞아야 하는 파라미터, 알려진 버그·오래된 주석 |

## 한 장 요약

```
/scan ─► detect ─► tracking ─► /tracking/obstacles ─┬─► spline_node ─► /planner/avoidance/static_otwpnts ─┐
                                                    └──────────────────────────────────────────────────────┤
raceline_publisher ─► /global_waypoints ─► sector_tuner ─► /global_waypoints_scaled ───────────────────────┤
EKF(+PF) ─► /car_state/odom ─► frenet_odom_republisher ─► /car_state/odom_frenet ──────────────────────────┤
                                                                                                           ▼
                                                                   state_machine ─► /behavior_strategy ─► controller_manager
                                                                                                                │
                                         /vesc/ackermann_cmd ◄─ simple_mux (조이스틱 LB/RB/B) ◄─ /vesc/high_level/ackermann_cmd
```

- 실행 진입점은 `time_trials.launch.xml`입니다(`obstacles:=true`면 인지와 회피 노드가 추가로 뜹니다).
- head-to-head(`head_to_head.launch.xml`)는 별도 노드 세트를 쓰며, 이 문서에서는 차이점만 간단히 다룹니다.
