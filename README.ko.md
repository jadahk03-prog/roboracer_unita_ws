# roboracer_unita_ws

[English](README.md) | **한국어**

UNITA 팀의 F1TENTH / RoboRacer 2026 코드입니다.
[ForzaETH race_stack](https://github.com/ForzaETH/race_stack)을 바탕으로
만들었습니다.

| | |
|---|---|
| 차 | Traxxas 1/10, VESC 6 MkVI, Hokuyo UST-10LX, Logitech F710 |
| 컴퓨터 | ASUS NUC 15 (x86_64, Ubuntu 24.04) |
| ROS | Jazzy |

레이스라인 생성까지 모든 계산을 누크(NUC)에서 합니다. 2026년 12월까지는 Jetson
Orin Nano를 썼기 때문에, 주석에 Jetson이라고 적혀 있으면 차에 실린 컴퓨터라는
뜻으로 읽으면 됩니다.

## 인수인계

링크를 누르면 그 값이 적힌 코드 줄로 바로 갑니다.

### IP와 포트

| 무엇 | 지금 값 | 바꾸는 곳 |
|---|---|---|
| 라이다 IP | `192.168.0.10` | [sensors.yaml 24번 줄](src/stack_master/config/car/sensors.yaml#L24), [hokuyo_network_check.sh 10번 줄](src/stack_master/scripts/hokuyo_network_check.sh#L10) **둘 다** |
| 누크 유선 IP (라이다 전용) | `192.168.0.15/24` | [hokuyo_network_check.sh 9번 줄](src/stack_master/scripts/hokuyo_network_check.sh#L9), 그리고 아래 `nmcli` |
| 누크 유선 이름 | `enp86s0` | [hokuyo_network_check.sh 8번 줄](src/stack_master/scripts/hokuyo_network_check.sh#L8) |
| 누크 와이파이 IP (노트북 접속용) | **고정 안 됨** | 코드에 없음. [누크 설정](#와이파이-ip-고정)에서 바꿈 |
| Foxglove 포트 | `8765` | [주행](src/stack_master/launch/localization.launch.xml#L63) · [매핑](src/stack_master/launch/mapping.launch.xml#L41) · [레이스라인](src/stack_master/launch/raceline_generator.launch.xml#L43) |
| 웹 패널 포트 | `8080` | [server.py 838번 줄](src/stack_master/web_panel/server.py#L838) |
| VESC 포트 | `/dev/ttyACM0` | [hardware.launch.xml 48번 줄](src/stack_master/launch/hardware.launch.xml#L48) |

### 라이다 IP

누크에는 이미 돼 있습니다. 새 컴퓨터이거나 설정이 지워졌을 때만 합니다.

```bash
sudo nmcli con add type ethernet ifname enp86s0 con-name hokuyo \
  ipv4.method manual ipv4.addresses 192.168.0.15/24 ipv4.never-default yes
sudo nmcli con up hokuyo
ping -c 3 192.168.0.10
```

누크 주소가 정확히 `192.168.0.15/24`가 아니면 라이다가 안 켜집니다.
[sensors.yaml 13번 줄](src/stack_master/config/car/sensors.yaml#L13)의 예시에는
`192.168.0.1`로 적혀 있는데, 옛날 값이니 따라 하지 마세요.

### 와이파이 IP 고정

**아직 안 한 작업입니다.** 지금은 IP가 계속 바뀝니다. SSH가 안 되면 누크에
모니터를 연결해 `hostname -I`로 확인하세요. `192.168.0.15`는 라이다용이니 다른
주소를 쓰면 됩니다.

누크가 직접 핫스팟을 켜면 주소가 항상 `10.42.0.1`입니다. 대신 핫스팟을 켜 둔
동안은 인터넷이 안 됩니다. 아래 명령은 문법만 확인했고, 실행하면 SSH가
끊깁니다. 처음에는 누크에 모니터와 키보드를 연결하고 하세요.

```bash
# 처음 한 번만
sudo nmcli con add type wifi ifname wlo1 con-name unita-hotspot ssid UNITA-NUC \
  autoconnect no wifi.mode ap wifi.band bg \
  ipv4.method shared ipv4.addresses 10.42.0.1/24 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk '<8자 이상 비밀번호>'

sudo nmcli con up unita-hotspot    # 핫스팟 켜기
sudo nmcli con up INUWiFi          # 원래 와이파이로 돌아가기
```

노트북은 `UNITA-NUC`에 연결하고 `ssh unita@10.42.0.1`로 들어갑니다.

### 다른 팀 ROS와 섞이지 않게

**아직 안 한 작업입니다.** 대회장에 가기 전에 누크의 `~/.bashrc`에 추가하고
터미널을 새로 엽니다. Foxglove와 웹 패널은 그대로 됩니다.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

### 켤 때마다

1. 배터리, VESC USB, 라이다 랜선, 조이스틱을 확인합니다. 조이스틱 스위치는
   [X](src/stack_master/config/car/joy_teleop.yaml#L3)에 둡니다.
2. 노트북 VS Code의 `Remote - SSH`로 `unita@<누크 IP>`에 접속해
   `/home/unita/roboracer_unita_ws`를 엽니다.
3. 장치가 잡혔는지 봅니다.

   ```bash
   ping -c 1 192.168.0.10     # 라이다
   ls /dev/ttyACM0            # VESC
   ls /dev/input/js0          # 조이스틱
   ```

4. launch를 켭니다.

   ```bash
   ros2 launch stack_master time_trials.launch.xml map:=map03 foxglove:=true
   ```

5. **B**를 한 번 누릅니다. 안 누르면 Foxglove에 맵이 안 뜹니다.
6. VS Code `포트` 탭에서 `8765`를 전달하고, Foxglove에서
   `ws://localhost:8765`를 엽니다. Display frame은 `map`입니다.
7. Foxglove의 `Pose estimate`(`/initialpose`)로 차 위치를 찍습니다. 라이다 점이
   벽과 겹치면 됩니다.
8. **RB**로 출발하고 **B**로 멈춥니다.

### 자주 바꾸는 값

| 무엇 | 바꾸는 곳 |
|---|---|
| map03 주행 속도 | [`scaling`](src/stack_master/maps/map03/speed_scaling.yaml#L8) |
| 장애물과 떨어지는 거리 | [`evasion_distance`](src/stack_master/config/car/perception.yaml#L378) |
| 벽과 떨어지는 거리 | [`boundary_margin`](src/stack_master/config/car/perception.yaml#L386) |
| 레이스라인과 벽 사이 | [`safety_width`](src/stack_master/config/common/raceline_params.yaml#L9) |
| 매핑 속도 | [`offset`](src/stack_master/config/car/joy_teleop.yaml#L91) |

`evasion_distance`는 혼자 바꾸면 안 됩니다. [주의할 점](#주의할-점)의 "거리는
하나, 이름은 셋"을 먼저 보세요.

### 안 될 때

| 증상 | 확인할 것 |
|---|---|
| SSH가 안 됨 | 같은 와이파이인지, 누크 IP가 바뀌었는지 |
| 라이다 `does not have 192.168.0.15/24` | 랜선, 그다음 `sudo nmcli con up hokuyo` |
| 라이다 `unreachable` | 라이다 전원과 랜선 |
| 차가 안 움직임 | `ls /dev/ttyACM*`. `ttyACM1`이면 launch를 끄고 USB를 다시 꽂기 |
| Foxglove에 맵이 안 뜸 | B를 눌렀는지, Display frame이 `map`인지 |
| `package 'stack_master' not found` | `source install/setup.bash` |
| 새 맵으로 launch가 안 켜짐 | 웹 패널에서 구간을 저장했는지, 빌드했는지 |

## 설치

**venv를 만들기 전에 작업 폴더 위치부터 정하세요.** venv는 `bin/activate`, 실행
스크립트, `.pth` 파일에 절대 경로를 박아 넣습니다. 나중에 폴더를 옮기면
`source .venv/bin/activate`가 성공한 것처럼 보이지만 실제로는 아무 일도 하지
않습니다.

```bash
# 미리 필요한 것: ROS 2 Jazzy, 초기화된 rosdep
sudo apt install python3-venv python3-pip

git clone -b comp https://github.com/UNITA-Roboracer-2027/roboracer_unita_ws.git
cd roboracer_unita_ws
source /opt/ros/jazzy/setup.bash

# --system-site-packages가 없으면 venv에서 rclpy가 안 보임
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

# nav2, cartographer, urg_node, rviz, skimage, opencv 등
rosdep install --from-paths src --ignore-src -y \
               --skip-keys python-transforms3d-pip

# venv 안에 colcon 설치
pip install colcon-common-extensions

# 저장소에 포함된 시뮬레이터 (화면 출력 부분은 제외)
pip install -e src/f1tenth_gym_ros/f1tenth_gym --no-deps
pip install "numpy<2" "gymnasium>=0.29.1,<0.30" "numba>=0.59.0,<0.61" \
            "pandas>=2.0.0" "pillow>=9.1.0" "requests>=2.31.0" \
            "scipy>=1.13.0" "yamldataclassconfig>=1.5.0,<2"

# 레이스라인 최적화용 패키지
pip install --no-deps -r requirements.txt

# 파티클 필터용 range_libc. pip 패키지가 아니라 Cython 확장
pip install cython
git clone https://github.com/f1tenth/range_libc /tmp/range_libc
cd /tmp/range_libc/pywrapper && pip install --no-build-isolation . && cd -

python -m colcon build --symlink-install
source install/setup.bash

# 확인
python -c "from f1tenth_gym.envs import F110Env; print('gym OK')"
python -c "from raceline.raceline_generator import trajectory_optimizer; print('raceline OK')"
python -c "import range_libc; print('range_libc OK')"
```

위의 버전과 옵션에는 모두 이유가 있습니다.

- **`numpy<2`.** `skimage`와 `opencv`는 apt로 설치되고 numpy 1.x용으로
  빌드돼 있습니다. venv에 pip으로 numpy 2를 깔면 apt 쪽을 가려서 import할 때 모두
  깨집니다. skimage는 `numpy.dtype size changed`, cv2는 `_ARRAY_API not found`
  오류가 납니다. 여기서 numpy 2가 필요한 곳은 없습니다.
- **`numba<0.61`.** 0.61부터 numpy 2가 필요합니다. 0.66은 apt보다 새로운
  `coverage`도 요구해서 `module 'coverage' has no attribute 'types'` 오류로
  죽습니다.
- **`--skip-keys python-transforms3d-pip`.** rosdep에 등록되지 않은 이름이라,
  건너뛰지 않으면 아무것도 설치되지 않습니다. 실제 패키지는
  `requirements.txt`로 설치됩니다.
- **`--no-deps` 두 군데.** 빼면 pip이 시뮬레이터와 최적화 패키지의 의존성을 맞추다가
  numpy 2를 다시 설치합니다. 설치 뒤에 나오는 `f1tenth-gym requires ...` 문구는
  화면 출력용 패키지를 뺐다는 뜻이라 무시해도 됩니다.
- **range_libc의 `--no-build-isolation`.** 저장소에 `pyproject.toml`이 없어서, 이
  옵션이 없으면 방금 설치한 cython이 안 보이는 환경에서 빌드됩니다. 저장소의
  `compile.sh`는 쓰지 마세요. `sudo`로 시스템 파이썬에 설치합니다.
- **`colcon`만 쓰지 말고 항상 `python -m colcon build`.** 그냥 `colcon`은
  시스템에 설치된 것을 실행하고, 생성되는 모든 노드에 `/usr/bin/python3`를 박아
  넣습니다. 그러면 노드가 venv를 못 봅니다. 다시 빌드해도 고쳐지지 않으니
  `rm -rf build install log`로 지우고 새로 빌드하세요.

`--symlink-install`로 빌드했으면 파이썬과 yaml 수정은 다시 빌드하지 않아도 다음
launch부터 적용됩니다. `config/`, `launch/`, `maps/`에 **새** 파일을 추가했거나
C++를 고쳤을 때는 빌드해야 합니다.

## 실행

```bash
# 시뮬레이터
ros2 launch f1tenth_gym_ros unita_gym_bridge_launch.py

# 웹 패널: 매핑, 맵 정리, 레이스라인, 구간, 빌드를 브라우저에서 합니다.
# 8080 포트를 전달하고 노트북에서 http://localhost:8080 을 엽니다.
python3 src/stack_master/web_panel/server.py

# 직접 할 때: 트랙을 매핑하고 저장
ros2 launch stack_master mapping.launch.xml map:=<name>
ros2 service call /finish_mapping std_srvs/srv/Trigger {}

# 그 맵으로 레이스라인 생성. 처음에는 RViz의 "2D Pose Estimate"를 30초
# 기다립니다. 출발선을 클릭하고 차가 달릴 방향으로 끄세요.
# track_meta.yaml에 저장되어 다음부터는 그대로 씁니다.
ros2 launch stack_master raceline_generator.launch.xml map:=<name>

# 주행
ros2 launch stack_master time_trials.launch.xml map:=<name> foxglove:=true

# 상대 차와 주행. 맵 폴더에 ot_sectors.yaml이 있어야 합니다
ros2 launch stack_master head_to_head.launch.xml map:=<name>
```

장애물 인식, 추적, 회피는 기본으로 켜집니다. `obstacles:=false`를 붙이면
레이스라인만 따라가고 장애물은 모두 무시합니다.

조이스틱을 누르기 전에는 움직이지 않습니다. **LB**는 수동 운전, **RB**는
자율주행, **B**는 정지입니다. 누르고 있는 방식이 아니라 한 번 누르면 켜지는
방식이라, 손을 떼도 차가 멈추지 않습니다. B를 누르거나 같은 버튼을 다시 누르면
멈춥니다. 0.2초보다 오래된 명령은 0으로 바뀌므로 컨트롤러가 죽으면 차가 멈춥니다.
`mapping`과 `localization`은 예외입니다. 버튼을 누르고 있는 동안만 움직이고, RB는
0.8 m/s로 일정하게 가며, B는 아무 동작도 하지 않습니다.

주행 launch를 켤 때마다 **B**를 한 번 누르세요. 바퀴 속도 계산이 첫 조향 명령을
기다리고 있어서, 그 전에는 Foxglove에 차도 맵도 안 뜹니다.

장애물 인식을 쓰려면 먼저 차의 시작 위치를 찍어야 합니다. 파티클 필터에 위치가
없으면 `map` 좌표계가 없어서 장애물을 볼 수 없습니다. RViz에서 `/initialpose`를
보내거나, `foxglove:=true`로 켜고 8765 포트로 연결해서 찍습니다.
`/pf/viz/particles`의 점들이 한곳에 모이면 위치를 찾은 것입니다.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `obstacles` | `true` | `time_trials` 전용. 장애물 없이 기록을 잴 때 `false` |
| `sectors` | `true` | `raceline_generator` 전용. 레이스라인만 다시 만들 때 `false` |
| `rviz` / `foxglove` | `true` / `false` | `raceline_generator`. RViz는 모니터가 필요하니 SSH에서는 반대로 설정 |
| `speed` | `4.0` | `straight_test` 전용. `speed:=1.5`부터 시작 |

`safety_width`는 launch 옵션이 아닙니다.
[`raceline_params.yaml`](src/stack_master/config/common/raceline_params.yaml#L9)에
있고 모든 맵이 같이 씁니다.

## 주의할 점

- **속도는 코드가 아니라 맵에 있습니다.** `maps/<name>/speed_scaling.yaml`입니다.
  구간은 레이스라인 시작점부터 센 번호로 나뉘어 있어서, 시작 위치를 바꿔 다시
  만들면 모든 구간의 경계가 움직입니다.
- **구간을 다시 나누면 속도가 초기화됩니다.** 웹 패널은 바뀐 구간을
  `scaling: 1.0`, 즉 최고 속도로 저장합니다. 주행 전에 낮추세요.
- **`t_clip_min`은 속도 배율과 같이 바꿔야 합니다.** 차가 앞을 내다보는 거리의
  최솟값이고, 한 바퀴 대부분이 이 값으로 달려서 주행이 안정됩니다. 속도만 바꾸면
  차가 좌우로 흔들립니다. `maps/<name>/speed_scaling.yaml`에서 구간마다 넣으면
  (전부 넣거나 전부 빼기) 구간별로 적용되고, 없으면 `config/car/controller.yaml`의
  값 하나가 전체에 적용됩니다.
- **거리는 하나, 이름은 셋 (One distance, three names).** `evasion_distance`,
  `raceline_clearance_m`, `gb_ego_width_m/2 + lateral_width_m`은 모두 차가 언제
  레이스라인을 벗어날지를 정합니다. 서로 맞지 않으면 피할 수 있는 장애물 뒤를
  따라가기만 합니다.
- **갈림길이나 기둥이 있으면 레이스라인이 틀어집니다.** 생성기는
  [가장 짧은 닫힌 길](src/planner/raceline/raceline/map_processing.py#L98)을
  트랙으로 고릅니다. 안 쓰는 길은 PNG에서 먼저 막고,
  [`--min-hole`](src/stack_master/scripts/clean_map_png.py#L129)을 낮추세요. 안
  낮추면 맵 정리가 기둥을 지웁니다.
- **주행 중에는 차 컴퓨터를 아껴 쓰세요.** Jetson에서는 에디터 서버가 메모리 약
  2.5 GB와 CPU를 써서 파티클 필터가 밀렸습니다. 누크는 여유가 더 있지만, 주행에
  필요 없는 것은 끄세요.

## 남은 일

- 누크 와이파이 주소가 아직 고정되지 않았고, 같은 네트워크의 모든 컴퓨터에서 ROS가
  보입니다. 둘 다 [인수인계](#인수인계)에 방법이 있습니다.
- `map03`에는 `ot_sectors.yaml`이 없어서 `head_to_head`가 켜지지 않습니다.
- 정적 장애물 회피가 경로는 만들지만 실제로 따라가는 경우가 적습니다.
  `path_free` 거부 로그를 보세요.
- 상대 차와의 주행(예측, 차선 변경, 상대 추적)은 `head_to_head.launch.xml`에서
  따로 작업 중이고 여기서는 다루지 않습니다.

노드 구조, 파라미터, 회피 로직은 [docs/](docs/README.md)에 정리돼 있습니다.
