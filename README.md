# roboracer_unita_ws

**English** | [한국어](README.ko.md)

UNITA's F1TENTH / RoboRacer 2026 stack, built on
[ForzaETH race_stack](https://github.com/ForzaETH/race_stack).

| | |
|---|---|
| Car | Traxxas 1/10, VESC 6 MkVI, Hokuyo UST-10LX, Logitech F710 |
| Computer | ASUS NUC 15 (x86_64, Ubuntu 24.04) |
| ROS | Jazzy |

Everything runs on the NUC, raceline generation included. The car ran on a
Jetson Orin Nano until December 2026, so a comment that says Jetson means the
car's computer.

## Handover

Each link opens the exact line that holds the value.

### IPs and ports

| What | Now | Change it here |
|---|---|---|
| LiDAR IP | `192.168.0.10` | [sensors.yaml line 24](src/stack_master/config/car/sensors.yaml#L24) and [hokuyo_network_check.sh line 10](src/stack_master/scripts/hokuyo_network_check.sh#L10), **both** |
| NUC wired IP (LiDAR only) | `192.168.0.15/24` | [hokuyo_network_check.sh line 9](src/stack_master/scripts/hokuyo_network_check.sh#L9), plus the `nmcli` below |
| NUC wired interface | `enp86s0` | [hokuyo_network_check.sh line 8](src/stack_master/scripts/hokuyo_network_check.sh#L8) |
| NUC WiFi IP (what the laptop connects to) | **not fixed** | Not in the code. Set it [on the NUC](#fixing-the-wifi-ip) |
| Foxglove port | `8765` | [driving](src/stack_master/launch/localization.launch.xml#L63) · [mapping](src/stack_master/launch/mapping.launch.xml#L41) · [raceline](src/stack_master/launch/raceline_generator.launch.xml#L43) |
| Web panel port | `8080` | [server.py line 838](src/stack_master/web_panel/server.py#L838) |
| VESC port | `/dev/ttyACM0` | [hardware.launch.xml line 48](src/stack_master/launch/hardware.launch.xml#L48) |

### LiDAR IP

Already done on the NUC. Only needed on a new computer, or if the profile is
gone.

```bash
sudo nmcli con add type ethernet ifname enp86s0 con-name hokuyo \
  ipv4.method manual ipv4.addresses 192.168.0.15/24 ipv4.never-default yes
sudo nmcli con up hokuyo
ping -c 3 192.168.0.10
```

The LiDAR driver does not start unless the NUC is exactly `192.168.0.15/24`.
The example in [sensors.yaml line 13](src/stack_master/config/car/sensors.yaml#L13)
says `192.168.0.1`; that is an old value, do not copy it.

### Fixing the WiFi IP

**Not done yet.** The address keeps changing, so when SSH fails, plug a monitor
into the NUC and run `hostname -I`. Ignore `192.168.0.15`, that one is the
LiDAR's.

If the NUC runs its own hotspot, its address is always `10.42.0.1`. The price is
no internet while the hotspot is up. Only the syntax of these commands has been
checked, and they cut the SSH session, so do it with a monitor and keyboard on
the NUC the first time.

```bash
# once
sudo nmcli con add type wifi ifname wlo1 con-name unita-hotspot ssid UNITA-NUC \
  autoconnect no wifi.mode ap wifi.band bg \
  ipv4.method shared ipv4.addresses 10.42.0.1/24 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk '<8+ character password>'

sudo nmcli con up unita-hotspot    # hotspot on
sudo nmcli con up INUWiFi          # back to the normal WiFi
```

Join `UNITA-NUC` on the laptop and `ssh unita@10.42.0.1`.

### Keeping other teams' ROS out

**Not done yet.** Before going to the venue, add this to `~/.bashrc` on the NUC
and open a new terminal. Foxglove and the web panel keep working.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

### Every time you start the car

1. Check the battery, the VESC USB, the LiDAR cable and the joystick. The
   joystick's switch goes on [X](src/stack_master/config/car/joy_teleop.yaml#L3).
2. On the laptop, connect VS Code's `Remote - SSH` to `unita@<NUC IP>` and open
   `/home/unita/roboracer_unita_ws`.
3. Check that the devices are there.

   ```bash
   ping -c 1 192.168.0.10     # LiDAR
   ls /dev/ttyACM0            # VESC
   ls /dev/input/js0          # joystick
   ```

4. Launch.

   ```bash
   ros2 launch stack_master time_trials.launch.xml map:=map03 foxglove:=true
   ```

5. Press **B** once. Until then Foxglove shows no map.
6. Forward `8765` in VS Code's `Ports` tab and open `ws://localhost:8765` in
   Foxglove. The display frame is `map`.
7. Place the car with Foxglove's `Pose estimate` (`/initialpose`). It is right
   when the LiDAR points lie on the walls.
8. **RB** to go, **B** to stop.

### Values you will change often

| What | Where |
|---|---|
| Speed on map03 | [`scaling`](src/stack_master/maps/map03/speed_scaling.yaml#L8) |
| Distance to obstacles | [`evasion_distance`](src/stack_master/config/car/perception.yaml#L378) |
| Distance to walls | [`boundary_margin`](src/stack_master/config/car/perception.yaml#L386) |
| Raceline to wall | [`safety_width`](src/stack_master/config/common/raceline_params.yaml#L9) |
| Mapping speed | [`offset`](src/stack_master/config/car/joy_teleop.yaml#L91) |

Do not change `evasion_distance` alone. Read "One distance, three names" under
[Watch out](#watch-out) first.

### When it does not work

| Symptom | Check |
|---|---|
| SSH fails | Same WiFi? Did the NUC's IP change? |
| LiDAR `does not have 192.168.0.15/24` | The cable, then `sudo nmcli con up hokuyo` |
| LiDAR `unreachable` | LiDAR power and cable |
| The car does not move | `ls /dev/ttyACM*`. If it is `ttyACM1`, stop the launch and replug the USB |
| No map in Foxglove | Was B pressed? Is the display frame `map`? |
| `package 'stack_master' not found` | `source install/setup.bash` |
| A new map does not launch | Were its sectors saved in the web panel? Was it built? |

## Setup

**Decide where the workspace lives before creating the venv.** A venv bakes
absolute paths into `bin/activate`, every console script's shebang, and
editable-install `.pth` files. Move it afterwards and `source
.venv/bin/activate` appears to succeed while doing nothing.

```bash
# prerequisites: ROS 2 Jazzy, rosdep initialised
sudo apt install python3-venv python3-pip

git clone -b comp https://github.com/UNITA-Roboracer-2027/roboracer_unita_ws.git
cd roboracer_unita_ws
source /opt/ros/jazzy/setup.bash

# --system-site-packages is mandatory, or rclpy is invisible to the venv
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

# nav2, cartographer, urg_node, rviz, skimage, opencv, ...
rosdep install --from-paths src --ignore-src -y \
               --skip-keys python-transforms3d-pip

# colcon inside the venv
pip install colcon-common-extensions

# the vendored simulator, without its renderer
pip install -e src/f1tenth_gym_ros/f1tenth_gym --no-deps
pip install "numpy<2" "gymnasium>=0.29.1,<0.30" "numba>=0.59.0,<0.61" \
            "pandas>=2.0.0" "pillow>=9.1.0" "requests>=2.31.0" \
            "scipy>=1.13.0" "yamldataclassconfig>=1.5.0,<2"

# the raceline optimiser's solvers
pip install --no-deps -r requirements.txt

# range_libc for the particle filter. A Cython extension, not a pip package.
pip install cython
git clone https://github.com/f1tenth/range_libc /tmp/range_libc
cd /tmp/range_libc/pywrapper && pip install --no-build-isolation . && cd -

python -m colcon build --symlink-install
source install/setup.bash

# verify
python -c "from f1tenth_gym.envs import F110Env; print('gym OK')"
python -c "from raceline.raceline_generator import trajectory_optimizer; print('raceline OK')"
python -c "import range_libc; print('range_libc OK')"
```

Every pin and flag above is load-bearing:

- **`numpy<2`.** `skimage` and `opencv` come from apt, built against numpy 1.x.
  A pip numpy 2 in the venv shadows apt's copy and breaks all of them at
  import — `numpy.dtype size changed` from skimage, `_ARRAY_API not found`
  from cv2. Nothing here needs numpy 2.
- **`numba<0.61`.** 0.61 requires numpy 2. 0.66 also wants a newer `coverage`
  than apt ships and dies on `module 'coverage' has no attribute 'types'`.
- **`--skip-keys python-transforms3d-pip`.** rosdep has no entry for that key
  and installs nothing at all until it is skipped. The package itself comes
  from `requirements.txt`.
- **Both `--no-deps`.** Without them pip resolves the gym's and the
  optimiser's declared ranges and pulls numpy 2 straight back in. The
  `f1tenth-gym requires ...` lines pip prints afterwards are the renderer being
  left out, and are harmless.
- **`--no-build-isolation` for range_libc.** The repo has no `pyproject.toml`,
  so pip would build in a clean environment where the cython just installed is
  invisible. Do not use its `compile.sh` — it runs `sudo` and installs to the
  system python.
- **`python -m colcon build`, never bare `colcon`.** Bare colcon runs the
  system install with a `/usr/bin/python3` shebang and bakes that interpreter
  into every generated node script, which then cannot see the venv. Rebuilding
  does not undo it — the wrong shebang is already written. Recover with
  `rm -rf build install log` and build again.

With `--symlink-install`, python and yaml edits take effect on the next launch
with no rebuild. Adding a *new* file to a directory installed whole (`config/`,
`launch/`, `maps/`) still needs one, and so does anything C++.

## Running

```bash
# simulator
ros2 launch f1tenth_gym_ros unita_gym_bridge_launch.py

# web panel: map, clean, raceline, sectors and build from a browser.
# Forward port 8080 and open http://localhost:8080 on the laptop.
python3 src/stack_master/web_panel/server.py

# or by hand. Map a track, then close it
ros2 launch stack_master mapping.launch.xml map:=<name>
ros2 service call /finish_mapping std_srvs/srv/Trigger {}

# raceline from that map. The first run waits 30 s for an RViz
# "2D Pose Estimate": click the start line pointing the way the car drives.
# It is saved to track_meta.yaml and reused.
ros2 launch stack_master raceline_generator.launch.xml map:=<name>

# drive it
ros2 launch stack_master time_trials.launch.xml map:=<name> foxglove:=true

# against another car. Needs ot_sectors.yaml in the map folder
ros2 launch stack_master head_to_head.launch.xml map:=<name>
```

Detection, tracking and the avoidance planner come up by default. With
`obstacles:=false` the car follows the raceline and ignores everything.

Nothing moves until the joystick says so: **LB** hands control to the stick,
**RB** to the controller, **B** stops. They are toggles, not deadmen: letting go
does not stop the car, B or the same button again does. A command older than
0.2 s becomes zero, so a crashed controller stops the car. `mapping` and
`localization` are the exception: there the buttons are held, RB drives at a
constant 0.8 m/s, and B does nothing.

Press **B** once after every driving launch. The wheel odometry waits for a first servo
command, and until it gets one Foxglove shows neither the car nor the map.

Set the initial pose before expecting anything from perception — until the
particle filter has one there is no `map` frame and the detector is blind.
Publish `/initialpose` from RViz, or `foxglove:=true` and connect to port 8765.
A tight particle cloud on `/pf/viz/particles` means it has converged.

| Argument | Default | Notes |
|---|---|---|
| `obstacles` | `true` | `time_trials` only. `false` for a clean timed lap |
| `sectors` | `true` | `raceline_generator` only. `false` to redo only the raceline |
| `rviz` / `foxglove` | `true` / `false` | `raceline_generator`. RViz needs a display; over SSH swap the two |
| `speed` | `4.0` | `straight_test` only. Start with `speed:=1.5` |

`safety_width` is not an argument: it lives in
[`raceline_params.yaml`](src/stack_master/config/common/raceline_params.yaml#L9)
and every map shares it.

## Watch out

- **Speed lives in the map**, not the code: `maps/<name>/speed_scaling.yaml`.
  Its sectors are waypoint index ranges tied to where the raceline starts, so
  regenerating from a different start pose moves every boundary.
- **Re-splitting sectors resets their speed.** The web panel writes a changed
  sector back with `scaling: 1.0`, which is full speed. Lower it before driving.
- **`t_clip_min` moves with the speed scaling.** The L1 lookahead sits on that
  floor for most of a lap, which is what makes the line steady; leave it
  behind and the car weaves. Give each sector its own `t_clip_min` in
  `maps/<name>/speed_scaling.yaml` (all sectors or none) and the pairing holds
  per sector; otherwise the single fallback in `config/car/controller.yaml`
  applies to the whole lap.
- **One distance, three names.** `evasion_distance`, `raceline_clearance_m`
  and `gb_ego_width_m/2 + lateral_width_m` all describe when the car should
  leave the raceline. They must agree, or it trails obstacles it could pass.
- **A fork or a pillar breaks the raceline.** The generator takes the
  [shortest closed loop](src/planner/raceline/raceline/map_processing.py#L98) as
  the track. Block the unused branch in the PNG first, and lower
  [`--min-hole`](src/stack_master/scripts/clean_map_png.py#L129) or the cleaner
  erases the pillar.
- **Go easy on the car's computer while driving.** An editor server cost the
  Jetson about 2.5 GB and enough CPU to starve the particle filter. The NUC has
  more room, but close what a run does not need.

## Open

- The NUC's WiFi address is not fixed yet, and ROS is still visible to every
  machine on the same network. Both fixes are under
  [Handover](#handover).
- `map03` has no `ot_sectors.yaml`, so `head_to_head` does not start on it.
- Static avoidance plans but rarely commits — see the `path_free` refusals.
- Head-to-head (prediction, lane change, opponent tracking) is separate work
  under `head_to_head.launch.xml` and is not covered here.

Node graph, parameters and avoidance logic are written up in
[docs/](docs/README.md).
