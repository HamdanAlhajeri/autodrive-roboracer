# Use the AutoDRIVE RoboRacer plugin in your own AVLite

This guide installs AVLite from PyPI, adds this repository's AVLite plugin, and drives the
AutoDRIVE RoboRacer simulator with it. You do not need the rest of this repository: the plugin
is the folder [`plugins/autodrive_roboracer`](../plugins/autodrive_roboracer), and its
recommended profile is [`autodrive_roboracer.yaml`](../autodrive_roboracer.yaml) at the
repository root, where AVLite's plugin browser looks for it.

The plugin adds two entries to AVLite's lists:

| Strategy | AVLite list | What it does |
| --- | --- | --- |
| `AutoDRIVERoboRacerBridge` | Bridge | Reads the simulator's LiDAR and odometry over ROS 2; turns AVLite's steering and acceleration into the simulator's throttle and steering |
| `AutoDRIVEFollowTheGap` | Controller | Follow the Gap for a 1/10-scale car, with speed limited by curvature and stopping distance |

The simulator's odometry is the true pose, so this setup needs no map. The planned racing line
of this repository's own runner is not part of the plugin yet.

## What you need

- Ubuntu 22.04 with ROS 2 Humble, or Ubuntu 24.04 with ROS 2 Jazzy, installed under `/opt/ros`
  ([ROS 2 installation](https://docs.ros.org/en/humble/Installation.html); `ros-humble-ros-base`
  is enough).
- The AutoDRIVE RoboRacer simulator and its ROS 2 API (step 6).
- Docker, for the simulator's ROS 2 API in step 6.
- A person watching the simulator, ready to reset it.

## 1. Install the system packages

```bash
sudo apt update
sudo apt install -y python3-venv python3-tk git
```

`python3-tk` is only for AVLite's window; the terminal mode does not need it.

## 2. Install AVLite

Use the system `python3`. ROS 2 is built for it (3.10 on Humble, 3.12 on Jazzy), and AVLite
loads ROS 2 into the same Python.

```bash
python3 -m venv ~/avlite-venv
source ~/avlite-venv/bin/activate
pip install --upgrade pip
pip install avlite rich
python -m avlite apps
```

`rich` is needed by AVLite's terminal mode (`avlite headless`); `pip install avlite` does not
install it. The last command lists AVLite's apps and shows that the installation works.

## 3. Install the plugin

```bash
git clone https://github.com/HamdanAlhajeri/autodrive-roboracer.git ~/autodrive-roboracer
mkdir -p ~/.local/share/avlite/plugins
ln -s ~/autodrive-roboracer/plugins/autodrive_roboracer ~/.local/share/avlite/plugins/autodrive_roboracer
```

`~/.local/share/avlite/plugins` is AVLite's plugin folder. The link keeps the plugin up to
date with `git pull`; copy the folder instead if you prefer a fixed version.

## 4. Add the plugin's profile

```bash
python -m avlite setting-cli import-profile ~/autodrive-roboracer/autodrive_roboracer.yaml
python -m avlite setting-cli validate --profile autodrive_roboracer
```

Expected output: `Imported profile 'autodrive_roboracer'`, then `All profiles valid.`

The profile selects the bridge and the controller, registers the plugin, sets the car's
geometry (0.324 m wheelbase, 0.52 rad steering), runs the stack at 20 Hz and limits the speed to
2.5 m/s. Use `--force` to replace the profile after an update.

## 5. Check that AVLite finds the plugin

```bash
python - <<'EOF'
from avlite.c60_apps.c62_factory import load_stack_settings
from avlite.c30_control.c32_control_strategy import ControlStrategy
from avlite.c40_execution.c41_world_bridge import WorldBridge
load_stack_settings("autodrive_roboracer", load_plugins=True)
print("bridge:", "AutoDRIVERoboRacerBridge" in WorldBridge.registry)
print("controller:", "AutoDRIVEFollowTheGap" in ControlStrategy.registry)
EOF
```

Expected output: `bridge: True` and `controller: True`. A warning that AVLite could not load
`PluginSettings for 'p60_visualizer_tk'` comes from AVLite itself and is harmless.

Optional: run the plugin's tests (about 3 s, no ROS or simulator needed).

```bash
pip install pytest
python -m pytest -q ~/autodrive-roboracer/plugins/autodrive_roboracer/test
```

Expected: `15 passed, 1 skipped`. The skipped test needs ROS 2; to run it too, use
`source /opt/ros/humble/setup.bash` and put `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 RUN_ROS_TESTS=1`
before the command (the first setting stops pytest from loading ROS's own test plugin, which
fails inside the AVLite environment).

## 6. Start the simulator and its ROS 2 API

The simulator talks to its ROS 2 API on port 4567, and the API publishes the car's topics.

**Simulator.** Use one of:

- The AutoDRIVE RoboRacer simulator app (Windows or Linux): start it, choose **Connection**
  with `127.0.0.1:4567`, then **Autonomous**.
- On Linux with an NVIDIA GPU, from the cloned repository:
  `docker compose -f docker-compose.avlite.yml up simulator` (no window; physics and LiDAR run
  without a display).

**ROS 2 API.** From the cloned repository:

```bash
cd ~/autodrive-roboracer
docker compose -f docker-compose.avlite.yml up --build bridge
```

This runs the stock AutoDRIVE API with one addition from this repository: if commands stop for
0.5 s, it sends zero throttle to the simulator. The stock API alone keeps sending the last
command it received.

**Check the topics** in a new terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep roboracer_1
ros2 topic hz /autodrive/roboracer_1/lidar
```

You should see `/autodrive/roboracer_1/lidar`, `/odom`, `/throttle_command` and
`/steering_command`, and the LiDAR at a steady rate. Leave this repository's own `actuator` and
`avlite` services stopped: two nodes publishing throttle fight each other, and the plugin then
sends zeros until the other one stops.

## 7. Drive

First check that AVLite's Python can use ROS 2:

```bash
source /opt/ros/humble/setup.bash      # jazzy on Ubuntu 24.04
source ~/avlite-venv/bin/activate
python -c "import rclpy, nav_msgs.msg, sensor_msgs.msg; print('ROS 2 OK')"
```

Expected output: `ROS 2 OK`. Then start AVLite:

```bash
python -m avlite headless --profile autodrive_roboracer
```

AVLite would also load ROS 2 from `/opt/ros` by itself; sourcing it first saves a restart. The
log shows
`AutoDRIVE RoboRacer bridge on /autodrive/roboracer_1: max speed 2.50 m/s, max throttle 0.20`
and then `Actuator: active` once the scan, the odometry and the first command have arrived. The
car follows the track.

To use AVLite's window instead, run `python -m avlite`, choose the profile
`autodrive_roboracer` and press **Start**.

**Stop:** press Ctrl+C. The bridge sends zero throttle before AVLite exits. If AVLite is killed
outright (`kill -9`), it cannot send anything: reset the simulator.

## 8. Change the speed and the tuning

| To change | Setting | Where |
| --- | --- | --- |
| Target speed | `c35_cruise_velocity` and `c32_ego_max_velocity` | Profile, `c30_control` |
| Hard speed ceiling | `max_speed_mps` (2.5) | Plugin settings |
| Throttle limit | `max_throttle` (0.2) | Plugin settings |
| Cornering and stopping limits | `lateral_acceleration_mps2`, `braking_deceleration_mps2`, `reaction_time_s`, `clearance_margin_m` | Plugin settings |
| Lookahead | `c35_lookahead_distance`, `c35_min_lookahead`, `c35_max_lookahead`, `c35_lookahead_speed_gain` | Profile, `c30_control` |
| Topic names | `topic_prefix`, `reset_topic` | Plugin settings |

Plugin settings appear in AVLite's settings window (`python -m avlite setting`) and are saved
in `~/.config/avlite/plugin_autodrive_roboracer.yaml`. Profile values are in
`~/.config/avlite/autodrive_roboracer.yaml`. Raise the speed in steps: the defaults are
conservative simulator values, not measured limits of any real car.

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `avlite headless` returns to the prompt at once, with no message | The stack could not start. AVLite's terminal mode hides start-up errors. Run the ROS 2 check at the top of step 7 and the check in step 5, or start the window version (`python -m avlite`), which shows the error. |
| `AutoDRIVERoboRacerBridge needs ROS 2 (rclpy)` | ROS 2 is not under `/opt/ros`, or AVLite runs on a Python that ROS 2 was not built for. Recreate the virtual environment with the system `python3` (step 2). |
| `Community plugin 'autodrive_roboracer' is not installed at ...` | The link from step 3 is missing or points to the wrong folder. |
| `Headless mode requires the 'rich' package` | `pip install rich` in the AVLite environment. |
| The plugin is not in AVLite's lists | Check the link in step 3 (`ls ~/.local/share/avlite/plugins/autodrive_roboracer/__init__.py`) and that the profile lists it (step 4). |
| The car does not move, log stays at `Actuator: stale or missing sensors/command` | No scan or odometry: check step 6 (`ros2 topic hz`), that the simulator is in Autonomous mode, and that every terminal uses the same `ROS_DOMAIN_ID`. |
| `Actuator: another node publishes throttle` | Stop the other publisher (`ros2 topic info /autodrive/roboracer_1/throttle_command` shows it). |
| AVLite runs in a Docker container and the bridge never gets a scan | Start that container with `--ipc host` (as the API container is). ROS 2 passes data through shared memory between processes on one machine, and without it only discovery works. |
| `gap_preview_min_m ... is outside the lookahead bounds` | The controller runs in a profile made for a full-size car. Use the `autodrive_roboracer` profile, or set `c35_min_lookahead` and `c35_max_lookahead` for a small car. |
| The car crashes at speed | Lower `c35_cruise_velocity`, or raise `clearance_margin_m` and `reaction_time_s`. |

## Remove

```bash
rm ~/.local/share/avlite/plugins/autodrive_roboracer
rm ~/.config/avlite/autodrive_roboracer.yaml ~/.config/avlite/plugin_autodrive_roboracer.yaml
```

## Tested with

- **All steps, 29 November 2026:** steps 2 to 7 were followed exactly in Ubuntu 22.04 with ROS 2
  Humble (a container on Windows Docker Desktop, sharing the API's network and IPC), with a fresh
  `pip install avlite` (0.6.7, Python 3.10) and the AutoDRIVE practice simulator on Windows. AVLite
  drove 16 laps with no collision, about 14.3 s per lap, at up to about 2 m/s with control at
  18.3 of 20 Hz. Ctrl+C ended AVLite within 2 s, and the car's speed and the simulator's throttle
  went to zero.
- **Tests:** all 16 plugin tests pass there with real ROS 2, including the real `rclpy` smoke
  test. The 15 tests without ROS also pass on Windows with Python 3.12.
- **CI:** on every push, the tests run on Python 3.10 and 3.12, and the ROS 2 test runs in the
  official `ros:humble-ros-base` container.
