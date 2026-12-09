# AutoDRIVE RoboRacer plugin for AVLite

Drive the [AutoDRIVE](https://autodrive-ecosystem.github.io/) RoboRacer simulator (a 1/10-scale
race car) with AVLite over ROS 2.

| Strategy | AVLite list | What it does |
| --- | --- | --- |
| `AutoDRIVERoboRacerBridge` | Bridge | Reads the simulator's LiDAR and odometry, and turns AVLite's steering and acceleration into the simulator's throttle and steering commands |
| `AutoDRIVEFollowTheGap` | Controller | Follow the Gap for a small car: steers into the widest opening and limits speed by curvature and stopping distance |

The profile `autodrive_roboracer.yaml` at the repository root selects both, sets the car's
geometry and runs the stack at 20 Hz. AVLite offers to add it after installing. The simulator's
pose is used as ground truth, so no map is needed.

**Needs:** AVLite 0.6.7 or later, ROS 2 (Humble or Jazzy) under `/opt/ros`, and the AutoDRIVE
RoboRacer simulator with its ROS 2 API.

**Safety:** the bridge sends zero throttle when commands, scans or odometry are more than 0.5 s
old, when AVLite exits or reloads, and when another node publishes throttle. The defaults cap the
car at 2.5 m/s and 20% throttle.

Step-by-step installation, checks and troubleshooting:
[docs/avlite-plugin.md](https://github.com/HamdanAlhajeri/autodrive-roboracer/blob/main/docs/avlite-plugin.md).
