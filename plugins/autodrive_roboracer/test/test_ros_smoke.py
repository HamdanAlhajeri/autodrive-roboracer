"""Real ROS 2 smoke test: AVLite drives a stand-in simulator through the plugin's bridge.

A small node plays the simulator: it publishes a corridor LaserScan and odometry on the
AutoDRIVE RoboRacer topics and records the throttle and steering it receives. AVLite loads the
shipped profile, builds the stack with the real ``rclpy`` and steps it at 20 Hz. Runs only when
ROS 2 is sourced and ``RUN_ROS_TESTS=1``:

    source /opt/ros/humble/setup.bash
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 RUN_ROS_TESTS=1 \
        python -m pytest plugins/autodrive_roboracer/test/test_ros_smoke.py -q

PYTEST_DISABLE_PLUGIN_AUTOLOAD stops pytest from loading ROS's launch_testing plugin, which
needs packages that AVLite's virtual environment does not have.
"""

import math
import os
import shutil
import threading
import time
from pathlib import Path

import pytest

if os.environ.get("RUN_ROS_TESTS") != "1":
    pytest.skip("set RUN_ROS_TESTS=1 with ROS 2 sourced", allow_module_level=True)
rclpy = pytest.importorskip("rclpy")
pytest.importorskip("avlite")

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Float32  # noqa: E402

PLUGIN_DIR = Path(__file__).resolve().parents[1]
# The registry looks for the recommended profile at the repository root.
PROFILE = PLUGIN_DIR.parents[1] / "autodrive_roboracer.yaml"
PREFIX = "/autodrive/roboracer_1"


def corridor_ranges(half_width=0.8, beams=1080, range_max=10.0):
    """Ranges of a straight corridor, with no-return beams beyond range_max like a Hokuyo."""
    ranges = []
    for i in range(beams):
        angle = -math.radians(135) + i * math.radians(270) / beams
        hit = half_width / abs(math.sin(angle)) if abs(math.sin(angle)) > 1e-9 else math.inf
        ranges.append(hit if hit <= range_max else range_max + 55.5)
    return ranges


class StandInSimulator:
    """Publishes the simulator's sensors and records the commands it receives."""

    def __init__(self):
        self.node = rclpy.create_node("stand_in_autodrive_simulator")
        self.scan_pub = self.node.create_publisher(LaserScan, PREFIX + "/lidar",
                                                   qos_profile_sensor_data)
        self.odom_pub = self.node.create_publisher(Odometry, PREFIX + "/odom",
                                                   qos_profile_sensor_data)
        self.throttle, self.steering = [], []
        self.node.create_subscription(Float32, PREFIX + "/throttle_command",
                                      lambda m: self.throttle.append(m.data), 10)
        self.node.create_subscription(Float32, PREFIX + "/steering_command",
                                      lambda m: self.steering.append(m.data), 10)
        self.ranges = corridor_ranges()
        self.node.create_timer(0.05, self.publish)

    def publish(self):
        scan = LaserScan()
        scan.header.frame_id = "lidar"
        scan.angle_min = -math.radians(135)
        scan.angle_increment = math.radians(270) / len(self.ranges)
        scan.angle_max = scan.angle_min + scan.angle_increment * (len(self.ranges) - 1)
        scan.range_min, scan.range_max = 0.06, 10.0
        scan.ranges = self.ranges
        self.scan_pub.publish(scan)
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)  # standing still at the origin


@pytest.fixture
def avlite_home(tmp_path, monkeypatch):
    config, plugins = tmp_path / "config", tmp_path / "plugins"
    config.mkdir()
    shutil.copytree(PLUGIN_DIR, plugins / "autodrive_roboracer")
    shutil.copy(PROFILE, config / "autodrive_roboracer.yaml")
    monkeypatch.setenv("AVLITE_CONFIG_DIR", str(config))
    monkeypatch.setenv("AVLITE_PLUGINS_DIR", str(plugins))


def test_avlite_drives_the_simulator_topics_and_stops_on_close(avlite_home):
    from avlite.c40_execution.c49_settings import ExecutionSettings as E
    from avlite.c60_apps.c62_factory import executor_factory, load_stack_settings

    load_stack_settings("autodrive_roboracer", load_plugins=True)
    executer = executor_factory(
        executer_type=E.c40_executer_type, bridge=E.c40_bridge,
        perception_strategy_name=E.c40_perception, localization_strategy_name=E.c40_localization,
        mapping_strategy_name=E.c40_mapping, global_planner_strategy_name=E.c40_global_planner,
        local_planner_strategy_name=E.c40_local_planner, controller_strategy_name=E.c40_controller,
        perception_dt=E.c40_perception_dt, localization_dt=E.c40_localization_dt,
        replan_dt=E.c40_replan_dt, control_dt=E.c40_control_dt, map_file=E.c40_map,
        default_global_trajectory_file=E.c40_global_trajectory, load_plugins=True,
        async_combined_perception_planning=E.c40_async_combined_perception_planning)
    world = executer.world
    assert type(world).__name__ == "AutoDRIVERoboRacerBridge"

    simulator = StandInSimulator()
    spin = SingleThreadedExecutor()
    spin.add_node(simulator.node)
    thread = threading.Thread(target=spin.spin, daemon=True)
    thread.start()
    try:
        executer.reset()
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            executer.step(control_dt=E.c40_control_dt, replan_dt=E.c40_replan_dt,
                          sim_dt=E.c40_sim_dt, call_perceive=False,
                          pace_control=True, pace_sim=False)
            time.sleep(E.c40_control_dt)
        assert world.sensors_fresh(), "the bridge never received the stand-in's scan and odometry"
        assert any(value > 0 for value in simulator.throttle), (
            f"no throttle received; actuator: {world.actuation.reason}")
        assert max(simulator.throttle) <= 0.2  # the plugin's max_throttle
        assert all(abs(value) <= 1.0 for value in simulator.steering)

        world.close()  # what AVLite's exit (atexit) does
        time.sleep(0.3)
        assert simulator.throttle[-1] == 0.0
    finally:
        world.close()
        spin.shutdown(timeout_sec=2)
        simulator.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
