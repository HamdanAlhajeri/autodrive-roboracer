"""Tests of the AutoDRIVE RoboRacer plugin against an installed AVLite (pip install avlite).

The plugin is loaded the way AVLite loads community plugins. The bridge runs with stand-in ROS
modules, so these tests need neither ROS 2 nor the simulator. Run from the repository root:

    python -m pytest plugins/autodrive_roboracer/test -q
"""

import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("avlite")

from avlite.c10_perception.c11_perception_model import EgoState  # noqa: E402
from avlite.c30_control.c32_control_strategy import ControlStrategy  # noqa: E402
from avlite.c40_execution.c41_world_bridge import WorldBridge  # noqa: E402
from avlite.c50_common.c52_world_sensor_datatypes import Lidar, SensorFrame  # noqa: E402
from avlite.c60_apps.c63_plugins import import_plugin_modules  # noqa: E402

PLUGIN_DIR = Path(__file__).resolve().parents[1]
# The registry looks for the recommended profile at the repository root.
PROFILE = PLUGIN_DIR.parents[1] / "autodrive_roboracer.yaml"
PACKAGE = "avlite.plugins.autodrive_roboracer"


@pytest.fixture(scope="module")
def plugin():
    """Load the plugin exactly as AVLite loads a registered community plugin."""
    import_plugin_modules(str(PLUGIN_DIR), pkg_name="autodrive_roboracer")
    return sys.modules[PACKAGE]


def corridor_scan(half_width=0.8, wall_ahead=None, beams=1080, range_max=10.0):
    """A LaserScan-like message ray-cast in a straight corridor, optionally with a wall across.

    Beams that hit nothing report beyond range_max, as a real Hokuyo does.
    """
    angles = -math.radians(135) + np.arange(beams) * math.radians(270) / beams
    ranges = []
    for angle in angles:
        hits = []
        if abs(math.sin(angle)) > 1e-9:
            hits.append(half_width / abs(math.sin(angle)))
        if wall_ahead is not None and math.cos(angle) > 1e-9:
            distance = wall_ahead / math.cos(angle)
            if abs(distance * math.sin(angle)) <= half_width:
                hits.append(distance)
        nearest = min(hits, default=math.inf)
        ranges.append(nearest if nearest <= range_max else range_max + 55.5)
    return types.SimpleNamespace(ranges=ranges, angle_min=float(angles[0]),
                                 angle_increment=math.radians(270) / beams,
                                 range_min=0.06, range_max=range_max)


def corridor_cloud(**kwargs):
    """The corridor scan converted to sensor-frame points by the bridge's own conversion."""
    from avlite.plugins.autodrive_roboracer.p44_messages import scan_cloud
    return scan_cloud(corridor_scan(**kwargs))


def frame(cloud):
    lidar = Lidar(sensor_name="lidar", points=cloud)
    return SensorFrame(lidars={"lidar": lidar}, primary_lidar_name="lidar")


def test_plugin_registers_its_strategies_with_avlite(plugin):
    assert ControlStrategy.registry["AutoDRIVEFollowTheGap"] is plugin.AutoDRIVEFollowTheGap
    assert WorldBridge.registry["AutoDRIVERoboRacerBridge"] is plugin.AutoDRIVERoboRacerBridge


@pytest.fixture
def car_profile(monkeypatch):
    """Apply the shipped profile's c30_control values, as AVLite does when it loads it."""
    import yaml
    from avlite.c30_control.c39_settings import ControlSettings
    profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    for key, value in profile["c30_control"].items():
        monkeypatch.setattr(ControlSettings, key, value)


def test_profile_selects_the_plugin_and_a_small_car():
    import yaml
    profile = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    execution = profile["c40_execution"]
    assert execution["c40_bridge"] == "AutoDRIVERoboRacerBridge"
    assert execution["c40_controller"] == "AutoDRIVEFollowTheGap"
    assert execution["c41_world_stack_capabilities"] == ["LOCALIZATION"]
    assert profile["c69_apps"]["c62_community_plugins"] == {
        "autodrive_roboracer": "autodrive_roboracer"}
    assert profile["c30_control"]["c35_cruise_velocity"] <= 2.5


def test_controller_builds_with_avlite_default_lookahead(plugin):
    """In a profile made for a full-size car the gap preview is clamped, not rejected."""
    controller = plugin.AutoDRIVEFollowTheGap()
    assert controller.min_lookahead <= controller.racing["gap_preview_min_m"]


def test_controller_drives_down_a_clear_corridor(plugin, car_profile):
    controller = plugin.AutoDRIVEFollowTheGap()
    cmd = controller.control(EgoState(x=0.0, y=0.0, theta=0.0, velocity=0.5),
                             sensors=frame(corridor_cloud()))
    assert abs(cmd.steer) < 0.05
    assert cmd.acceleration > 0


def test_controller_brakes_for_a_wall_ahead(plugin, car_profile):
    controller = plugin.AutoDRIVEFollowTheGap()
    cmd = controller.control(EgoState(x=0.0, y=0.0, theta=0.0, velocity=2.0),
                             sensors=frame(corridor_cloud(wall_ahead=0.6)))
    assert cmd.acceleration < 0


def test_controller_stops_without_a_scan(plugin, car_profile):
    controller = plugin.AutoDRIVEFollowTheGap()
    cmd = controller.control(EgoState(x=0.0, y=0.0, velocity=1.0), sensors=None)
    assert cmd.acceleration <= 0


# Stand-in ROS 2 modules: just enough of rclpy and the message types for the bridge.

class Publisher:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


class Node:
    def __init__(self):
        self.publishers, self.subscriptions, self.timers = {}, {}, []
        self.other_publishers = 0  # throttle publishers in other nodes
        self.destroyed = False

    def count_publishers(self, topic):
        return (topic in self.publishers) + self.other_publishers

    def create_publisher(self, _type, topic, _qos):
        return self.publishers.setdefault(topic, Publisher())

    def create_subscription(self, _type, topic, callback, _qos):
        self.subscriptions[topic] = callback

    def create_timer(self, period, callback, clock=None):
        self.timers.append(callback)

    def destroy_node(self):
        self.destroyed = True


class Executor:
    def add_node(self, node):
        pass

    def spin(self):
        pass  # The tests call the callbacks themselves.

    def shutdown(self, timeout_sec=None):
        pass


def ros_modules():
    node = Node()
    message = types.SimpleNamespace
    mods = {
        "rclpy": types.SimpleNamespace(ok=lambda: True, init=lambda **kwargs: None,
                                       create_node=lambda name: node),
        "rclpy.signals": types.SimpleNamespace(
            SignalHandlerOptions=types.SimpleNamespace(NO=0)),
        "rclpy.clock": types.SimpleNamespace(Clock=lambda clock_type=None: None,
                                             ClockType=types.SimpleNamespace(STEADY_TIME=1)),
        "rclpy.executors": types.SimpleNamespace(SingleThreadedExecutor=Executor),
        "rclpy.qos": types.SimpleNamespace(qos_profile_sensor_data=None),
        "nav_msgs.msg": types.SimpleNamespace(Odometry=message),
        "sensor_msgs.msg": types.SimpleNamespace(LaserScan=message),
        "std_msgs.msg": types.SimpleNamespace(Bool=message, Float32=message),
    }
    return mods, node


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now


@pytest.fixture
def bridge(plugin, monkeypatch):
    mods, node = ros_modules()
    for name, module in mods.items():
        monkeypatch.setitem(sys.modules, name, module)
    module = sys.modules[PACKAGE + ".p41_autodrive_bridge"]
    clock = Clock()
    monkeypatch.setattr(module, "time", clock)
    world = plugin.AutoDRIVERoboRacerBridge(ego_state=EgoState(x=0.0, y=0.0))
    world.test_node, world.test_clock = node, clock
    yield world
    world.close()


def scan_msg(n=270):
    return types.SimpleNamespace(
        ranges=[1.5] * n, angle_min=-math.radians(135), angle_increment=math.radians(270) / n,
        range_min=0.06, range_max=10.0)


def odom_msg(x=1.0, y=2.0, speed=0.5):
    vec = types.SimpleNamespace
    return vec(pose=vec(pose=vec(position=vec(x=x, y=y, z=0.0),
                                 orientation=vec(x=0.0, y=0.0, z=0.0, w=1.0))),
               twist=vec(twist=vec(linear=vec(x=speed, y=0.0, z=0.0))))


def feed(world, prefix="/autodrive/roboracer_1"):
    world.test_node.subscriptions[prefix + "/lidar"](scan_msg())
    world.test_node.subscriptions[prefix + "/odom"](odom_msg())


def throttle_after_tick(world, prefix="/autodrive/roboracer_1"):
    world.test_node.timers[0]()
    return world.test_node.publishers[prefix + "/throttle_command"].sent[-1]


def test_bridge_frame_carries_the_scan_and_the_pose(bridge):
    feed(bridge)
    sensors = bridge.get_sensor_frame()
    assert sensors.lidar is not None and len(sensors.lidar.points) == 270
    assert sensors.lidar.base_to_sensor[0, 3] == pytest.approx(0.2733)
    ego = bridge.get_ego_state()
    assert (ego.x, ego.y, ego.velocity) == (1.0, 2.0, 0.5)


def test_bridge_turns_acceleration_into_throttle(bridge):
    feed(bridge)
    command = types.SimpleNamespace(steer=0.1, acceleration=1.0)
    for _ in range(5):
        bridge.test_clock.now += 0.05
        feed(bridge)
        bridge.control_ego_state(command)
        throttle = throttle_after_tick(bridge)
    assert 0 < throttle <= 0.2
    steering = bridge.test_node.publishers["/autodrive/roboracer_1/steering_command"].sent[-1]
    assert steering == pytest.approx(0.1 / 0.5235987756)


def test_bridge_cuts_throttle_when_commands_stop(bridge):
    feed(bridge)
    bridge.control_ego_state(types.SimpleNamespace(steer=0.0, acceleration=1.0))
    bridge.test_clock.now += 0.6  # no command, scan or odometry for longer than the timeout
    assert throttle_after_tick(bridge) == 0.0
    assert bridge.get_sensor_frame().lidar.points is None


def test_bridge_ignores_commands_on_stale_sensors(bridge):
    bridge.control_ego_state(types.SimpleNamespace(steer=0.0, acceleration=1.0))
    assert throttle_after_tick(bridge) == 0.0


def test_bridge_sends_zero_throttle_when_closed(bridge):
    feed(bridge)
    bridge.close()
    assert bridge.test_node.publishers["/autodrive/roboracer_1/throttle_command"].sent[-1] == 0.0
    assert bridge.test_node.destroyed
    assert type(bridge).live is None


def test_new_bridge_closes_the_previous_one(bridge, plugin):
    second = plugin.AutoDRIVERoboRacerBridge()
    assert bridge.closed and type(bridge).live is second
    second.close()


def test_bridge_yields_to_another_throttle_publisher(bridge):
    feed(bridge)
    bridge.control_ego_state(types.SimpleNamespace(steer=0.2, acceleration=1.0))
    bridge.test_node.other_publishers = 1
    bridge.test_clock.now += 0.05
    assert throttle_after_tick(bridge) == 0.0
    assert "another node" in bridge.last_reason


def test_bridge_without_ros_explains_what_to_do(plugin, monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)  # import rclpy now raises ImportError
    with pytest.raises(RuntimeError, match="needs ROS 2"):
        plugin.AutoDRIVERoboRacerBridge()


def test_avlite_runs_the_shipped_profile_end_to_end(plugin, tmp_path, monkeypatch):
    """AVLite loads the profile, builds the stack and drives the bridge (stand-in ROS)."""
    import shutil
    from avlite.c60_apps.c62_factory import executor_factory, load_stack_settings
    from avlite.c40_execution.c49_settings import ExecutionSettings as E

    config, plugins = tmp_path / "config", tmp_path / "plugins"
    config.mkdir()
    shutil.copytree(PLUGIN_DIR, plugins / "autodrive_roboracer")
    shutil.copy(PROFILE, config / "autodrive_roboracer.yaml")
    monkeypatch.setenv("AVLITE_CONFIG_DIR", str(config))
    monkeypatch.setenv("AVLITE_PLUGINS_DIR", str(plugins))
    mods, node = ros_modules()
    for name, module in mods.items():
        monkeypatch.setitem(sys.modules, name, module)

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
    assert type(executer.world).__name__ == "AutoDRIVERoboRacerBridge"
    assert type(executer.controller).__name__ == "AutoDRIVEFollowTheGap"
    # AVLite re-imports the plugin while building the stack: patch the module the bridge uses.
    clock = Clock()
    monkeypatch.setattr(sys.modules[type(executer.world).__module__], "time", clock)
    executer.world.last_tick = clock.now

    prefix = "/autodrive/roboracer_1"
    executer.reset()
    for _ in range(10):
        clock.now += 0.05  # the bridge's 20 Hz actuator period
        node.subscriptions[prefix + "/lidar"](corridor_scan())
        node.subscriptions[prefix + "/odom"](odom_msg(x=0.0, y=0.0, speed=0.0))
        executer.step(control_dt=E.c40_control_dt, replan_dt=E.c40_replan_dt,
                      sim_dt=E.c40_sim_dt, call_perceive=False,
                      pace_control=False, pace_sim=True)
        node.timers[0]()
    throttle = node.publishers[prefix + "/throttle_command"].sent[-1]
    steering = node.publishers[prefix + "/steering_command"].sent[-1]
    assert 0 < throttle <= 0.2
    assert abs(steering) < 0.1
