"""AVLite world bridge for the AutoDRIVE RoboRacer simulator over ROS 2.

The bridge subscribes to the simulator's LiDAR and odometry, gives AVLite the scan and the
simulator's pose (ground-truth localization), and turns AVLite's steering angle and
acceleration into the normalized throttle and steering the simulator expects.

The conversion runs on the bridge's own ROS thread at 20 Hz, not in AVLite's loop. It publishes
zero throttle whenever the last command, scan or odometry is older than ``sensor_timeout_s``, so
the car stops if AVLite stops, stalls or loses its sensors. It also sends zeros when AVLite
exits, when the stack is reloaded and when another node publishes throttle. A process killed
outright (``kill -9``) cannot send anything; the stock AutoDRIVE API then keeps the last
command, so reset the simulator.

ROS 2 (``rclpy``) is imported when the bridge is created, not when AVLite loads the plugin, so
the bridge appears in AVLite's list on machines without ROS and fails with a clear message only
when selected there.
"""

import atexit
import copy
import logging
import math
import threading
import time

import numpy as np

from avlite.c10_perception.c11_perception_model import EGO_AGENT_ID, EgoState, PerceptionModel
from avlite.c40_execution.c41_world_bridge import WorldBridge
from avlite.c50_common.c51_capabilities import StackCapability, WorldCapability
from avlite.c50_common.c52_world_sensor_datatypes import Lidar

from .p43_actuation import Actuation, Limits
from .p44_messages import odom_state, pose_discontinuous, scan_cloud, valid_scan
from .settings import PluginSettings

log = logging.getLogger(__name__)

ROS_MISSING = (
    "AutoDRIVERoboRacerBridge needs ROS 2 (rclpy). Install ROS 2 under /opt/ros (Humble on "
    "Ubuntu 22.04, Jazzy on 24.04); AVLite sources it when it starts. Run AVLite with the "
    "system python3 that ROS 2 uses (3.10 for Humble, 3.12 for Jazzy)."
)


def tell_terminal(message):
    """Write a start-up error straight to the terminal.

    ``avlite headless`` redirects stderr into its dashboard before it builds the stack and does
    not restore it when the build fails, so the exception's message never reaches the user.
    """
    try:
        with open("/dev/tty", "w", encoding="utf-8") as tty:
            tty.write(f"\nAVLite could not start the AutoDRIVE RoboRacer bridge: {message}\n")
    except OSError:
        pass  # no terminal (Windows, CI, a service): the raised exception remains


def actuator_limits(settings=PluginSettings):
    """Actuator limits from the plugin settings."""
    return Limits(
        max_speed=settings.max_speed_mps,
        max_throttle=settings.max_throttle,
        max_steer=settings.max_steer_rad,
        timeout=settings.sensor_timeout_s,
        speed_kp=settings.speed_kp,
        speed_ki=settings.speed_ki,
        feedforward=settings.feedforward,
        braking_acceleration_threshold=settings.braking_acceleration_threshold,
        max_acceleration=settings.max_acceleration_mps2,
        max_deceleration=settings.max_deceleration_mps2,
    )


class AutoDRIVERoboRacerBridge(WorldBridge):
    world_capabilities = frozenset({WorldCapability.LIDAR_2D})
    # The simulator's odometry is the true pose, so it serves as ground-truth localization.
    stack_capabilities = frozenset({StackCapability.LOCALIZATION})

    # The bridge that currently owns the throttle topic. AVLite builds a new bridge when the
    # stack is reloaded without closing the old one, so the new one closes its predecessor.
    live = None

    def __init__(self, ego_state=None, pm=None):
        """Subscribe to the simulator and start the actuator on a background ROS thread."""
        try:
            import rclpy
            from rclpy.clock import Clock, ClockType
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import LaserScan
            from std_msgs.msg import Bool, Float32
        except ImportError as error:
            tell_terminal(ROS_MISSING)
            raise RuntimeError(ROS_MISSING) from error
        previous = AutoDRIVERoboRacerBridge.live
        if previous is not None:
            previous.close()
        self.closed = False
        self._float32 = Float32
        self.settings = PluginSettings
        self.ego_state = ego_state or EgoState(x=0.0, y=0.0, theta=0.0)
        self.perception_model = pm or PerceptionModel(ego_vehicle=self.ego_state)
        self.lock = threading.RLock()
        self.cloud = None
        self.scan_time = self.odom_time = -math.inf
        self.last_pose = None
        self.snapshot_ego = copy.deepcopy(self.ego_state)
        mount = np.eye(4)
        mount[:3, 3] = [self.settings.lidar_x_m, 0.0, self.settings.lidar_z_m]
        self.lidar = Lidar(sensor_name="lidar", base_to_sensor=mount)
        self.actuation = Actuation(actuator_limits())
        self.last_tick = time.monotonic()
        self.last_reason = None

        if not rclpy.ok():
            # Without rclpy's own Ctrl+C handler, ROS stays up long enough for close() to send
            # zero throttle when AVLite exits. The stock AutoDRIVE API holds the last command.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("avlite_autodrive_roboracer_bridge")
        prefix = self.settings.topic_prefix.rstrip("/")
        self.throttle_topic = prefix + "/throttle_command"
        self.throttle = self.node.create_publisher(Float32, self.throttle_topic, 1)
        self.steering = self.node.create_publisher(Float32, prefix + "/steering_command", 1)
        self.node.create_subscription(LaserScan, prefix + "/lidar", self.on_scan,
                                      qos_profile_sensor_data)
        self.node.create_subscription(Odometry, prefix + "/odom", self.on_odom,
                                      qos_profile_sensor_data)
        self.node.create_subscription(Bool, self.settings.reset_topic, self.on_reset, 1)
        # A steady clock keeps the watchdog running if the computer's wall clock changes.
        self.node.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        AutoDRIVERoboRacerBridge.live = self
        log.info("AutoDRIVE RoboRacer bridge on %s: max speed %.2f m/s, max throttle %.2f",
                 prefix, self.settings.max_speed_mps, self.settings.max_throttle)

    # ROS callbacks, on the bridge thread.

    def on_scan(self, msg):
        """Store a usable scan as sensor-frame points; an unusable one makes the scan stale."""
        cloud = scan_cloud(msg) if valid_scan(msg) else None
        now = time.monotonic()
        with self.lock:
            self.cloud = cloud
            self.scan_time = now if cloud is not None else -math.inf
            self.actuation.scan_time = self.scan_time

    def on_odom(self, msg):
        """Update the pose and speed; a jump (teleport or respawn) restarts the actuator."""
        try:
            x, y, theta, speed = odom_state(msg)
        except ValueError:
            with self.lock:
                self.odom_time = -math.inf
                self.last_pose = None
                self.actuation.reset()
            return
        now = time.monotonic()
        with self.lock:
            pose = (x, y, speed, now)
            if pose_discontinuous(self.last_pose, pose):
                self.actuation.reset()
                self.cloud, self.scan_time = None, -math.inf
            self.last_pose = pose
            self.ego_state.x, self.ego_state.y = x, y
            self.ego_state.theta, self.ego_state.velocity = theta, speed
            self.odom_time = now
            self.actuation.receive_speed(speed, now)

    def on_reset(self, msg):
        """The simulator announced a reset: drop sensor history until fresh data arrives."""
        if msg.data:
            self.reset()

    def tick(self):
        """Convert the latest command to throttle and steering, or send zeros when stale.

        Another node publishing throttle (for example this repository's own actuator) would
        fight this one, so the bridge then sends zeros until the other one stops.
        """
        if self.closed:
            return
        now = time.monotonic()
        with self.lock:
            throttle, steering = self.actuation.tick(now, now - self.last_tick)
            reason = self.actuation.reason
            if self.node.count_publishers(self.throttle_topic) > 1:
                self.actuation.reset()
                throttle, steering = 0.0, 0.0
                reason = "another node publishes throttle; stop it to drive"
        self.last_tick = now
        self.publish(throttle, steering)
        if reason != self.last_reason:
            self.last_reason = reason
            log.info("Actuator: %s", reason)

    def publish(self, throttle, steering):
        self.throttle.publish(self._float32(data=float(throttle)))
        self.steering.publish(self._float32(data=float(steering)))

    # WorldBridge interface, called from AVLite's loop.

    def sensors_fresh(self):
        """True while both the scan and the odometry are younger than ``sensor_timeout_s``."""
        cutoff = time.monotonic() - self.settings.sensor_timeout_s
        with self.lock:
            return self.cloud is not None and min(self.scan_time, self.odom_time) > cutoff

    def get_lidar_data(self, agent_id=EGO_AGENT_ID):
        """Latest scan as an N-by-4 sensor-frame cloud, or None when it is stale."""
        if not self.sensors_fresh():
            return None
        with self.lock:
            return self.cloud.copy()

    def get_lidar_sensor(self, agent_id=EGO_AGENT_ID):
        """The LiDAR's mount in the car's rear-axle frame."""
        return self.lidar

    def get_sensor_frame(self, agent_id=EGO_AGENT_ID):
        """Take the scan and the pose together, so one AVLite tick sees a single instant."""
        with self.lock:
            self.snapshot_ego = copy.deepcopy(self.ego_state)
            return super().get_sensor_frame(agent_id)

    def get_ego_state(self):
        """The pose captured with the most recent sensor frame."""
        with self.lock:
            return copy.deepcopy(self.snapshot_ego)

    def control_ego_state(self, cmd, dt=0.05):
        """Pass AVLite's steering (rad) and acceleration (m/s^2) to the actuator.

        Stale sensors are not forwarded; the actuator then times out to zero throttle.
        """
        if not self.sensors_fresh():
            return
        with self.lock:
            self.actuation.receive_command(float(cmd.steer), float(cmd.acceleration),
                                           time.monotonic())

    def teleport_ego(self, x, y, theta=None):
        """The simulator owns the car's pose; AVLite cannot move it."""
        log.warning("AutoDRIVE RoboRacer: teleport is not supported; reset the simulator instead")

    def reset(self):
        """Drop sensor history and actuator state; output stays zero until fresh data arrives."""
        with self.lock:
            self.cloud = None
            self.scan_time = self.odom_time = -math.inf
            self.last_pose = None
            self.actuation.reset()

    def close(self):
        """Send zero throttle, then stop the ROS thread and release the node (once)."""
        if self.closed:
            return
        self.closed = True
        if AutoDRIVERoboRacerBridge.live is self:
            AutoDRIVERoboRacerBridge.live = None
        try:
            for _ in range(3):  # a single message can be lost; zeros are always safe
                self.publish(0.0, 0.0)
        except Exception as error:  # ROS may already be shutting down
            log.warning("Could not send zero throttle on close: %s", error)
        self.executor.shutdown(timeout_sec=2)
        self.thread.join(timeout=2)
        self.node.destroy_node()


def close_live_bridge():
    """At exit (including Ctrl+C) stop the car: the stock AutoDRIVE API holds the last command."""
    if AutoDRIVERoboRacerBridge.live is not None:
        AutoDRIVERoboRacerBridge.live.close()


atexit.register(close_live_bridge)
