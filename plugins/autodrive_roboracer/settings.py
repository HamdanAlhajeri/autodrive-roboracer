"""Tunable settings for the AutoDRIVE RoboRacer plugin.

AVLite shows these in the plugin settings window and saves them per profile in
``~/.config/avlite/plugin_autodrive_roboracer.yaml``. The defaults are conservative
simulator values, not measured limits of a real car.
"""

from pydantic import Field

from avlite.c60_apps.c64_settings_schema import SettingsSchema


class PluginSettingsSchema(SettingsSchema):
    # ROS 2 topics of the AutoDRIVE RoboRacer simulator.
    topic_prefix: str = Field(
        default="/autodrive/roboracer_1",
        description="Namespace of the simulator's vehicle topics.")
    reset_topic: str = Field(
        default="/autodrive/reset_command",
        description="Topic on which the simulator announces a reset.")
    # LiDAR mount, measured from the rear axle of the AutoDRIVE RoboRacer model.
    lidar_x_m: float = Field(
        default=0.2733, description="LiDAR position ahead of the rear axle (m).")
    lidar_z_m: float = Field(
        default=0.096, description="LiDAR height above the rear axle (m).")
    sensor_timeout_s: float = Field(
        default=0.5, gt=0, description="Older scans or odometry cut the throttle (s).")
    # Actuator: AVLite's acceleration request becomes a normalized throttle.
    max_speed_mps: float = Field(
        default=2.5, gt=0, description="Hard speed ceiling of the actuator (m/s).")
    max_throttle: float = Field(
        default=0.2, gt=0, le=1, description="Largest normalized throttle sent to the simulator.")
    max_steer_rad: float = Field(
        default=0.5235987756, gt=0, lt=1.5707963,
        description="Steering angle that maps to full steering (rad).")
    speed_kp: float = Field(default=0.01, gt=0, description="Speed loop proportional gain.")
    speed_ki: float = Field(default=0.002, gt=0, description="Speed loop integral gain.")
    feedforward: float = Field(
        default=0.04, gt=0, description="Throttle per m/s of target speed.")
    braking_acceleration_threshold: float = Field(
        default=0.1, gt=0,
        description="Deceleration requests at least this large cut the throttle (m/s^2).")
    max_acceleration_mps2: float = Field(
        default=3.0, gt=0, description="Largest accepted acceleration request (m/s^2).")
    max_deceleration_mps2: float = Field(
        default=3.5, gt=0, description="Largest accepted deceleration request (m/s^2).")
    # Follow the Gap speed limits from path curvature and free distance ahead.
    racing_limits: bool = Field(
        default=True, description="Limit speed by path curvature and free distance ahead.")
    gap_preview_min_m: float = Field(
        default=1.5, gt=0, description="Shortest distance checked when choosing a gap (m).")
    lateral_acceleration_mps2: float = Field(
        default=3.0, gt=0, description="Sideways acceleration limit in turns (m/s^2).")
    braking_deceleration_mps2: float = Field(
        default=1.5, gt=0, description="Deceleration assumed for the stopping distance (m/s^2).")
    reaction_time_s: float = Field(
        default=0.25, gt=0, description="Delay assumed before braking starts (s).")
    clearance_margin_m: float = Field(
        default=0.15, gt=0, description="Distance kept from the nearest obstacle (m).")


# Settings singleton; AVLite assigns its file path from the plugin name when it loads the plugin.
PluginSettings = PluginSettingsSchema()
