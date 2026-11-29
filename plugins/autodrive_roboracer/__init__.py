"""AutoDRIVE RoboRacer plugin for AVLite.

Adds two strategies to AVLite's lists:

- ``AutoDRIVERoboRacerBridge`` (Bridge): drives the AutoDRIVE RoboRacer simulator over ROS 2.
- ``AutoDRIVEFollowTheGap`` (Controller): Follow the Gap tuned for a 1/10-scale race car.
"""

from .p31_follow_the_gap import AutoDRIVEFollowTheGap
from .p41_autodrive_bridge import AutoDRIVERoboRacerBridge
from .settings import PluginSettings

__all__ = ["AutoDRIVEFollowTheGap", "AutoDRIVERoboRacerBridge", "PluginSettings"]
