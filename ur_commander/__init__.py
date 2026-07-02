"""
UR Commander package initialization.
"""

from .keyboard_ur_robot import KeyboardControl
from .kinematics_types import JointPositions, TaskPose
from .ur_robot_with_robotiq_gripper import URRobotWithRobotiqGripper
from .robot_modes import ROBOT_MODES
from .ur_robot import URRobot

KeyboardURRobot = KeyboardControl

__version__ = "0.1.0"
__author__ = "Alan Mansour"
__email__ = "alama@dtu.com"

__all__ = [
    "URRobot",
    "KeyboardControl",
    "KeyboardURRobot",
    "URRobotWithRobotiqGripper",
    "JointPositions",
    "TaskPose",
    "ROBOT_MODES",
]
