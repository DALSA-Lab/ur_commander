"""
UR Commander package initialization.
"""

from .keyboard_ur_robot import KeyboardControl
from .kinematics_types import JointPositions, TaskPose
from .robotiq_gripper import RobotiqGripper, RobotiqURRobot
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
    "RobotiqURRobot",
    "RobotiqGripper",
    "JointPositions",
    "TaskPose",
    "ROBOT_MODES",
]
