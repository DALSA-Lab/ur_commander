from pathlib import Path
import textwrap

from ur_commander import URRobotWithRobotiqGripper

robot = URRobotWithRobotiqGripper("192.168.1.102")

robot.gripper_activate()
robot.gripper_open()
robot.gripper_close()
