import os
import sys

parent_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(parent_dir)

from ur_commander import URRobot, KeyboardControl
from ur_commander.utilities import load_joint_positions_and_tool_pose_data

# PART 1: Record waypoints using keyboard control
# Initialize robot with custom keyboard control capabilities
robot = URRobot("192.168.1.102")
keyboard_control = KeyboardControl(robot)  # Connect to robot at specified IP

# Start keyboard control mode:
# - Use keyboard to move the robot
# - Press 'l' to record current position as a waypoint
# - Press 'esc' to finish recording and save waypoints to file
keyboard_control.control_tcp_with_keyboard(waypoints_filename="examples/custom_waypoints.json")

# PART 2: Execute recorded waypoints
# Initialize a new robot instance for executing the saved path
robot = URRobot("192.168.1.102")
# Load the previously saved waypoints from the JSON file
data = load_joint_positions_and_tool_pose_data(filename="examples/custom_waypoints.json")
# Move through each saved waypoint in sequence
for i, configuration in enumerate(data):
    # Move the robot linearly to each saved position
    # blocking=True ensures the robot completes each move before starting the next
    robot.movel(configuration["tool_pose"], blocking=True)
