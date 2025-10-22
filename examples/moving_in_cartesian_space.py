from ur_commander import URRobot
from ur_commander.utilities import load_joint_positions_and_tool_pose_data

robot = URRobot("192.168.1.102")
data = load_joint_positions_and_tool_pose_data("examples/waypoints.json")
for i, configuration in enumerate(data):
    robot.movel(configuration["tool_pose"], blocking=True)
