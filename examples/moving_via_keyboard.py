from ur_commander import KeyboardControl, URRobot

robot = URRobot("192.168.1.102")
keyboard_control = KeyboardControl(robot)
keyboard_control.control_tcp_with_keyboard()
