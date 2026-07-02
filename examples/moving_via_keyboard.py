from ur_commander import KeyboardControl, URRobot


def main() -> None:
	robot = URRobot("192.168.1.102")
	keyboard_control = KeyboardControl(robot)
	keyboard_control.control_tcp_with_keyboard()


if __name__ == "__main__":
	main()
