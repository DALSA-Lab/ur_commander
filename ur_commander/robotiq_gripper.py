"""
URRobot override for Robotiq gripper control.
"""

from pathlib import Path
import textwrap

from .ur_robot import URRobot


class RobotiqURRobot(URRobot):
    """
    Universal Robot controller extended with Robotiq gripper commands.

    This subclass keeps the robot transport in URRobot and adds only the
    Robotiq-specific behavior needed to load and execute the gripper script.
    """

    def __init__(self, ip: str, script_file: str = "Gripper.script") -> None:
        super().__init__(ip)
        self._script_path = Path(__file__).with_name(script_file)
        self._script = self._script_path.read_text(encoding="utf-8")

    def _build_command(self, action_call: str) -> str:
        body = textwrap.indent(self._script.strip(), "\t")
        return (
            "\ndef prog():\n"
            f"{body}\n"
            f"\t{action_call}\n"
            "\tset_digital_out(0, False)\n"
            "end\n"
            "prog()\n"
        )

    def _execute(self, command: str, blocking: bool, timeout: float) -> None:
        try:
            if blocking:
                self.send("set_digital_out(0, True)")
                self._wait_for_digital_output_state(target_state=True)
                self.send(command)
                self._wait_for_digital_output_state(target_state=False, timeout=timeout)
            else:
                self.send(command)
        except Exception as exc:
            self.logger.error(f"Robotiq gripper error: {exc}")

    def gripper_activate(self, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command("rq_activate_and_wait()"), blocking, timeout)

    def gripper_open(self, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command("rq_open_and_wait()"), blocking, timeout)

    def gripper_close(self, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command("rq_close_and_wait()"), blocking, timeout)

    def gripper_move(self, pos: int, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command(f"rq_move_and_wait({pos})"), blocking, timeout)

    def gripper_set_force(self, force: int, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command(f"rq_set_force({force})"), blocking, timeout)

    def gripper_set_speed(self, speed: int, blocking: bool = True, timeout: float = 30) -> None:
        self._execute(self._build_command(f"rq_set_speed({speed})"), blocking, timeout)

    @staticmethod
    def gripper_mm_to_pos(mm: float, max_mm: float = 145.0) -> int:
        return round((1 - mm / max_mm) * 255)


RobotiqGripper = RobotiqURRobot
