"""
Copyright (c) 2025 Alan Mansour - DALSA

MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""

import logging
import socket
import struct
import time
from typing import List, Tuple, Union
import keyboard

from .kinematics_types import JointPositions, TaskPose
from .logger_config import setup_logger
from .robot_modes import ROBOT_MODES
from .utilities import (
    get_bit_state,
    parse_robot_state,
    receive_robot_state,
    save_joint_positions_and_tool_pose,
)


class URRobot:
    """
    A class to control Universal Robots (UR) robots through primary/secondary interface.

    This class provides methods to control UR robots using primary/secondary interface,
    supporting both joint space and task space control, along with various motion
    commands and state reading capabilities.

    Parameters
    ----------
    ip : str
        The IP address of the UR robot.

    Attributes
    ----------
    ip : str
        The IP address of the robot.
    PRIMARY_PORT : int
        The primary port for robot communication (30001).
    SECONDARY_PORT : int
        The secondary port for robot communication (30002).
    REALTIME_PORT : int
        The realtime port for robot communication (30003).
    socket : socket.socket
        The socket connection to the robot.
    """

    def __init__(self, ip: str, logging_level=logging.INFO) -> None:
        self.ip: str = ip
        self.PRIMARY_PORT: int = 30001
        self.SECONDARY_PORT: int = 30002
        self.REALTIME_PORT: int = 30003
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.settimeout(2.0)
        self.logger = setup_logger(__name__, logging_level)
        try:
            self.socket.connect((self.ip, self.PRIMARY_PORT))
            self.logger.info(f"Connected to UR robot at {self.ip}:{self.PRIMARY_PORT}")
            robot_mode = self.read_robot_mode()
            if ROBOT_MODES.get(robot_mode, "UNKNOWN_MODE") == "ROBOT_MODE_RUNNING":
                self.logger.info("Robot is in RUNNING mode and ready for commands.")
            else:
                self.logger.warning(
                    f"Robot is in {ROBOT_MODES.get(robot_mode, 'UNKNOWN_MODE')} mode. Ensure that the robot is is in mode ROBOT_MODE_RUNNING before sending motion commands."
                )
        except Exception as e:
            self.logger.error(f"Connection failed: {e}")
            self.socket = None

    def send(self, command: str) -> None:
        """
        Send a command to the robot over the socket connection.

        Parameters
        ----------
        command : str
            The command string to send to the robot. Will be encoded as UTF-8
            and a newline will be appended.

        Returns
        -------
        None

        Notes
        -----
        The function will log error messages if the socket is not connected
        or if the send operation fails. It reads back a response from the robot
        to ensure proper TCP connection handling.
        """
        if not self.socket:
            self.logger.error("Socket not connected.")
            return
        try:
            self.socket.sendall((command + "\n").encode("utf-8"))
            # Read at least 79 bytes to ensure TCP closes cleanly if needed
            response = self.socket.recv(1024)
        except Exception as e:
            self.logger.error(f"Failed to send command: {e}")

    def close(self) -> None:
        """
        Close the socket connection to the robot.

        This method properly closes the socket connection and sets it to None.
        Should be called when finished communicating with the robot to release
        system resources.

        Returns
        -------
        None

        Notes
        -----
        Logs status messages about the success or failure of the close operation.
        """
        if self.socket:
            try:
                self.socket.close()
                self.logger.info("Socket closed.")
            except Exception as e:
                self.logger.error(f"Failed to close socket: {e}")
            self.socket = None

    def movej(
        self,
        positions: Union[JointPositions, TaskPose, List[float]],
        a: float = 0.8,
        v: float = 0.5,
        blocking: bool = True,
        timeout: float = 30,
    ) -> None:
        """
        Move the robot to a target position using joint motion.

        Parameters
        ----------
        positions : Union[JointPositions, TaskPose, List[float]]
            Either joint positions or task pose target.
            If JointPositions/List[float]: 6 joint angles in radians
            If TaskPose: [X, Y, Z, Rx, Ry, Rz] pose
        a : float, optional
            Joint acceleration in rad/s^2, by default 0.8
        v : float, optional
            Joint velocity in rad/s, by default 0.5
        blocking : bool, optional
            Whether to block until motion is complete, by default True
        timeout : float, optional
            Maximum time to wait for blocking motion, by default 30 seconds

        Notes
        -----
        The 'p' prefix is automatically added if positions is of type TaskPose
        """
        positions = JointPositions(positions) if isinstance(positions, list) else positions
        prefix = "p" if isinstance(positions, TaskPose) else ""
        command = f"{prefix}{positions}"
        try:
            if blocking:
                self.send("set_digital_out(0, True)")
                self._wait_for_digital_output_state(target_state=True)
                self.send(
                    f"\ndef prog():\nmovej({command}, a={a}, v={v})\nset_digital_out(0, False)\nend\nprog()\n"
                )
                self.logger.debug(
                    f"Sent movej (blocking) with positions={positions}, a={a}, v={v}, timeout={timeout}"
                )
                self._wait_for_digital_output_state(target_state=False, timeout=timeout)
            else:
                self.send(f"movej({command}, a={a}, v={v})")
                self.logger.debug(
                    f"Sent movej (non-blocking) with positions={positions}, a={a}, v={v}"
                )
        except Exception as e:
            self.logger.error(f"Error in movej: {e}")

    def movel(
        self,
        positions: Union[TaskPose, JointPositions, List[float]],
        a: float = 0.1,
        v: float = 0.2,
        blocking: bool = True,
        timeout: float = 30,
    ) -> None:
        """
        Move the robot to a target position using linear motion.

        Parameters
        ----------
        positions : Union[TaskPose, JointPositions, List[float]]
            Either task pose or joint positions target.
            If TaskPose/List[float]: [X, Y, Z, Rx, Ry, Rz] pose
            If JointPositions: 6 joint angles in radians
        a : float, optional
            Tool acceleration in m/s^2, by default 0.1
        v : float, optional
            Tool velocity in m/s, by default 0.2
        blocking : bool, optional
            Whether to block until motion is complete, by default True
        timeout : float, optional
            Maximum time to wait for blocking motion, by default 30 seconds

        Notes
        -----
        The 'p' prefix is automatically added if positions is of type TaskPose
        """
        positions = TaskPose(positions) if isinstance(positions, list) else positions
        prefix = "p" if isinstance(positions, TaskPose) else ""
        command = f"{prefix}{positions}"
        try:
            if blocking:
                self.send("set_digital_out(0, True)")
                self._wait_for_digital_output_state(target_state=True)
                self.send(
                    f"\ndef prog():\nmovel({command}, a={a}, v={v})\nset_digital_out(0, False)\nend\nprog()\n"
                )
                self.logger.debug(
                    f"Sent movel (blocking) with positions={positions}, a={a}, v={v}, timeout={timeout}"
                )
                self._wait_for_digital_output_state(target_state=False, timeout=timeout)
            else:
                self.send(f"movel({command}, a={a}, v={v})")
                self.logger.debug(
                    f"Sent movel (non-blocking) with positions={positions}, a={a}, v={v}"
                )
        except Exception as e:
            self.logger.error(f"Error in movel: {e}")

    def speedj(
        self,
        joint_speeds: List[float],
        a: float = 1.2,
        t: float = 0.1,
        blocking: bool = True,
        timeout: float = 30,
    ) -> None:
        """
        Set joint speeds for velocity control in joint space.

        Parameters
        ----------
        joint_speeds : List[float]
            List of 6 joint speeds in radians/second
        a : float, optional
            Joint acceleration in rad/s^2, by default 1.2
        t : float, optional
            Time in seconds to achieve the desired joint speeds, by default 0.1
        blocking : bool, optional
            Whether to block until motion is complete, by default True
        timeout : float, optional
            Maximum time to wait for blocking motion, by default 30 seconds

        Returns
        -------
        None

        Notes
        -----
        This function uses digital output 0 to synchronize motion when in blocking mode.
        The robot will try to achieve the specified joint speeds within time t.
        """
        try:
            if blocking:
                self.send("set_digital_out(0, True)")
                self._wait_for_digital_output_state(target_state=True)
                self.send(
                    f"def prog(): speedj({joint_speeds}, a={a}, t={t}) set_digital_out(0, False) end prog()"
                )
                self.logger.debug(
                    f"Sent speedj (blocking) with joint_speeds={joint_speeds}, a={a}, t={t}, timeout={timeout}"
                )
                self._wait_for_digital_output_state(target_state=False, timeout=timeout)
            else:
                self.send(f"speedj({joint_speeds}, a={a}, t={t})")
                self.logger.debug(
                    f"Sent speedj (non-blocking) with joint_speeds={joint_speeds}, a={a}, t={t}"
                )
        except Exception as e:
            self.logger.error(f"Error in speedj: {e}")

    def speedl(
        self,
        tool_speed: List[float],
        a: float = 1.2,
        t: float = 0.1,
        blocking: bool = True,
        timeout: float = 30,
    ) -> None:
        """
        Set tool speeds for velocity control in Cartesian space.

        Parameters
        ----------
        tool_speed : List[float]
            List of 6 Cartesian speeds [vx, vy, vz, rx, ry, rz]
            where v* are linear speeds in m/s and r* are angular speeds in rad/s
        a : float, optional
            Tool acceleration in m/s^2, by default 1.2
        t : float, optional
            Time in seconds to achieve the desired tool speed, by default 0.1
        blocking : bool, optional
            Whether to block until motion is complete, by default True
        timeout : float, optional
            Maximum time to wait for blocking motion, by default 30 seconds

        Returns
        -------
        None

        Notes
        -----
        This function uses digital output 0 to synchronize motion when in blocking mode.
        The robot will try to achieve the specified Cartesian speeds within time t.
        """
        try:
            if blocking:
                self.send("set_digital_out(0, True)")
                self._wait_for_digital_output_state(target_state=True)
                self.send(
                    f"def prog(): speedl({tool_speed}, a={a}, t={t}) set_digital_out(0, False) end prog()"
                )
                self.logger.debug(
                    f"Sent speedl (blocking) with tool_speed={tool_speed}, a={a}, t={t}, timeout={timeout}"
                )
                self._wait_for_digital_output_state(target_state=False, timeout=timeout)
            else:
                self.send(f"speedl({tool_speed}, a={a}, t={t})")
                self.logger.debug(
                    f"Sent speedl (non-blocking) with tool_speed={tool_speed}, a={a}, t={t}"
                )
        except Exception as e:
            self.logger.error(f"Error in speedl: {e}")

    def read_robot_state(
        self,
        port: int = 30002,
        include: List[str] = [
            "robot_mode_data",
            "joint_data",
            "tool_data",
            "masterboard_data",
            "cartesian_info",
            "kinematics_info",
            "configuration_data",
            "force_mode_data",
            "additional_info",
            "tool_comm_info",
            "tool_mode_info",
        ],
    ) -> dict:
        """
        Read the complete state of the robot.

        Parameters
        ----------
        port : int, optional
            Port number to read state from, by default 30002
        include : List[str], optional
            List of data packages to include in the response. Available packages:
            - robot_mode_data: Robot mode and safety status
            - joint_data: Joint positions, velocities, currents
            - tool_data: Tool I/O and status
            - masterboard_data: Digital I/O and robot voltage
            - cartesian_info: Tool pose and TCP offsets
            - kinematics_info: DH parameters
            - configuration_data: Joint limits and velocity settings
            - force_mode_data: Force control related data
            - additional_info: Temperature data
            - tool_comm_info: Tool communication status
            - tool_mode_info: Tool output mode settings

        Returns
        -------
        dict
            A dictionary containing the requested robot state data

        Notes
        -----
        This is a low-level function that returns raw robot state data.
        Consider using higher-level functions for specific needs.
        """
        return parse_robot_state(receive_robot_state(self.ip, port), include=include)

    def read_robot_mode(self) -> int:
        """
        Read the current operational mode of the robot.

        Returns
        -------
        int
            An integer representing the robot's mode.
            See the ROBOT_MODES dictionary for mapping between
            integers and human-readable mode names.

        Notes
        -----
        Common robot modes include:
        - ROBOT_MODE_DISCONNECTED
        - ROBOT_MODE_CONFIRM_SAFETY
        - ROBOT_MODE_BOOTING
        - ROBOT_MODE_POWER_OFF
        - ROBOT_MODE_POWER_ON
        - ROBOT_MODE_IDLE
        - ROBOT_MODE_BACKDRIVE
        - ROBOT_MODE_RUNNING
        - ROBOT_MODE_UPDATING_FIRMWARE
        """
        robot_state = self.read_robot_state(include=["robot_mode_data"])
        return robot_state["robot_mode_data"]["robot_mode"]

    def read_joint_and_task_space_data(self) -> Tuple[JointPositions, TaskPose]:
        """
        Efficiently extracts joint positions (q_actual) and tool pose (X, Y, Z, Rx, Ry, Rz)
        from the robot state message without decoding unnecessary fields.

        Returns
        -------
        Tuple[JointPositions, TaskPose]
            Joint positions and tool pose as typed objects.
        """
        message = receive_robot_state(self.ip)
        offset = 5  # Skip 4-byte length and 1-byte message type

        joint_positions = []
        tool_pose = []

        while offset < len(message):
            package_size = struct.unpack("!i", message[offset : offset + 4])[0]
            package_type = struct.unpack("!B", message[offset + 4 : offset + 5])[0]

            if package_type == 1:  # joint_data
                joint_format_str = "!d"  # Only q_actual
                joint_block_size = struct.calcsize("!dddffffB")
                for i in range(6):
                    q_actual = struct.unpack_from(
                        joint_format_str, message, offset + 5 + i * joint_block_size
                    )[0]
                    joint_positions.append(q_actual)

            elif package_type == 4:  # cartesian_info
                tool_pose = list(struct.unpack_from("!6d", message, offset + 5))

            offset += package_size

        if not joint_positions or not tool_pose:
            raise ValueError("Failed to extract joint positions or tool pose")

        return JointPositions(joint_positions), TaskPose(tool_pose)

    def read_digital_io_bits(self) -> Tuple[int, int]:
        """
        Read the current state of all digital inputs and outputs.

        Returns
        -------
        Tuple[int, int]
            A tuple containing (digital_input_bits, digital_output_bits).
            Each integer represents a 32-bit field where each bit
            represents the state of one digital I/O.

        Raises
        ------
        ValueError
            If the masterboard_data package (type 3) is not found in
            the robot's state message.

        Notes
        -----
        To check the state of a specific digital I/O, use:
        (inputs, outputs) = read_digital_io_bits()
        input_state = (inputs >> n) & 1  # For input n
        output_state = (outputs >> n) & 1  # For output n
        """
        message = receive_robot_state(self.ip)
        offset = 5  # Skip the 4-byte length and 1-byte message type

        while offset < len(message):
            package_size = struct.unpack("!i", message[offset : offset + 4])[0]
            package_type = struct.unpack("!B", message[offset + 4 : offset + 5])[0]

            if package_type == 3:  # masterboard_data
                # digital_input_bits and digital_output_bits are the first 8 bytes (2 ints)
                digital_input_bits, digital_output_bits = struct.unpack_from(
                    "!ii", message, offset + 5
                )
                return digital_input_bits, digital_output_bits

            offset += package_size

        raise ValueError("masterboard_data (type 3) not found in message")

    def _wait_for_digital_output_state(
        self,
        index: int = 0,
        target_state: bool = True,
        timeout: float = 10.0,
        poll_interval: float = 0.05,
    ) -> bool:
        """
        Poll digital outputs until specified output reaches target state.

        Parameters
        ----------
        index : int, optional
            The digital output index to monitor, by default 0
        target_state : bool, optional
            True to wait for ON, False to wait for OFF, by default True
        timeout : float, optional
            Maximum time to wait in seconds, by default 10.0
        poll_interval : float, optional
            Time between polls in seconds, by default 0.05

        Returns
        -------
        bool
            True if the target state was reached

        Raises
        ------
        TimeoutError
            If the target state is not reached within the timeout period

        Notes
        -----
        This is an internal method used primarily by motion commands to
        synchronize movements using digital output signaling.
        """
        start_time = time.time()
        self.logger.debug(f"Waiting for DO[{index}] to turn {'ON' if target_state else 'OFF'}")
        while True:
            try:
                _, digital_output_bits = self.read_digital_io_bits()
                current_state = get_bit_state(digital_output_bits, index)
                if current_state == target_state:
                    return True
            except Exception as e:
                self.logger.warning(f"Failed to extract digital output bits: {e}")

            if time.time() - start_time > timeout:
                state_str = "ON" if target_state else "OFF"
                self.logger.error(f"Timeout waiting for DO[{index}] to turn {state_str}")
                raise TimeoutError(f"Timeout waiting for DO[{index}] to turn {state_str}")

            time.sleep(poll_interval)

    def save_current_joint_and_task_space_data(self, filename: str = "waypoints.json") -> None:
        """
        Save the current joint positions and tool pose to a file.

        Parameters
        ----------
        filename : str, optional
            The file to save the data to, by default "waypoints.json"
        """
        joint_positions, tool_pose = self.read_joint_and_task_space_data()
        if joint_positions and tool_pose:
            save_joint_positions_and_tool_pose(joint_positions, tool_pose, filename)
            self.logger.info("Joint positions and tool_pose saved.")
        else:
            self.logger.warning("No joint position or tool_pose data available.")