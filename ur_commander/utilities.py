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

import json
import socket
import struct
from typing import Any, Dict, List, Union

from .kinematics_types import JointPositions, TaskPose
from .logger_config import setup_logger

# Set up logger for utilities module
logger = setup_logger("utilities")


def recv_exact(socket: socket.socket, num_bytes: int) -> bytes:
    """
    Receive exactly the specified number of bytes from a socket.

    This function ensures that the exact number of requested bytes is received,
    even if multiple recv() calls are needed. It blocks until all bytes are
    received or the socket is closed.

    Parameters
    ----------
    socket : socket.socket
        The socket to receive data from.
    num_bytes : int
        The exact number of bytes to receive.

    Returns
    -------
    bytes
        The received data as a bytes object.

    Raises
    ------
    ConnectionError
        If the socket is closed before all bytes are received.

    Notes
    -----
    This is a helper function used primarily by the robot state reading functions
    to ensure complete messages are received from the robot controller.
    """
    logger.debug(f"Attempting to receive {num_bytes} bytes from socket")
    buffer = b""
    while len(buffer) < num_bytes:
        chunk = socket.recv(num_bytes - len(buffer))
        if not chunk:
            logger.error("Connection lost: socket closed unexpectedly")
            raise ConnectionError("Socket closed")
        buffer += chunk
        logger.debug(f"Received {len(chunk)} bytes, total: {len(buffer)}/{num_bytes}")
    return buffer


def receive_robot_state(ip: str, port: int = 30002) -> bytes:
    """
    Receive a robot state message from a UR robot.

    Connects to a UR robot and waits for a valid robot state message
    (message type 16). Discards any other message types received.

    Parameters
    ----------
    ip : str
        IP address of the UR robot.
    port : int, optional
        Port number to connect to, by default 30002 (secondary client interface).

    Returns
    -------
    bytes
        The complete robot state message as bytes, including length
        and message type, or empty bytes if an error occurs.

    Notes
    -----
    The robot state message structure is:
    - 4 bytes: message size (including these 4 bytes)
    - 1 byte: message type (16 for robot state)
    - Remaining bytes: robot state data packages

    The function will continue reading messages until it receives
    a message of type 16, discarding other message types.
    """
    logger.debug(f"Connecting to robot at {ip}:{port}")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((ip, port))
            message_type = 0
            while message_type != 16:  # Wait for the correct message type
                try:
                    package_length_byte = recv_exact(s, 4)
                    package_length = struct.unpack("!i", package_length_byte)[0]
                    message_type_byte = s.recv(1)
                    message_type = struct.unpack("!B", message_type_byte)[0]
                    if message_type != 16:
                        # Read and discard the rest of the package
                        _ = recv_exact(s, package_length - 5)
                    else:
                        # We have the correct message type, proceed to read the rest
                        data = recv_exact(s, package_length - 5)
                        full_message = package_length_byte + message_type_byte + data
                        return full_message
                except Exception as e:
                    print(f"[ERROR] Failed to read from socket: {e}")
                    return b""
    except Exception as e:
        logger.error(f"Failed to connect to robot: {e}")
        return b""


def receive_real_time_message(ip: str, port: int = 30003) -> bytes:
    """
    Receive a real-time state message from a UR robot.

    This function connects to the real-time interface of a UR robot
    and receives a single state message. The real-time interface
    provides high-frequency updates (500Hz) with a simplified message
    structure compared to the primary/secondary interfaces.

    Parameters
    ----------
    ip : str
        IP address of the UR robot.
    port : int, optional
        Port number to connect to, by default 30003 (real-time client interface).

    Returns
    -------
    bytes
        The complete real-time state message as bytes, including length,
        or empty bytes if an error occurs.

    Notes
    -----
    The real-time message structure is simpler than the robot state message:
    - 4 bytes: message size (including these 4 bytes)
    - Remaining bytes: real-time data

    This interface is suitable for applications requiring high-frequency
    state updates, such as servo tracking or real-time monitoring.

    Example
    -------
    >>> msg = receive_real_time_message('192.168.1.102')
    >>> if msg:
    ...     # Process real-time data
    ...     pass
    """
    logger.info(f"Connecting to robot real-time interface at {ip}:{port}")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((ip, port))
            logger.debug("Successfully connected to robot real-time interface")

            try:
                message_size_byte = recv_exact(s, 4)
                message_size = struct.unpack("!i", message_size_byte)[0]
                logger.debug(f"Received message size: {message_size} bytes")

                data = recv_exact(s, message_size - 4)
                full_message = message_size_byte + data
                logger.info("Successfully received complete real-time message")
                return full_message
            except Exception as e:
                logger.error(f"Failed to read from real-time socket: {e}")
                return b""
    except Exception as e:
        logger.error(f"Failed to connect to robot real-time interface: {e}")
        return b""


def parse_robot_state(data: bytes, include: List[str]) -> Dict[str, Any]:
    """
    Parse a robot state message into structured data.

    This function parses the binary robot state message from a UR robot
    into a structured dictionary containing the requested data packages.

    Parameters
    ----------
    data : bytes
        The complete robot state message as received from the robot.
    include : List[str]
        List of package names to include in the result. Valid names are:
        - 'robot_mode_data': Robot mode and safety status
        - 'joint_data': Joint positions, velocities, currents
        - 'tool_data': Tool I/O and status
        - 'masterboard_data': Digital I/O and robot voltage
        - 'cartesian_info': Tool pose and TCP offsets
        - 'kinematics_info': DH parameters
        - 'configuration_data': Joint limits and defaults
        - 'force_mode_data': Force control related data
        - 'additional_info': Temperature data
        - 'tool_comm_info': Tool communication config
        - 'tool_mode_info': Tool output mode settings

    Returns
    -------
    Dict[str, Any]
        A dictionary containing the requested data packages.
        Each package is stored under its name key with structured data.

    Notes
    -----
    The message structure follows the UR robot primary/secondary client
    interface specification. Each package in the message has:
    - 4 bytes: package size
    - 1 byte: package type
    - Remaining bytes: package-specific data structure

    Example
    -------
    >>> data = receive_robot_state(robot_ip)
    >>> state = parse_robot_state(data, ['joint_data', 'tool_data'])
    >>> joint_positions = [j['q_actual'] for j in state['joint_data']]
    """
    logger.info(f"Parsing robot state message with requested packages: {include}")
    offset = 5  # Skip initial 4-byte message size and 1-byte message type
    result = {}

    logger.debug(f"Message length: {len(data)} bytes")
    package_types = {
        0: "robot_mode_data",
        1: "joint_data",
        2: "tool_data",
        3: "masterboard_data",
        4: "cartesian_info",
        5: "kinematics_info",
        6: "configuration_data",
        7: "force_mode_data",
        8: "additional_info",
        11: "tool_comm_info",
        12: "tool_mode_info",
    }

    while offset + 5 <= len(data):
        package_size = struct.unpack("!i", data[offset : offset + 4])[0]
        package_type = struct.unpack("!B", data[offset + 4 : offset + 5])[0]
        package_data = data[offset + 5 : offset + package_size]

        name = package_types.get(package_type, f"unknown_{package_type}")
        logger.debug(f"Found package type {package_type} ({name}), size: {package_size} bytes")

        if name in include:
            if name == "robot_mode_data":
                format_str = "!Q???????BBdddB"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "timestamp": parsed[0],
                    "is_real_robot_connected": parsed[1],
                    "is_real_robot_enabled": parsed[2],
                    "is_robot_power_on": parsed[3],
                    "is_emergency_stopped": parsed[4],
                    "is_protective_stopped": parsed[5],
                    "is_program_running": parsed[6],
                    "is_program_paused": parsed[7],
                    "robot_mode": parsed[8],
                    "control_mode": parsed[9],
                    "target_speed_fraction": parsed[10],
                    "speed_scaling": parsed[11],
                    "target_speed_fraction_limit": parsed[12],
                    "reserved": parsed[13],
                }

            elif name == "joint_data":
                joint_format_str = "!dddffffB"
                joints = []
                joint_size = struct.calcsize(joint_format_str)
                for i in range(6):
                    start = i * joint_size
                    end = start + joint_size
                    joint = struct.unpack(joint_format_str, package_data[start:end])
                    joints.append(
                        {
                            "q_actual": joint[0],
                            "q_target": joint[1],
                            "qd_actual": joint[2],
                            "I_actual": joint[3],
                            "V_actual": joint[4],
                            "T_motor": joint[5],
                            "joint_mode": joint[7],
                        }
                    )
                result[name] = joints

            elif name == "tool_data":
                format_str = "!BBddfBffB"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "analog_input_range_0": parsed[0],
                    "analog_input_range_1": parsed[1],
                    "analog_input_0": parsed[2],
                    "analog_input_1": parsed[3],
                    "tool_voltage_48V": parsed[4],
                    "tool_output_voltage": parsed[5],
                    "tool_current": parsed[6],
                    "tool_temperature": parsed[7],
                    "tool_mode": parsed[8],
                }

            elif name == "masterboard_data":
                # Unpack fixed fields up to euromap67_installed
                format_str = "!iiBBddbbddffffBBb"
                total_data_size = struct.calcsize(format_str)
                parsed = struct.unpack(format_str, package_data[:total_data_size])

                result[name] = {
                    "digital_input_bits": parsed[0],
                    "digital_output_bits": parsed[1],
                    "analog_input_range_0": parsed[2],
                    "analog_input_range_1": parsed[3],
                    "analog_input_0": parsed[4],
                    "analog_input_1": parsed[5],
                    "analog_output_domain_0": parsed[6],
                    "analog_output_domain_1": parsed[7],
                    "analog_output_0": parsed[8],
                    "analog_output_1": parsed[9],
                    "masterboard_temperature": parsed[10],
                    "robot_voltage_48V": parsed[11],
                    "robot_current": parsed[12],
                    "master_io_current": parsed[13],
                    "safety_mode": parsed[14],
                    "in_reduced_mode": parsed[15],
                    "euromap67_installed": parsed[16],
                }

                # Conditionally unpack Euromap fields
                if result[name]["euromap67_installed"]:
                    euromap_format_str = "!IIff"
                    euromap_data_size = struct.calcsize(euromap_format_str)
                    euromap_parsed = struct.unpack(
                        euromap_format_str,
                        package_data[total_data_size : total_data_size + euromap_data_size],
                    )
                    result[name].update(
                        {
                            "euromap_input_bits": euromap_parsed[0],
                            "euromap_output_bits": euromap_parsed[1],
                            "euromap_voltage_24V": euromap_parsed[2],
                            "euromap_current": euromap_parsed[3],
                        }
                    )
                    total_data_size = total_data_size + euromap_data_size

                # Unpack remaining fields
                format_str = "!IBBB"
                remaining_data_size = struct.calcsize(format_str)
                remaining_parsed = struct.unpack(
                    format_str,
                    package_data[total_data_size : total_data_size + remaining_data_size],
                )
                result[name].update(
                    {
                        "reserved_1": remaining_parsed[0],
                        "operational_mode_selector_input": remaining_parsed[1],
                        "three_position_enabling_device_input": remaining_parsed[2],
                        "reserved_2": remaining_parsed[3],
                    }
                )
                total_data_size = total_data_size + remaining_data_size

            elif name == "cartesian_info":
                format_str = "!12d"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "X": parsed[0],
                    "Y": parsed[1],
                    "Z": parsed[2],
                    "Rx": parsed[3],
                    "Ry": parsed[4],
                    "Rz": parsed[5],
                    "TCPOffsetX": parsed[6],
                    "TCPOffsetY": parsed[7],
                    "TCPOffsetZ": parsed[8],
                    "TCPOffsetRx": parsed[9],
                    "TCPOffsetRy": parsed[10],
                    "TCPOffsetRz": parsed[11],
                }

            elif name == "kinematics_info":
                joint_format_str = "!Idddd"
                joints = []
                joint_size = struct.calcsize(joint_format_str)
                for i in range(6):
                    start = i * joint_size
                    end = start + joint_size
                    joint = struct.unpack(joint_format_str, package_data[start:end])
                    joints.append(
                        {
                            "checksum": joint[0],
                            "DHtheta": joint[1],
                            "DHa": joint[2],
                            "Dhd": joint[3],
                            "Dhalpha": joint[4],
                        }
                    )

                calibration_status_format_str = "!I"
                calibration_status = struct.unpack(
                    calibration_status_format_str,
                    package_data[6 * joint_size : 6 * joint_size + 4],
                )[0]
                result[name] = {
                    "joints": joints,
                    "calibration_status": calibration_status,
                }

            elif name == "configuration_data":
                joint_limit_format_str = "!dd"
                joints_limit = []
                joint_limit_size = struct.calcsize(joint_limit_format_str)

                for i in range(6):
                    start = i * joint_limit_size
                    end = start + joint_limit_size
                    joint_limit = struct.unpack(joint_limit_format_str, package_data[start:end])
                    joints_limit.append(
                        {
                            "joint_min_limit": joint_limit[0],
                            "joint_max_limit": joint_limit[1],
                        }
                    )
                package_data = package_data[end:]
                result[name] = {"joints_limit": joints_limit}

                joint_max_speed_format_str = "!dd"
                joints_max_speed = []
                joint_max_speed_size = struct.calcsize(joint_max_speed_format_str)

                for i in range(6):
                    start = i * joint_max_speed_size
                    end = start + joint_max_speed_size
                    joint_max_speed = struct.unpack(
                        joint_max_speed_format_str, package_data[start:end]
                    )
                    joints_max_speed.append(
                        {
                            "joint_max_speed": joint_max_speed[0],
                            "joint_max_acceleration": joint_max_speed[1],
                        }
                    )
                package_data = package_data[end:]
                result[name].update({"joints_max_speed": joints_max_speed})

                joint_default_format_str = "!dd"
                joint_default_size = struct.calcsize(joint_default_format_str)
                joint_default = struct.unpack(
                    joint_default_format_str, package_data[:joint_default_size]
                )
                package_data = package_data[joint_default_size:]
                result[name].update(
                    {
                        "v_joint_default": joint_default[0],
                        "a_joint_default": joint_default[1],
                    }
                )

                tool_default_format_str = "!dd"
                tool_default_size = struct.calcsize(tool_default_format_str)
                tool_default = struct.unpack(
                    tool_default_format_str, package_data[:tool_default_size]
                )
                package_data = package_data[tool_default_size:]
                result[name].update(
                    {
                        "v_tool_default": tool_default[0],
                        "a_tool_default": tool_default[1],
                    }
                )

                # eqRadius
                eq_radius_format_str = "!d"
                eq_radius_size = struct.calcsize(eq_radius_format_str)
                eq_radius = struct.unpack(eq_radius_format_str, package_data[:eq_radius_size])[0]
                package_data = package_data[eq_radius_size:]
                result[name].update({"eq_radius": eq_radius})

                # DHa
                dha_format_str = "!6d"
                dha_size = struct.calcsize(dha_format_str)
                dha = struct.unpack(dha_format_str, package_data[:dha_size])
                package_data = package_data[dha_size:]
                result[name].update({"DHa": dha})

                # DHd
                dhd_format_str = "!6d"
                dhd_size = struct.calcsize(dhd_format_str)
                dhd = struct.unpack(dhd_format_str, package_data[:dhd_size])
                package_data = package_data[dhd_size:]
                result[name].update({"DHd": dhd})

                # DHalpha
                dhalpha_format_str = "!6d"
                dhalpha_size = struct.calcsize(dhalpha_format_str)
                dhalpha = struct.unpack(dhalpha_format_str, package_data[:dhalpha_size])
                package_data = package_data[dhalpha_size:]
                result[name].update({"DHalpha": dhalpha})

                # DHtheta
                dhtheta_format_str = "!6d"
                dhtheta_size = struct.calcsize(dhtheta_format_str)
                dhtheta = struct.unpack(dhtheta_format_str, package_data[:dhtheta_size])
                package_data = package_data[dhtheta_size:]
                result[name].update({"DHtheta": dhtheta})

                # Remaining int32 fields
                int_fields_format_str = "!4i"
                int_fields_size = struct.calcsize(int_fields_format_str)
                int_fields = struct.unpack(int_fields_format_str, package_data[:int_fields_size])
                package_data = package_data[int_fields_size:]
                result[name].update(
                    {
                        "masterboard_version": int_fields[0],
                        "controller_box_type": int_fields[1],
                        "robot_type": int_fields[2],
                        "robot_sub_type": int_fields[3],
                    }
                )

            elif name == "force_mode_data":
                format_str = "!7d"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "Fx": parsed[0],
                    "Fy": parsed[1],
                    "Fz": parsed[2],
                    "Frx": parsed[3],
                    "Fry": parsed[4],
                    "Frz": parsed[5],
                    "robot_dexterity": parsed[6],
                }

            elif name == "additional_info":
                format_str = "!B??B"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "tp_button_state": parsed[0],
                    "freedrive_button_enabled": parsed[1],
                    "io_enabled_freedrive": parsed[2],
                    "reserved": parsed[3],
                }

            elif name == "tool_comm_info":
                format_str = "!?iiiff"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "tool_communication_is_enabled": parsed[0],
                    "baudRate": parsed[1],
                    "parity": parsed[2],
                    "stop_bits": parsed[3],
                    "rx_idle_chars": parsed[4],
                    "tx_idle_chars": parsed[5],
                }

            elif name == "tool_mode_info":
                format_str = "!BBB"
                parsed = struct.unpack(format_str, package_data[: struct.calcsize(format_str)])
                result[name] = {
                    "output_mode": parsed[0],
                    "digital_output_mode_output_0": parsed[1],
                    "digital_output_mode_output_1": parsed[2],
                }

        offset += package_size

    return result


def save_joint_positions_and_tool_pose(
    joint_positions: JointPositions,
    tool_pose: TaskPose,
    filename: str = "waypoints.json",
) -> None:
    """
    Save joint positions and tool pose to a JSON file.

    This function saves robot configurations as a list of waypoints in a JSON file.
    Each waypoint contains both joint positions and the corresponding tool pose.

    Parameters
    ----------
    joint_positions : JointPositions
        The joint positions (6 joint angles in radians).
    tool_pose : TaskPose
        The tool pose [X, Y, Z, Rx, Ry, Rz] where XYZ are in meters
        and rotations are in radians.
    filename : str, optional
        Path to the JSON file to save the data, by default "waypoints.json".

    Notes
    -----
    The data is appended to existing waypoints if the file exists.
    The JSON format is:
    [
        {
            "joint_positions": [j1, j2, j3, j4, j5, j6],
            "tool_pose": [x, y, z, rx, ry, rz]
        },
        ...
    ]

    Example
    -------
    >>> joints = JointPositions([0.0, -1.57, 0.0, -1.57, 0.0, 0.0])
    >>> pose = TaskPose([0.5, 0.0, 0.3, 0.0, 3.14, 0.0])
    >>> save_joint_positions_and_tool_pose(joints, pose)
    """
    logger.info(f"Saving waypoint to {filename}")
    try:
        data = load_joint_positions_and_tool_pose_data(filename)
        # Append new entry
        data.append({"joint_positions": list(joint_positions), "tool_pose": list(tool_pose)})

        logger.debug(f"Current joint positions to save: {joint_positions}")
        logger.debug(f"Current end-effector pose to save: {tool_pose}")

        # Save updated data
        with open(filename, "w") as f:
            json.dump(data, f)
            logger.info(f"Successfully saved waypoint data to {filename}")
    except Exception as e:
        logger.error(f"Failed to save waypoint data to file: {e}")
        raise


def load_joint_positions_and_tool_pose_data(
    filename: str = "waypoints.json",
) -> List[Dict[str, Union[JointPositions, TaskPose]]]:
    """
    Load robot waypoints data from a JSON file.

    This function loads previously saved robot configurations from a JSON file.
    Each configuration contains both joint positions and the corresponding tool pose.

    Parameters
    ----------
    filename : str, optional
        Path to the JSON file to load the data from, by default "waypoints.json"

    Returns
    -------
    List[Dict[str, Union[JointPositions, TaskPose]]]
        List of dictionaries, each containing:
        - 'joint_positions': JointPositions - 6 joint angles in radians
        - 'tool_pose': TaskPose - [X, Y, Z, Rx, Ry, Rz] pose

    Notes
    -----
    The function expects the JSON file to contain a list of objects with
    'joint_positions' and 'tool_pose' fields, each containing 6 values.
    Raw values from the file are automatically converted to JointPositions
    and TaskPose objects.

    Example
    -------
    >>> data = load_joint_positions_and_tool_pose_data()
    >>> for waypoint in data:
    ...     joints = waypoint['joint_positions']  # JointPositions object
    ...     pose = waypoint['tool_pose']         # TaskPose object

    Raises
    ------
    FileNotFoundError
        If the specified file doesn't exist.
    json.JSONDecodeError
        If the file contains invalid JSON data.
    ValueError
        If the data format is incorrect or values are missing.
    """
    logger.info(f"Loading waypoints from {filename}")
    try:
        with open(filename, "r") as f:
            raw_data = json.load(f)
            logger.debug(f"Successfully loaded raw data from {filename}")

            # Convert lists to typed objects
            typed_data = []
            for i, entry in enumerate(raw_data):
                jp = JointPositions(entry["joint_positions"])
                tp = TaskPose(entry["tool_pose"])
                typed_data.append({"joint_positions": jp, "tool_pose": tp})
                logger.debug(f"Processed waypoint {i}: JP={jp}, TP={tp}")

            logger.info(f"Successfully loaded {len(typed_data)} waypoints")
            return typed_data
    except FileNotFoundError:
        logger.warning(f"File {filename} not found. Returning empty list.")
        return []
    except json.JSONDecodeError as e:
        logger.error(f"Invalid JSON format in {filename}: {e}")
        return []
    except Exception as e:
        logger.error(f"Failed to load waypoints from {filename}: {e}")
        return []


def list_saved_joint_positions_and_pose_data(data: List[dict]):
    """
    Print a formatted list of saved joint positions and tool poses.

    Parameters
    ----------
    data : List[dict]
        List of dictionaries containing joint positions and tool poses
    """
    logger.info(f"Listing {len(data)} saved waypoints")
    for i, entry in enumerate(data):
        logger.info(f"Entry {i}:")
        logger.info(f"  Joint positions (radians): {entry['joints']}")
        logger.info(f"  Tool pose: {entry['pose']}")


def get_bit_state(bits: int, index: int) -> bool:
    """
    Get the state of a specific bit in an integer.

    This utility function extracts the state of a single bit from
    an integer value, commonly used for checking digital I/O states.

    Parameters
    ----------
    bits : int
        The integer containing the bit fields (e.g., digital I/O states).
    index : int
        The index of the bit to check (0-based).

    Returns
    -------
    bool
        True if the bit is 1, False if it's 0.

    Examples
    --------
    >>> digital_outputs = 0b00000110  # Outputs 1 and 2 are ON
    >>> get_bit_state(digital_outputs, 1)
    True
    >>> get_bit_state(digital_outputs, 0)
    False
    """
    logger.debug(f"Checking bit {index} in value {bits:b}")
    result = (bits >> index) & 1 == 1
    logger.debug(f"Bit {index} state: {result}")
    return result
