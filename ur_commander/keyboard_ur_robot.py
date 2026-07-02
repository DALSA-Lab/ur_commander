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

import time

import keyboard

from .ur_robot import URRobot


class KeyboardURRobot(URRobot):
    """
    Extended Universal Robot control class with additional custom functionality.

    This class inherits from URRobot and adds custom control methods like
    keyboard-based TCP control. It maintains all the functionality of the
    parent class while adding new interactive control methods.

    Parameters
    ----------
    ip : str
        The IP address of the UR robot to connect to.

    Notes
    -----
    This class extends the base URRobot class to provide more user-friendly
    and interactive control methods, particularly suited for testing and
    development scenarios.
    """

    def __init__(self, ip: str) -> None:
        """
        Initialize the KeyboardURRobot with the given IP address.

        Parameters
        ----------
        ip : str
            The IP address of the UR robot to connect to.
        """
        super().__init__(ip)

    def control_tcp_with_keyboard(
        self,
        linear_speed: float = 0.05,
        angular_speed: float = 0.1,
        a: float = 0.3,
        t: float = 0.5,
        waypoints_filename: str = "waypoints.json",
    ) -> None:
        """
        Control the robot's Tool Center Point (TCP) using keyboard input.

        Provides real-time control of the robot's TCP using keyboard keys:
        - Arrow keys: Control TCP motion in Z/X axes
        - W/S keys: Control TCP motion in Y axis
        - A/D keys: Control TCP rotation around X axis (Rx)
        - L key: Save current joint and task space data
        - ESC key: Exit control mode

        Parameters
        ----------
        speed : float, optional
            Linear velocity for TCP motion in m/s, by default 0.05
        angular_speed : float, optional
            Angular velocity for TCP rotation in rad/s, by default 0.1
        a : float, optional
            Tool acceleration in m/s^2, by default 0.3
        t : float, optional
            Time to achieve speed in seconds, by default 0.5

        Returns
        -------
        None

        Notes
        -----
        The control mapping is as follows:
        - Up/Down arrows: +/- Z axis motion
        - A/D keys: +/- X axis motion
        - W/S keys: -/+ Y axis motion
        - Left/Right arrows: +/- rotation around X axis

        The robot space configurations are saved as a list of waypoints in a JSON file.
        The JSON format is:
        [
            {
                "joint_positions": [j1, j2, j3, j4, j5, j6],
                "tool_pose": [x, y, z, rx, ry, rz]
            },
            ...
        ]

        The function runs in an infinite loop until ESC is pressed.
        When no key is pressed, the robot will stop moving.
        Motion commands are sent using speedl() in non-blocking mode.

        Warning
        -------
        Be cautious when using this function as it provides direct
        real-time control of the robot. Ensure you have a clear
        workspace and are ready to press ESC if needed.
        """
        print("Use arrow keys to move TCP in Z/X, W/S for Y, A/D for Rx. Press ESC to exit.")

        print("TCP position controls:")
        print("  left/right      -> -X / +X")
        print("  up/down         -> -Y / +Y")
        print("  page up/down    -> +Z / -Z")
        print("TCP orientation controls:")
        print("  a/f             -> +Rx / -Rx")
        print("  w/s             -> +Ry / -Ry")
        print("  z/x             -> +Rz / -Rz")
        print("  l               -> Save current joint and task space data")
        print("  ESC             -> quit")

        while True:
            vx, vy, vz, rx, ry, rz = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

            if keyboard.is_pressed("left"):
                vx -= linear_speed
            if keyboard.is_pressed("right"):
                vx += linear_speed
            if keyboard.is_pressed("up"):
                vy -= linear_speed
            if keyboard.is_pressed("down"):
                vy += linear_speed
            if keyboard.is_pressed("page up"):
                vz += linear_speed
            if keyboard.is_pressed("page down"):
                vz -= linear_speed

            if keyboard.is_pressed("a"):
                rx += angular_speed
            if keyboard.is_pressed("d"):
                rx -= angular_speed
            if keyboard.is_pressed("w"):
                ry += angular_speed
            if keyboard.is_pressed("s"):
                ry -= angular_speed
            if keyboard.is_pressed("z"):
                rz += angular_speed
            if keyboard.is_pressed("x"):
                rz -= angular_speed
            if keyboard.is_pressed("l"):
                super().save_current_joint_and_task_space_data(waypoints_filename)
            if keyboard.is_pressed("esc"):
                print("Exiting control loop.")
                break

            xd = [vx, vy, vz, rx, ry, rz]
            if xd:
                self.speedl(xd, a, t, blocking=False)
            else:
                self.speedl([0, 0, 0, 0, 0, 0], a, t, blocking=False)

            time.sleep(0.1)
