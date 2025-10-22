"""
Types for joint space and task space data.
"""

from typing import List, Sequence


class JointPositions(List[float]):
    """
    A class representing joint positions for a 6-DOF robot arm.

    This class extends List[float] to represent the joint angles of a 6-DOF
    robot arm. It ensures that exactly 6 joint values are provided and
    converts all values to floating point numbers.

    Parameters
    ----------
    positions : Sequence[float]
        A sequence of 6 joint angles in radians.

    Raises
    ------
    ValueError
        If the input sequence does not contain exactly 6 values.

    Notes
    -----
    The joint angles are stored in the following order:
    [base, shoulder, elbow, wrist1, wrist2, wrist3]

    Examples
    --------
    >>> joints = JointPositions([0.0, -1.57, 0.0, -1.57, 0.0, 0.0])
    >>> print(joints)
    [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
    """

    def __init__(self, positions: Sequence[float]) -> None:
        """
        Initialize joint positions with 6 values.

        Parameters
        ----------
        positions : Sequence[float]
            A sequence of 6 joint angles in radians.

        Raises
        ------
        ValueError
            If positions does not contain exactly 6 values.
        """
        if len(positions) != 6:
            raise ValueError("JointPositions must contain exactly 6 values")
        super().__init__(float(x) for x in positions)

    def __str__(self) -> str:
        """
        Convert joint positions to string representation.

        Returns
        -------
        str
            String representation of the joint positions list.
        """
        return str(list(self))


class TaskPose(List[float]):
    """
    A class representing a task space pose in 6D space.

    This class extends List[float] to represent a 6D pose consisting of
    position (X, Y, Z) and orientation (Rx, Ry, Rz) in axis-angle representation.

    Parameters
    ----------
    pose : Sequence[float]
        A sequence of 6 values [X, Y, Z, Rx, Ry, Rz] where:
        - X, Y, Z are positions in meters
        - Rx, Ry, Rz are rotations in radians (axis-angle representation)

    Raises
    ------
    ValueError
        If the input sequence does not contain exactly 6 values.

    Notes
    -----
    The pose is stored as [X, Y, Z, Rx, Ry, Rz] where:
    - X, Y, Z: Position in Cartesian space (meters)
    - Rx, Ry, Rz: Orientation in axis-angle representation (radians)

    Examples
    --------
    >>> pose = TaskPose([0.5, 0.0, 0.3, 0.0, 3.14, 0.0])
    >>> print(pose)
    [0.5, 0.0, 0.3, 0.0, 3.14, 0.0]
    """

    def __init__(self, pose: Sequence[float]) -> None:
        """
        Initialize task pose with 6 values.

        Parameters
        ----------
        pose : Sequence[float]
            A sequence of 6 values [X, Y, Z, Rx, Ry, Rz].

        Raises
        ------
        ValueError
            If pose does not contain exactly 6 values.
        """
        if len(pose) != 6:
            raise ValueError("TaskPose must contain exactly 6 values")
        super().__init__(float(x) for x in pose)

    def __str__(self) -> str:
        """
        Convert task pose to string representation.

        Returns
        -------
        str
            String representation of the task pose list.
        """
        return str(list(self))
