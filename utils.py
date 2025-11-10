# -*- coding: utf-8 -*-
"""
Utility Functions Module

This module provides essential mathematical and geometric utilities
for robot kinematics calculations, including transformation matrices,
angle conversions, and rotation operations.
"""

import numpy as np
from typing import Tuple, List, Union, Optional
import config


# ============================================================================
# ANGLE CONVERSION FUNCTIONS
# ============================================================================

def deg2rad(degrees: Union[float, np.ndarray]) -> Union[float, np.ndarray]:
    """
    Convert degrees to radians

    Args:
        degrees: Angle(s) in degrees

    Returns:
        Angle(s) in radians
    """
    return np.deg2rad(degrees)


def rad2deg(radians: Union[float, np.ndarray]) -> Union[float, np.ndarray]:
    """
    Convert radians to degrees

    Args:
        radians: Angle(s) in radians

    Returns:
        Angle(s) in degrees
    """
    return np.rad2deg(radians)


def normalize_angle(angle: float, use_degrees: bool = None) -> float:
    """
    Normalize angle to [-pi, pi] (radians) or [-180, 180] (degrees)

    Args:
        angle: Input angle
        use_degrees: True for degrees, False for radians. If None, uses config setting

    Returns:
        Normalized angle
    """
    if use_degrees is None:
        use_degrees = config.USE_DEGREES

    if use_degrees:
        # Normalize to [-180, 180]
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
    else:
        # Normalize to [-pi, pi]
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi

    return angle


def wrap_to_2pi(angle: float) -> float:
    """
    Wrap angle to [0, 2pi]

    Args:
        angle: Input angle in radians

    Returns:
        Wrapped angle in [0, 2pi]
    """
    return angle % (2 * np.pi)


def wrap_to_360(angle: float) -> float:
    """
    Wrap angle to [0, 360]

    Args:
        angle: Input angle in degrees

    Returns:
        Wrapped angle in [0, 360]
    """
    return angle % 360


# ============================================================================
# ROTATION MATRICES
# ============================================================================

def rot_x(angle: float) -> np.ndarray:
    """
    Rotation matrix around X-axis

    Args:
        angle: Rotation angle (radians or degrees based on config)

    Returns:
        3x3 rotation matrix
    """
    if config.USE_DEGREES:
        angle = deg2rad(angle)

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s, c]
    ])


def rot_y(angle: float) -> np.ndarray:
    """
    Rotation matrix around Y-axis

    Args:
        angle: Rotation angle (radians or degrees based on config)

    Returns:
        3x3 rotation matrix
    """
    if config.USE_DEGREES:
        angle = deg2rad(angle)

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])


def rot_z(angle: float) -> np.ndarray:
    """
    Rotation matrix around Z-axis

    Args:
        angle: Rotation angle (radians or degrees based on config)

    Returns:
        3x3 rotation matrix
    """
    if config.USE_DEGREES:
        angle = deg2rad(angle)

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1]
    ])


def rotation_matrix(axis: str, angle: float) -> np.ndarray:
    """
    General rotation matrix around specified axis

    Args:
        axis: 'x', 'y', or 'z'
        angle: Rotation angle

    Returns:
        3x3 rotation matrix
    """
    axis = axis.lower()
    if axis == 'x':
        return rot_x(angle)
    elif axis == 'y':
        return rot_y(angle)
    elif axis == 'z':
        return rot_z(angle)
    else:
        raise ValueError(f"Invalid axis '{axis}'. Must be 'x', 'y', or 'z'")


def rotation_matrix_from_axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    """
    Create rotation matrix from axis-angle representation (Rodrigues' formula)

    Args:
        axis: 3D unit vector representing rotation axis
        angle: Rotation angle in radians

    Returns:
        3x3 rotation matrix
    """
    if config.USE_DEGREES:
        angle = deg2rad(angle)

    axis = np.array(axis).flatten()
    axis = axis / np.linalg.norm(axis)  # Normalize

    c = np.cos(angle)
    s = np.sin(angle)
    t = 1 - c

    x, y, z = axis

    return np.array([
        [t*x*x + c,    t*x*y - s*z,  t*x*z + s*y],
        [t*x*y + s*z,  t*y*y + c,    t*y*z - s*x],
        [t*x*z - s*y,  t*y*z + s*x,  t*z*z + c]
    ])


# ============================================================================
# TRANSFORMATION MATRICES
# ============================================================================

def trans_x(d: float) -> np.ndarray:
    """
    Translation matrix along X-axis

    Args:
        d: Translation distance

    Returns:
        4x4 homogeneous transformation matrix
    """
    return np.array([
        [1, 0, 0, d],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def trans_y(d: float) -> np.ndarray:
    """
    Translation matrix along Y-axis

    Args:
        d: Translation distance

    Returns:
        4x4 homogeneous transformation matrix
    """
    return np.array([
        [1, 0, 0, 0],
        [0, 1, 0, d],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def trans_z(d: float) -> np.ndarray:
    """
    Translation matrix along Z-axis

    Args:
        d: Translation distance

    Returns:
        4x4 homogeneous transformation matrix
    """
    return np.array([
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, d],
        [0, 0, 0, 1]
    ])


def transform_matrix(translation: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """
    Create 4x4 homogeneous transformation matrix

    Args:
        translation: 3D translation vector [x, y, z]
        rotation: 3x3 rotation matrix

    Returns:
        4x4 homogeneous transformation matrix
    """
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation.flatten()
    return T


def dh_transform_standard(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """
    Standard DH transformation matrix (Craig convention)

    T = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)

    Args:
        theta: Joint angle
        d: Link offset
        a: Link length
        alpha: Link twist

    Returns:
        4x4 homogeneous transformation matrix
    """
    if config.USE_DEGREES:
        theta = deg2rad(theta)
        alpha = deg2rad(alpha)

    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,   sa,     ca,    d],
        [0,   0,      0,     1]
    ])


def dh_transform_modified(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """
    Modified DH transformation matrix (Khalil & Kleinfinger convention)

    T = Rot_x(alpha) * Trans_x(a) * Rot_z(theta) * Trans_z(d)

    Args:
        theta: Joint angle
        d: Link offset
        a: Link length
        alpha: Link twist

    Returns:
        4x4 homogeneous transformation matrix
    """
    if config.USE_DEGREES:
        theta = deg2rad(theta)
        alpha = deg2rad(alpha)

    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    return np.array([
        [ct,    -st,    0,  a],
        [st*ca,  ct*ca, -sa, -sa*d],
        [st*sa,  ct*sa,  ca,  ca*d],
        [0,      0,      0,   1]
    ])


def inverse_transform(T: np.ndarray) -> np.ndarray:
    """
    Compute inverse of a homogeneous transformation matrix

    Args:
        T: 4x4 transformation matrix

    Returns:
        4x4 inverse transformation matrix
    """
    R = T[:3, :3]
    p = T[:3, 3]

    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ p

    return T_inv


# ============================================================================
# EULER ANGLES & RPY
# ============================================================================

def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float,
                           order: str = 'zyx') -> np.ndarray:
    """
    Convert Roll-Pitch-Yaw angles to rotation matrix

    Args:
        roll: Rotation around X-axis
        pitch: Rotation around Y-axis
        yaw: Rotation around Z-axis
        order: Rotation order (default: 'zyx' for standard RPY)

    Returns:
        3x3 rotation matrix
    """
    if config.USE_DEGREES:
        roll = deg2rad(roll)
        pitch = deg2rad(pitch)
        yaw = deg2rad(yaw)

    Rx = rot_x(roll if not config.USE_DEGREES else rad2deg(roll))
    Ry = rot_y(pitch if not config.USE_DEGREES else rad2deg(pitch))
    Rz = rot_z(yaw if not config.USE_DEGREES else rad2deg(yaw))

    if order.lower() == 'zyx':
        return Rz @ Ry @ Rx
    elif order.lower() == 'xyz':
        return Rx @ Ry @ Rz
    else:
        raise ValueError(f"Unsupported rotation order: {order}")


def rotation_matrix_to_rpy(R: np.ndarray, order: str = 'zyx') -> Tuple[float, float, float]:
    """
    Extract Roll-Pitch-Yaw angles from rotation matrix

    Args:
        R: 3x3 rotation matrix
        order: Rotation order (default: 'zyx')

    Returns:
        Tuple of (roll, pitch, yaw) in radians or degrees based on config
    """
    if order.lower() == 'zyx':
        # Check for singularity
        if abs(R[2, 0]) >= 1:
            # Gimbal lock
            yaw = 0
            if R[2, 0] < 0:
                pitch = np.pi / 2
                roll = np.arctan2(R[0, 1], R[0, 2])
            else:
                pitch = -np.pi / 2
                roll = np.arctan2(-R[0, 1], -R[0, 2])
        else:
            pitch = -np.arcsin(R[2, 0])
            roll = np.arctan2(R[2, 1], R[2, 2])
            yaw = np.arctan2(R[1, 0], R[0, 0])

        if config.USE_DEGREES:
            roll = rad2deg(roll)
            pitch = rad2deg(pitch)
            yaw = rad2deg(yaw)

        return roll, pitch, yaw
    else:
        raise ValueError(f"Unsupported rotation order: {order}")


def rotation_matrix_to_euler(R: np.ndarray, order: str = 'zyx') -> Tuple[float, float, float]:
    """
    Extract Euler angles from rotation matrix

    Args:
        R: 3x3 rotation matrix
        order: Euler angle order (e.g., 'zyx', 'xyz')

    Returns:
        Tuple of three Euler angles
    """
    return rotation_matrix_to_rpy(R, order)


# ============================================================================
# QUATERNION OPERATIONS
# ============================================================================

def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """
    Convert rotation matrix to quaternion [w, x, y, z]

    Args:
        R: 3x3 rotation matrix

    Returns:
        Quaternion as numpy array [w, x, y, z]
    """
    trace = np.trace(R)

    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return np.array([w, x, y, z])


def quaternion_to_rotation_matrix(q: np.ndarray) -> np.ndarray:
    """
    Convert quaternion to rotation matrix

    Args:
        q: Quaternion [w, x, y, z]

    Returns:
        3x3 rotation matrix
    """
    w, x, y, z = q

    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
        [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
    ])


# ============================================================================
# POSE REPRESENTATION
# ============================================================================

def extract_position(T: np.ndarray) -> np.ndarray:
    """
    Extract position vector from transformation matrix

    Args:
        T: 4x4 transformation matrix

    Returns:
        3D position vector [x, y, z]
    """
    return T[:3, 3]


def extract_rotation(T: np.ndarray) -> np.ndarray:
    """
    Extract rotation matrix from transformation matrix

    Args:
        T: 4x4 transformation matrix

    Returns:
        3x3 rotation matrix
    """
    return T[:3, :3]


def pose_to_transform(position: np.ndarray, orientation: Union[np.ndarray, str],
                      orientation_type: str = 'rpy') -> np.ndarray:
    """
    Create transformation matrix from position and orientation

    Args:
        position: 3D position vector [x, y, z]
        orientation: Orientation (RPY angles, quaternion, or rotation matrix)
        orientation_type: 'rpy', 'quaternion', or 'matrix'

    Returns:
        4x4 transformation matrix
    """
    if orientation_type == 'rpy':
        roll, pitch, yaw = orientation
        R = rpy_to_rotation_matrix(roll, pitch, yaw)
    elif orientation_type == 'quaternion':
        R = quaternion_to_rotation_matrix(orientation)
    elif orientation_type == 'matrix':
        R = orientation
    else:
        raise ValueError(f"Unknown orientation type: {orientation_type}")

    return transform_matrix(position, R)


def transform_to_pose(T: np.ndarray, orientation_type: str = 'rpy') -> Tuple[np.ndarray, np.ndarray]:
    """
    Extract pose (position and orientation) from transformation matrix

    Args:
        T: 4x4 transformation matrix
        orientation_type: 'rpy', 'quaternion', or 'matrix'

    Returns:
        Tuple of (position, orientation)
    """
    position = extract_position(T)
    R = extract_rotation(T)

    if orientation_type == 'rpy':
        orientation = np.array(rotation_matrix_to_rpy(R))
    elif orientation_type == 'quaternion':
        orientation = rotation_matrix_to_quaternion(R)
    elif orientation_type == 'matrix':
        orientation = R
    else:
        raise ValueError(f"Unknown orientation type: {orientation_type}")

    return position, orientation


# ============================================================================
# DISTANCE & COMPARISON
# ============================================================================

def euclidean_distance(p1: np.ndarray, p2: np.ndarray) -> float:
    """
    Calculate Euclidean distance between two points

    Args:
        p1: First point
        p2: Second point

    Returns:
        Euclidean distance
    """
    return np.linalg.norm(np.array(p1) - np.array(p2))


def angular_distance(q1: np.ndarray, q2: np.ndarray, use_degrees: bool = None) -> float:
    """
    Calculate angular distance between two joint configurations

    Args:
        q1: First joint configuration
        q2: Second joint configuration
        use_degrees: True for degrees, False for radians

    Returns:
        Total angular distance
    """
    if use_degrees is None:
        use_degrees = config.USE_DEGREES

    diff = np.abs(np.array(q1) - np.array(q2))

    # Normalize angles
    if use_degrees:
        diff = np.array([normalize_angle(d, True) for d in diff])
    else:
        diff = np.array([normalize_angle(d, False) for d in diff])

    return np.linalg.norm(diff)


def is_close(a: Union[float, np.ndarray], b: Union[float, np.ndarray],
             tol: float = None) -> bool:
    """
    Check if two values are close within tolerance

    Args:
        a: First value
        b: Second value
        tol: Tolerance (default: from config)

    Returns:
        True if values are close
    """
    if tol is None:
        tol = config.EPSILON

    return np.allclose(a, b, atol=tol, rtol=0)


# ============================================================================
# MATRIX OPERATIONS
# ============================================================================

def skew_symmetric(v: np.ndarray) -> np.ndarray:
    """
    Create skew-symmetric matrix from vector

    Args:
        v: 3D vector [x, y, z]

    Returns:
        3x3 skew-symmetric matrix
    """
    v = np.array(v).flatten()
    return np.array([
        [0, -v[2], v[1]],
        [v[2], 0, -v[0]],
        [-v[1], v[0], 0]
    ])


def pseudo_inverse(J: np.ndarray, damping: float = 0.0) -> np.ndarray:
    """
    Calculate pseudo-inverse (Moore-Penrose) of a matrix

    Args:
        J: Input matrix
        damping: Damping factor for damped least squares (default: 0)

    Returns:
        Pseudo-inverse matrix
    """
    if damping > 0:
        # Damped least squares (Levenberg-Marquardt)
        m, n = J.shape
        if m >= n:
            return np.linalg.inv(J.T @ J + damping**2 * np.eye(n)) @ J.T
        else:
            return J.T @ np.linalg.inv(J @ J.T + damping**2 * np.eye(m))
    else:
        return np.linalg.pinv(J)


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    print("Utility Functions Module - Example Usage\n")

    # Test angle conversions
    print("Angle Conversions:")
    print(f"90 degrees = {deg2rad(90):.4f} radians")
    print(f"pi radians = {rad2deg(np.pi):.4f} degrees")
    print(f"Normalize 370deg = {normalize_angle(370, True):.4f}deg")
    print()

    # Test rotation matrices
    print("Rotation Matrices:")
    R_z90 = rot_z(90)
    print(f"Rotation around Z-axis by 90deg:\n{R_z90}")
    print()

    # Test DH transformation
    print("DH Transformation:")
    T = dh_transform_standard(theta=0, d=0.5, a=1.0, alpha=0)
    print(f"DH Transform (thetatheta=0, d=0.5, a=1.0, theta±=0):\n{T}")
    print()

    # Test pose extraction
    print("Pose Extraction:")
    position = extract_position(T)
    print(f"Position: {position}")
    print()

    # Test RPY conversion
    print("RPY Conversion:")
    R = rpy_to_rotation_matrix(0, 0, 90)
    print(f"RPY (0, 0, 90deg) to matrix:\n{R}")
    rpy = rotation_matrix_to_rpy(R)
    print(f"Back to RPY: {rpy}")
