"""
Forward Kinematics Module

This module computes forward kinematics for robot manipulators using
DH parameters. It calculates end-effector pose and intermediate link
transformations given joint angles.
"""

import numpy as np
from typing import List, Tuple, Dict, Optional, Union
import config
import utils
from d_h_table import DHTable, DHParameter


class ForwardKinematics:
    """
    Forward Kinematics solver for robot manipulators

    Computes end-effector position and orientation from joint angles
    using Denavit-Hartenberg parameters.
    """

    def __init__(self, dh_table: DHTable):
        """
        Initialize Forward Kinematics solver

        Args:
            dh_table: DHTable object containing robot DH parameters
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof
        self.convention = dh_table.convention

        # Cache for intermediate transformations
        self._cache_enabled = config.PerformanceConfig.USE_CACHING
        self._transform_cache = {}
        self._last_joint_values = None

    def compute(self, joint_values: Union[List[float], np.ndarray],
                return_all_transforms: bool = False) -> Union[np.ndarray, Tuple[np.ndarray, List[np.ndarray]]]:
        """
        Compute forward kinematics

        Args:
            joint_values: Joint angles/positions (list or array)
            return_all_transforms: If True, return all intermediate transforms

        Returns:
            If return_all_transforms is False:
                4x4 transformation matrix (base to end-effector)
            If return_all_transforms is True:
                Tuple of (end_effector_transform, list_of_all_transforms)
        """
        joint_values = np.array(joint_values).flatten()

        if len(joint_values) != self.dof:
            raise ValueError(f"Expected {self.dof} joint values, got {len(joint_values)}")

        # Get DH table as numpy array
        dh_array = self.dh_table.to_numpy_array(joint_values.tolist())

        # Start with base transformation (if provided)
        T_current = self.dh_table.base_transform.copy()

        # Compute transformations
        transforms = []

        for i in range(self.dof):
            theta, d, a, alpha = dh_array[i]

            # Compute individual transformation based on convention
            if self.convention == 'standard':
                T_i = utils.dh_transform_standard(theta, d, a, alpha)
            else:  # modified
                T_i = utils.dh_transform_modified(theta, d, a, alpha)

            # Accumulate transformation
            T_current = T_current @ T_i
            transforms.append(T_current.copy())

        # Cache results
        if self._cache_enabled:
            self._last_joint_values = joint_values.copy()
            self._transform_cache = {i: T.copy() for i, T in enumerate(transforms)}

        if return_all_transforms:
            return T_current, transforms
        else:
            return T_current

    def get_end_effector_pose(self, joint_values: Union[List[float], np.ndarray],
                               orientation_type: str = 'rpy') -> Tuple[np.ndarray, np.ndarray]:
        """
        Get end-effector position and orientation

        Args:
            joint_values: Joint angles/positions
            orientation_type: 'rpy', 'quaternion', or 'matrix'

        Returns:
            Tuple of (position [x,y,z], orientation)
        """
        T = self.compute(joint_values)
        return utils.transform_to_pose(T, orientation_type)

    def get_position(self, joint_values: Union[List[float], np.ndarray]) -> np.ndarray:
        """
        Get end-effector position only

        Args:
            joint_values: Joint angles/positions

        Returns:
            3D position vector [x, y, z]
        """
        T = self.compute(joint_values)
        return utils.extract_position(T)

    def get_orientation(self, joint_values: Union[List[float], np.ndarray],
                       orientation_type: str = 'matrix') -> np.ndarray:
        """
        Get end-effector orientation only

        Args:
            joint_values: Joint angles/positions
            orientation_type: 'rpy', 'quaternion', or 'matrix'

        Returns:
            Orientation in specified format
        """
        T = self.compute(joint_values)
        R = utils.extract_rotation(T)

        if orientation_type == 'rpy':
            return np.array(utils.rotation_matrix_to_rpy(R))
        elif orientation_type == 'quaternion':
            return utils.rotation_matrix_to_quaternion(R)
        elif orientation_type == 'matrix':
            return R
        else:
            raise ValueError(f"Unknown orientation type: {orientation_type}")

    def get_link_positions(self, joint_values: Union[List[float], np.ndarray]) -> List[np.ndarray]:
        """
        Get positions of all links (including base and end-effector)

        Args:
            joint_values: Joint angles/positions

        Returns:
            List of 3D position vectors for each link
        """
        _, transforms = self.compute(joint_values, return_all_transforms=True)

        # Base position (after base transform)
        base_pos = utils.extract_position(self.dh_table.base_transform)
        positions = [base_pos]

        # All link positions
        for T in transforms:
            positions.append(utils.extract_position(T))

        return positions

    def get_link_transforms(self, joint_values: Union[List[float], np.ndarray]) -> List[np.ndarray]:
        """
        Get transformation matrices for all links

        Args:
            joint_values: Joint angles/positions

        Returns:
            List of 4x4 transformation matrices from base to each link
        """
        _, transforms = self.compute(joint_values, return_all_transforms=True)
        return transforms

    def get_jacobian(self, joint_values: Union[List[float], np.ndarray],
                     method: str = 'numerical') -> np.ndarray:
        """
        Compute Jacobian matrix

        The Jacobian relates joint velocities to end-effector velocities:
        v = J * q_dot

        Args:
            joint_values: Current joint angles/positions
            method: 'numerical' or 'analytical'

        Returns:
            6xN Jacobian matrix (3 for linear velocity, 3 for angular velocity)
        """
        joint_values = np.array(joint_values).flatten()

        if method == 'numerical':
            return self._compute_jacobian_numerical(joint_values)
        elif method == 'analytical':
            return self._compute_jacobian_analytical(joint_values)
        else:
            raise ValueError(f"Unknown Jacobian method: {method}")

    def _compute_jacobian_numerical(self, joint_values: np.ndarray,
                                   epsilon: float = 1e-6) -> np.ndarray:
        """
        Compute Jacobian using numerical differentiation

        Args:
            joint_values: Current joint configuration
            epsilon: Step size for numerical differentiation

        Returns:
            6xN Jacobian matrix
        """
        J = np.zeros((6, self.dof))

        # Get current pose
        T_current = self.compute(joint_values)
        pos_current = utils.extract_position(T_current)
        R_current = utils.extract_rotation(T_current)

        for i in range(self.dof):
            # Perturb joint i
            q_plus = joint_values.copy()
            q_plus[i] += epsilon

            # Compute perturbed pose
            T_plus = self.compute(q_plus)
            pos_plus = utils.extract_position(T_plus)
            R_plus = utils.extract_rotation(T_plus)

            # Linear velocity (position derivative)
            J[:3, i] = (pos_plus - pos_current) / epsilon

            # Angular velocity (rotation derivative)
            # Using rotation vector approximation
            dR = R_plus @ R_current.T
            axis_angle = utils.rotation_matrix_to_quaternion(dR)
            # Approximate angular velocity
            J[3:, i] = axis_angle[1:] / epsilon  # [x, y, z] components

        return J

    def _compute_jacobian_analytical(self, joint_values: np.ndarray) -> np.ndarray:
        """
        Compute Jacobian analytically using geometric method

        Args:
            joint_values: Current joint configuration

        Returns:
            6xN Jacobian matrix
        """
        J = np.zeros((6, self.dof))

        # Get all link transforms
        _, transforms = self.compute(joint_values, return_all_transforms=True)

        # End-effector position
        p_e = utils.extract_position(transforms[-1])

        # Base frame
        T_base = np.eye(4)

        for i in range(self.dof):
            # Get transformation up to joint i
            if i == 0:
                T_i_minus_1 = T_base
            else:
                T_i_minus_1 = transforms[i-1]

            # Extract z-axis and position of joint i frame
            z_i = T_i_minus_1[:3, 2]
            p_i = utils.extract_position(T_i_minus_1)

            # Check joint type
            joint_type = self.dh_table.dh_params[i].joint_type

            if joint_type == 'revolute':
                # For revolute joint: J_v = z_i � (p_e - p_i), J_� = z_i
                J[:3, i] = np.cross(z_i, p_e - p_i)
                J[3:, i] = z_i
            else:  # prismatic
                # For prismatic joint: J_v = z_i, J_� = 0
                J[:3, i] = z_i
                J[3:, i] = 0

        return J

    def compute_manipulability(self, joint_values: Union[List[float], np.ndarray]) -> float:
        """
        Compute manipulability index (Yoshikawa)

        Measures how far the configuration is from singularities.
        Higher values indicate better manipulability.

        Args:
            joint_values: Current joint configuration

        Returns:
            Manipulability index (scalar)
        """
        J = self.get_jacobian(joint_values)

        # Yoshikawa manipulability index
        w = np.sqrt(np.linalg.det(J @ J.T))

        return w

    def is_singular(self, joint_values: Union[List[float], np.ndarray],
                   threshold: float = None) -> bool:
        """
        Check if configuration is near singularity

        Args:
            joint_values: Current joint configuration
            threshold: Singularity threshold (default from config)

        Returns:
            True if configuration is singular
        """
        if threshold is None:
            threshold = config.ValidationConfig.SINGULARITY_THRESHOLD

        manipulability = self.compute_manipulability(joint_values)
        return manipulability < threshold

    def compute_workspace_limits(self, num_samples: int = 10000,
                                joint_limits: Optional[List[Tuple[float, float]]] = None) -> Dict:
        """
        Compute approximate workspace limits through random sampling

        Args:
            num_samples: Number of random configurations to sample
            joint_limits: Optional joint limits [(min, max), ...]

        Returns:
            Dictionary with workspace bounds {'x': (min, max), 'y': (min, max), 'z': (min, max)}
        """
        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        if len(joint_limits) != self.dof:
            raise ValueError(f"Expected {self.dof} joint limits")

        positions = []

        # Random sampling
        for _ in range(num_samples):
            # Generate random joint values within limits
            q = np.array([np.random.uniform(low, high) for low, high in joint_limits])

            # Compute FK
            pos = self.get_position(q)
            positions.append(pos)

        positions = np.array(positions)

        # Find bounds
        workspace = {
            'x': (np.min(positions[:, 0]), np.max(positions[:, 0])),
            'y': (np.min(positions[:, 1]), np.max(positions[:, 1])),
            'z': (np.min(positions[:, 2]), np.max(positions[:, 2]))
        }

        return workspace

    def clear_cache(self):
        """Clear transformation cache"""
        self._transform_cache = {}
        self._last_joint_values = None

    def __repr__(self) -> str:
        return f"ForwardKinematics(robot='{self.dh_table.name}', dof={self.dof}, convention='{self.convention}')"


# ============================================================================
# CONVENIENCE FUNCTIONS
# ============================================================================

def compute_fk(dh_table: DHTable, joint_values: Union[List[float], np.ndarray]) -> np.ndarray:
    """
    Convenience function to compute forward kinematics

    Args:
        dh_table: DH parameters table
        joint_values: Joint angles/positions

    Returns:
        4x4 end-effector transformation matrix
    """
    fk = ForwardKinematics(dh_table)
    return fk.compute(joint_values)


def compute_position(dh_table: DHTable, joint_values: Union[List[float], np.ndarray]) -> np.ndarray:
    """
    Convenience function to compute end-effector position

    Args:
        dh_table: DH parameters table
        joint_values: Joint angles/positions

    Returns:
        3D position vector [x, y, z]
    """
    fk = ForwardKinematics(dh_table)
    return fk.get_position(joint_values)


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    from d_h_table import create_2dof_planar, create_puma560

    print("=" * 70)
    print("Forward Kinematics Module - Example Usage")
    print("=" * 70)

    # Example 1: 2-DOF Planar Robot
    print("\nExample 1: 2-DOF Planar Robot")
    print("-" * 70)

    robot_2dof = create_2dof_planar()
    fk_2dof = ForwardKinematics(robot_2dof)

    # Home position
    q1 = [0, 0]
    print(f"\nJoint values: {q1}")
    T1 = fk_2dof.compute(q1)
    pos1, orient1 = fk_2dof.get_end_effector_pose(q1)
    print(f"End-effector position: {pos1}")
    print(f"End-effector orientation (RPY): {orient1}")

    # Different configuration
    q2 = [45, 30]
    print(f"\nJoint values: {q2}")
    pos2 = fk_2dof.get_position(q2)
    print(f"End-effector position: {pos2}")

    # Get all link positions
    link_positions = fk_2dof.get_link_positions(q2)
    print(f"\nAll link positions:")
    for i, pos in enumerate(link_positions):
        print(f"  Link {i}: {pos}")

    # Example 2: Jacobian
    print("\n" + "=" * 70)
    print("Example 2: Jacobian Computation")
    print("-" * 70)

    q = [30, 45]
    J = fk_2dof.get_jacobian(q, method='analytical')
    print(f"\nJoint values: {q}")
    print(f"Jacobian (analytical):\n{J}")

    manipulability = fk_2dof.compute_manipulability(q)
    print(f"\nManipulability index: {manipulability:.6f}")
    print(f"Is singular: {fk_2dof.is_singular(q)}")

    # Example 3: PUMA 560
    print("\n" + "=" * 70)
    print("Example 3: PUMA 560 Robot")
    print("-" * 70)

    puma = create_puma560()
    fk_puma = ForwardKinematics(puma)

    q_puma = [0, 0, 0, 0, 0, 0]
    print(f"\nJoint values: {q_puma}")

    pos_puma, orient_puma = fk_puma.get_end_effector_pose(q_puma)
    print(f"End-effector position: {pos_puma}")
    print(f"End-effector orientation (RPY): {orient_puma}")

    # Example 4: Workspace analysis
    print("\n" + "=" * 70)
    print("Example 4: Workspace Analysis (2-DOF)")
    print("-" * 70)

    joint_limits = [(-180, 180), (-180, 180)]
    workspace = fk_2dof.compute_workspace_limits(num_samples=1000, joint_limits=joint_limits)
    print(f"\nWorkspace limits:")
    print(f"  X: [{workspace['x'][0]:.3f}, {workspace['x'][1]:.3f}]")
    print(f"  Y: [{workspace['y'][0]:.3f}, {workspace['y'][1]:.3f}]")
    print(f"  Z: [{workspace['z'][0]:.3f}, {workspace['z'][1]:.3f}]")

    print("\n" + "=" * 70)
