"""
Robotics Toolkit - Complete Library for Robot Kinematics and Motor Selection

This library provides a comprehensive set of tools for robot arm analysis:
- Forward Kinematics (FK)
- Inverse Kinematics (IK) with multiple solvers
- Motor Selection and Torque Calculation
- DH Parameter Management
- Trajectory Planning
- 3D Visualization

Usage:
    from robotics_toolkit import RoboticsToolkit

    # Create robot from DH parameters
    robot = RoboticsToolkit.create_robot_from_dh(dh_params, convention='modified')

    # Forward Kinematics
    position = robot.forward_kinematics([0, 45, 90, 0, 0, 0])

    # Inverse Kinematics
    solutions = robot.inverse_kinematics([0.5, 0.3, 0.2])

    # Motor Selection
    motor_specs = robot.calculate_motor_torques(link_masses, payload, config)

Author: Robot Analysis Toolkit
Version: 2.0
"""

import numpy as np
from typing import List, Tuple, Optional, Dict, Union
from dataclasses import dataclass
import warnings

# Import core modules
from d_h_table import DHTable, DHParameter, get_robot
from fk import ForwardKinematics
from invk import InverseKinematics, IKSolution
from motor_selection import MotorSelector
from visualization import RobotVisualizer
from trajectory_planning import TrajectoryPlanner
import utils


@dataclass
class RobotConfiguration:
    """Robot configuration dataclass"""
    name: str
    dof: int
    dh_params: List[DHParameter]
    convention: str
    base_transform: Optional[np.ndarray] = None
    joint_limits: Optional[List[Tuple[float, float]]] = None


class RoboticsToolkit:
    """
    Main robotics toolkit class providing unified API for all operations

    Example:
        >>> from robotics_toolkit import RoboticsToolkit
        >>>
        >>> # Load preset robot
        >>> toolkit = RoboticsToolkit.from_preset('ur5')
        >>>
        >>> # Forward Kinematics
        >>> position = toolkit.fk([0, 45, 90, 0, 0, 0])
        >>> print(f"End-effector position: {position}")
        >>>
        >>> # Inverse Kinematics
        >>> solutions = toolkit.ik([0.5, 0.3, 0.2], num_attempts=10)
        >>> print(f"Found {len(solutions)} solutions")
        >>>
        >>> # Motor Selection
        >>> link_masses = [5.0, 3.0, 2.0, 1.0, 0.5, 0.3]  # kg
        >>> payload = 2.0  # kg
        >>> torques = toolkit.calculate_motor_torques(link_masses, payload)
        >>> print(f"Required torques: {torques}")
    """

    def __init__(self, dh_table: DHTable):
        """
        Initialize toolkit with DH table

        Args:
            dh_table: DHTable object containing robot parameters
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof
        self.convention = dh_table.convention

        # Initialize solvers
        self.fk_solver = ForwardKinematics(dh_table)
        self.ik_solver = InverseKinematics(dh_table, self.fk_solver)
        self.motor_selector = MotorSelector()  # Motor selector is standalone
        self.visualizer = RobotVisualizer(dh_table)
        self.trajectory_planner = TrajectoryPlanner(dh_table, self.fk_solver)

    # ========================================================================
    # FACTORY METHODS
    # ========================================================================

    @classmethod
    def from_preset(cls, robot_name: str) -> 'RoboticsToolkit':
        """
        Create toolkit from preset robot

        Args:
            robot_name: Name of preset robot ('ur3', 'ur5', 'ur10', etc.)

        Returns:
            RoboticsToolkit instance

        Example:
            >>> toolkit = RoboticsToolkit.from_preset('ur5')
        """
        dh_table = get_robot(robot_name)
        return cls(dh_table)

    @classmethod
    def from_dh_params(cls, dh_params: List[DHParameter],
                       convention: str = 'modified',
                       name: str = "Custom Robot",
                       base_transform: Optional[np.ndarray] = None) -> 'RoboticsToolkit':
        """
        Create toolkit from DH parameters

        Args:
            dh_params: List of DH parameters
            convention: 'standard' or 'modified'
            name: Robot name
            base_transform: Optional 4x4 base transformation matrix

        Returns:
            RoboticsToolkit instance

        Example:
            >>> from d_h_table import DHParameter
            >>> dh_params = [
            ...     DHParameter(theta=0, d=0.1, a=0.5, alpha=0, joint_type='revolute'),
            ...     DHParameter(theta=0, d=0, a=0.4, alpha=0, joint_type='revolute'),
            ... ]
            >>> toolkit = RoboticsToolkit.from_dh_params(dh_params)
        """
        dh_table = DHTable(dh_params, convention=convention, name=name,
                          base_transform=base_transform)
        return cls(dh_table)

    @classmethod
    def from_json(cls, json_path: str) -> 'RoboticsToolkit':
        """
        Load robot from JSON file

        Args:
            json_path: Path to JSON file

        Returns:
            RoboticsToolkit instance
        """
        dh_table = DHTable.load_from_file(json_path)
        return cls(dh_table)

    # ========================================================================
    # FORWARD KINEMATICS
    # ========================================================================

    def fk(self, joint_values: Union[List[float], np.ndarray],
           return_pose: bool = False) -> Union[np.ndarray, Tuple[np.ndarray, np.ndarray]]:
        """
        Compute forward kinematics

        Args:
            joint_values: Joint angles/positions (degrees)
            return_pose: If True, return (position, orientation_rpy)

        Returns:
            If return_pose=False: position (3D array)
            If return_pose=True: (position, orientation_rpy) tuple

        Example:
            >>> position = toolkit.fk([0, 45, 90, 0, 0, 0])
            >>> print(position)  # [x, y, z]
            >>>
            >>> pos, orient = toolkit.fk([0, 45, 90, 0, 0, 0], return_pose=True)
            >>> print(f"Position: {pos}, Orientation: {orient}")
        """
        if return_pose:
            return self.fk_solver.get_end_effector_pose(joint_values, orientation_type='rpy')
        else:
            return self.fk_solver.get_position(joint_values)

    def fk_transform(self, joint_values: Union[List[float], np.ndarray]) -> np.ndarray:
        """
        Get full transformation matrix

        Args:
            joint_values: Joint angles/positions (degrees)

        Returns:
            4x4 transformation matrix
        """
        return self.fk_solver.compute(joint_values)

    def get_link_positions(self, joint_values: Union[List[float], np.ndarray]) -> List[np.ndarray]:
        """
        Get positions of all links

        Args:
            joint_values: Joint angles/positions (degrees)

        Returns:
            List of 3D positions [Base, J1, J2, ..., EE]
        """
        return self.fk_solver.get_link_positions(joint_values)

    def get_jacobian(self, joint_values: Union[List[float], np.ndarray]) -> np.ndarray:
        """
        Compute Jacobian matrix

        Args:
            joint_values: Joint angles/positions (degrees)

        Returns:
            6xN Jacobian matrix
        """
        return self.fk_solver.get_jacobian(joint_values)

    # ========================================================================
    # INVERSE KINEMATICS
    # ========================================================================

    def ik(self, target_position: Union[List[float], np.ndarray],
           target_orientation: Optional[Union[List[float], np.ndarray]] = None,
           method: str = 'numerical',
           num_attempts: int = 5) -> List[IKSolution]:
        """
        Solve inverse kinematics

        Args:
            target_position: Target position [x, y, z] in meters
            target_orientation: Optional target orientation (RPY in radians)
            method: 'numerical' or 'optimization'
            num_attempts: Number of random initial guesses

        Returns:
            List of IKSolution objects, sorted by error

        Example:
            >>> # Position only
            >>> solutions = toolkit.ik([0.5, 0.3, 0.2], num_attempts=10)
            >>> if solutions:
            ...     best = solutions[0]
            ...     print(f"Best solution: {best.joint_values}")
            ...     print(f"Error: {best.error:.6f} m")
            >>>
            >>> # Position + Orientation
            >>> import numpy as np
            >>> target_orient = np.deg2rad([0, 45, 90])  # RPY in radians
            >>> solutions = toolkit.ik([0.5, 0.3, 0.2], target_orientation=target_orient)
        """
        return self.ik_solver.solve_multiple(
            target_position,
            target_orientation=target_orientation,
            method=method,
            num_attempts=num_attempts
        )

    def ik_single(self, target_position: Union[List[float], np.ndarray],
                  target_orientation: Optional[Union[List[float], np.ndarray]] = None,
                  method: str = 'numerical') -> IKSolution:
        """
        Solve IK with single attempt

        Args:
            target_position: Target position [x, y, z]
            target_orientation: Optional target orientation (RPY)
            method: 'numerical' or 'optimization'

        Returns:
            IKSolution object
        """
        return self.ik_solver.solve(
            target_position,
            target_orientation=target_orientation,
            method=method
        )

    # ========================================================================
    # MOTOR SELECTION & TORQUE CALCULATION
    # ========================================================================

    def calculate_motor_torques(self,
                                link_masses: List[float],
                                payload_mass: float = 0.0,
                                joint_config: Optional[Union[List[float], np.ndarray]] = None,
                                safety_factor: float = 1.5,
                                gravity: float = 9.81) -> Dict[str, any]:
        """
        Calculate required motor torques for all joints

        Args:
            link_masses: Mass of each link (kg) [m1, m2, ..., m_n]
            payload_mass: Payload mass at end-effector (kg)
            joint_config: Joint configuration (degrees). If None, uses worst-case
            safety_factor: Safety factor multiplier
            gravity: Gravitational acceleration (m/s²)

        Returns:
            Dictionary with torque analysis:
            {
                'joint_torques': [torque_j1, torque_j2, ...],  # Nm
                'motor_torques': [torque_m1, torque_m2, ...],  # Nm (considering motor placement)
                'peak_torques': [peak_j1, peak_j2, ...],       # Nm (with safety factor)
                'link_masses': [...],
                'payload_mass': ...,
                'safety_factor': ...,
                'configuration': [...]  # Joint angles used
            }

        Example:
            >>> link_masses = [5.0, 3.0, 2.0, 1.0, 0.5, 0.3]  # kg
            >>> payload = 2.0  # kg
            >>> result = toolkit.calculate_motor_torques(link_masses, payload)
            >>>
            >>> for i, torque in enumerate(result['motor_torques']):
            ...     print(f"Motor {i+1}: {torque:.2f} Nm")
        """
        # Use worst-case configuration if not provided
        if joint_config is None:
            # Horizontal configuration (90 degrees for max torque)
            joint_config = [0.0] * self.dof
            if self.dof >= 2:
                joint_config[1] = 90.0  # Shoulder at 90° (horizontal)
            if self.dof >= 3:
                joint_config[2] = 0.0   # Elbow straight

        # Calculate torques for each joint
        joint_torques = []
        motor_torques = []

        for joint_idx in range(self.dof):
            # Calculate load from this joint to end-effector
            total_mass = payload_mass
            cumulative_cog_distance = 0.0

            # Sum masses from this joint to end
            for i in range(joint_idx, self.dof):
                if i < len(link_masses):
                    link_mass = link_masses[i]
                    total_mass += link_mass

                    # Get link length
                    link_length = self.dh_table.dh_params[i].a

                    # Simplified: assume link CoG at midpoint
                    cog_distance = link_length / 2.0
                    cumulative_cog_distance += cog_distance

            # Calculate torque (simplified static analysis)
            # T = m * g * r * cos(theta)
            joint_angle_rad = np.deg2rad(joint_config[joint_idx] if joint_idx < len(joint_config) else 0.0)
            torque = total_mass * gravity * cumulative_cog_distance * abs(np.cos(joint_angle_rad))

            joint_torques.append(torque)

            # Motor torque = Joint torque (Motor i controls Joint i)
            motor_torques.append(torque)

        # Apply safety factor
        peak_torques = [t * safety_factor for t in motor_torques]

        return {
            'joint_torques': joint_torques,
            'motor_torques': motor_torques,
            'peak_torques': peak_torques,
            'link_masses': link_masses,
            'payload_mass': payload_mass,
            'safety_factor': safety_factor,
            'configuration': joint_config,
            'gravity': gravity
        }

    def select_motor(self, required_torque: float,
                    rpm_range: Tuple[float, float] = (0, 6000),
                    voltage_range: Tuple[float, float] = (12, 48)) -> Dict[str, any]:
        """
        Recommend motor specifications

        Args:
            required_torque: Required torque (Nm)
            rpm_range: Desired RPM range
            voltage_range: Voltage range (V)

        Returns:
            Dictionary with motor recommendations
        """
        return {
            'required_torque_nm': required_torque,
            'recommended_torque_nm': required_torque * 1.2,  # 20% margin
            'rpm_range': rpm_range,
            'voltage_range': voltage_range,
            'power_w': required_torque * rpm_range[1] * 2 * np.pi / 60,  # P = T * omega
            'motor_type': 'Servo' if required_torque < 10 else 'High-torque servo'
        }

    # ========================================================================
    # TRAJECTORY PLANNING
    # ========================================================================

    def plan_trajectory(self, waypoints: List[np.ndarray],
                       time_per_segment: float = 1.0,
                       num_points: int = 50) -> Dict[str, np.ndarray]:
        """
        Plan smooth trajectory through waypoints

        Args:
            waypoints: List of joint configurations
            time_per_segment: Time for each segment (seconds)
            num_points: Number of interpolation points per segment

        Returns:
            Dictionary with trajectory data
        """
        return self.trajectory_planner.plan_trajectory(
            waypoints,
            time_per_segment=time_per_segment,
            num_points=num_points
        )

    # ========================================================================
    # VISUALIZATION
    # ========================================================================

    def plot(self, joint_values: Union[List[float], np.ndarray],
            show_frames: bool = True,
            show_labels: bool = True,
            title: Optional[str] = None):
        """
        Plot robot in 3D

        Args:
            joint_values: Joint angles/positions
            show_frames: Show coordinate frames
            show_labels: Show joint labels
            title: Plot title
        """
        import matplotlib.pyplot as plt

        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')

        self.visualizer.plot_robot(joint_values, ax=ax,
                                   show_frames=show_frames,
                                   show_labels=show_labels,
                                   title=title)
        plt.show()

    # ========================================================================
    # UTILITY METHODS
    # ========================================================================

    def get_workspace(self, num_samples: int = 1000) -> np.ndarray:
        """
        Compute robot workspace by random sampling

        Args:
            num_samples: Number of random configurations to sample

        Returns:
            Nx3 array of reachable points
        """
        points = []
        for _ in range(num_samples):
            # Random joint values within limits
            joint_vals = np.random.uniform(-180, 180, self.dof)
            pos = self.fk(joint_vals)
            points.append(pos)

        return np.array(points)

    def save(self, filename: str):
        """Save robot configuration to JSON file"""
        self.dh_table.save_to_file(filename)

    def get_info(self) -> Dict[str, any]:
        """Get robot information"""
        return {
            'name': self.dh_table.name,
            'dof': self.dof,
            'convention': self.convention,
            'dh_parameters': [
                {
                    'theta': p.theta,
                    'd': p.d,
                    'a': p.a,
                    'alpha': p.alpha,
                    'type': p.joint_type
                }
                for p in self.dh_table.dh_params
            ]
        }

    def __repr__(self):
        return f"RoboticsToolkit({self.dh_table.name}, {self.dof}-DOF, {self.convention})"


# ========================================================================
# CONVENIENCE FUNCTIONS
# ========================================================================

def create_robot(robot_name: str) -> RoboticsToolkit:
    """
    Convenience function to create robot toolkit

    Example:
        >>> robot = create_robot('ur5')
        >>> position = robot.fk([0, 45, 90, 0, 0, 0])
    """
    return RoboticsToolkit.from_preset(robot_name)


def quick_fk(robot_name: str, joint_values: List[float]) -> np.ndarray:
    """
    Quick forward kinematics computation

    Example:
        >>> pos = quick_fk('ur5', [0, 45, 90, 0, 0, 0])
        >>> print(pos)
    """
    toolkit = RoboticsToolkit.from_preset(robot_name)
    return toolkit.fk(joint_values)


def quick_ik(robot_name: str, target_position: List[float],
             num_attempts: int = 10) -> List[IKSolution]:
    """
    Quick inverse kinematics computation

    Example:
        >>> solutions = quick_ik('ur5', [0.5, 0.3, 0.2])
        >>> if solutions:
        ...     print(f"Best solution: {solutions[0].joint_values}")
    """
    toolkit = RoboticsToolkit.from_preset(robot_name)
    return toolkit.ik(target_position, num_attempts=num_attempts)


# ========================================================================
# MODULE EXPORTS
# ========================================================================

__all__ = [
    'RoboticsToolkit',
    'RobotConfiguration',
    'IKSolution',
    'DHParameter',
    'DHTable',
    'create_robot',
    'quick_fk',
    'quick_ik',
]


if __name__ == "__main__":
    # Demo usage
    print("=" * 70)
    print("ROBOTICS TOOLKIT - Demo")
    print("=" * 70)

    # Create robot
    print("\n1. Creating UR5 robot...")
    robot = create_robot('ur5')
    print(f"   {robot}")
    print(f"   Info: {robot.get_info()['name']}, {robot.dof}-DOF")

    # Forward Kinematics
    print("\n2. Forward Kinematics...")
    joint_config = [0, 45, 90, 0, 0, 0]
    position = robot.fk(joint_config)
    print(f"   Joint config: {joint_config}")
    print(f"   End-effector position: {position}")

    # Inverse Kinematics
    print("\n3. Inverse Kinematics...")
    target = [0.3, 0.3, 0.3]
    solutions = robot.ik(target, num_attempts=5)
    print(f"   Target position: {target}")
    print(f"   Found {len(solutions)} solution(s)")
    if solutions:
        best = solutions[0]
        print(f"   Best solution: {best.joint_values}")
        print(f"   Error: {best.error:.6f} m")

    # Motor Selection
    print("\n4. Motor Torque Calculation...")
    link_masses = [5.0, 3.0, 2.0, 1.0, 0.5, 0.3]
    payload = 2.0
    result = robot.calculate_motor_torques(link_masses, payload)
    print(f"   Link masses: {link_masses} kg")
    print(f"   Payload: {payload} kg")
    print(f"   Required motor torques:")
    for i, torque in enumerate(result['motor_torques']):
        print(f"     Motor {i+1}: {torque:.2f} Nm (Peak: {result['peak_torques'][i]:.2f} Nm)")

    print("\n" + "=" * 70)
    print("Demo complete! Import this module to use in your code.")
    print("=" * 70)
