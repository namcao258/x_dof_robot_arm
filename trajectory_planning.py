"""
Trajectory Planning Module

This module provides trajectory generation and path planning
for robot manipulators, including interpolation methods,
velocity profiling, and smooth trajectory generation.
"""

import numpy as np
from typing import List, Tuple, Optional, Union, Callable
import config
import utils
from d_h_table import DHTable
from fk import ForwardKinematics
from invk import InverseKinematics
from validation import RobotValidator


class Trajectory:
    """
    Container for a complete trajectory

    Stores positions, velocities, accelerations, and time stamps
    """

    def __init__(self, positions: List[np.ndarray],
                 velocities: Optional[List[np.ndarray]] = None,
                 accelerations: Optional[List[np.ndarray]] = None,
                 timestamps: Optional[List[float]] = None):
        """
        Initialize trajectory

        Args:
            positions: List of joint positions
            velocities: List of joint velocities
            accelerations: List of joint accelerations
            timestamps: Time stamps for each point
        """
        self.positions = [np.array(p) for p in positions]
        self.velocities = [np.array(v) for v in velocities] if velocities else None
        self.accelerations = [np.array(a) for a in accelerations] if accelerations else None
        self.timestamps = timestamps

        self.length = len(positions)
        self.dof = len(positions[0]) if positions else 0

    def get_position_at(self, index: int) -> np.ndarray:
        """Get position at specific index"""
        return self.positions[index]

    def get_velocity_at(self, index: int) -> Optional[np.ndarray]:
        """Get velocity at specific index"""
        return self.velocities[index] if self.velocities else None

    def get_acceleration_at(self, index: int) -> Optional[np.ndarray]:
        """Get acceleration at specific index"""
        return self.accelerations[index] if self.accelerations else None

    def get_time_at(self, index: int) -> Optional[float]:
        """Get time at specific index"""
        return self.timestamps[index] if self.timestamps else None

    def duration(self) -> Optional[float]:
        """Get total trajectory duration"""
        if self.timestamps:
            return self.timestamps[-1] - self.timestamps[0]
        return None

    def __len__(self) -> int:
        return self.length

    def __repr__(self) -> str:
        return f"Trajectory(length={self.length}, dof={self.dof}, duration={self.duration()})"


class TrajectoryPlanner:
    """
    Trajectory planner for robot manipulators

    Generates smooth trajectories between configurations or along paths
    """

    def __init__(self, dh_table: DHTable,
                 fk_solver: Optional[ForwardKinematics] = None,
                 ik_solver: Optional[InverseKinematics] = None,
                 validator: Optional[RobotValidator] = None):
        """
        Initialize trajectory planner

        Args:
            dh_table: DH parameters table
            fk_solver: Forward kinematics solver
            ik_solver: Inverse kinematics solver
            validator: Configuration validator
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof

        self.fk = fk_solver if fk_solver else ForwardKinematics(dh_table)
        self.ik = ik_solver if ik_solver else InverseKinematics(dh_table, self.fk)
        self.validator = validator if validator else RobotValidator(dh_table, self.fk)

    def plan_joint_trajectory(self, waypoints: List[np.ndarray],
                             method: str = 'cubic',
                             duration: Optional[float] = None,
                             timestamps: Optional[List[float]] = None) -> Trajectory:
        """
        Plan trajectory through joint space waypoints

        Args:
            waypoints: List of joint configurations
            method: Interpolation method ('linear', 'cubic', 'quintic', 'trapezoidal')
            duration: Total duration (if timestamps not provided)
            timestamps: Time to reach each waypoint

        Returns:
            Trajectory object
        """
        if method == 'linear':
            return self._plan_linear(waypoints, duration, timestamps)
        elif method == 'cubic':
            return self._plan_cubic(waypoints, duration, timestamps)
        elif method == 'quintic':
            return self._plan_quintic(waypoints, duration, timestamps)
        elif method == 'trapezoidal':
            return self._plan_trapezoidal(waypoints, duration)
        else:
            raise ValueError(f"Unknown interpolation method: {method}")

    def plan_cartesian_trajectory(self, start_joints: np.ndarray,
                                  cartesian_waypoints: List[np.ndarray],
                                  method: str = 'linear',
                                  resolution: int = None) -> Optional[Trajectory]:
        """
        Plan trajectory through Cartesian space waypoints

        Args:
            start_joints: Starting joint configuration
            cartesian_waypoints: List of Cartesian positions [x, y, z]
            method: Path method ('linear', 'cubic_spline')
            resolution: Number of points per segment

        Returns:
            Trajectory object or None if IK fails
        """
        if resolution is None:
            resolution = config.TRAJECTORY_RESOLUTION

        # Generate Cartesian path
        if method == 'linear':
            cartesian_path = self._cartesian_linear_path(cartesian_waypoints, resolution)
        elif method == 'cubic_spline':
            cartesian_path = self._cartesian_spline_path(cartesian_waypoints, resolution)
        else:
            raise ValueError(f"Unknown Cartesian method: {method}")

        # Solve IK for each Cartesian point
        joint_trajectory = []
        current_joints = start_joints

        for cart_point in cartesian_path:
            solution = self.ik.find_best_solution(
                cart_point,
                current_joints=current_joints,
                num_attempts=5
            )

            if not solution or not solution.success:
                print(f"Warning: IK failed for point {cart_point}")
                return None

            joint_trajectory.append(solution.joint_values)
            current_joints = solution.joint_values

        # Create trajectory
        return Trajectory(joint_trajectory)

    def plan_point_to_point(self, start: np.ndarray, goal: np.ndarray,
                           duration: Optional[float] = None,
                           method: str = 'cubic') -> Trajectory:
        """
        Plan point-to-point trajectory

        Args:
            start: Start joint configuration
            goal: Goal joint configuration
            duration: Trajectory duration
            method: Interpolation method

        Returns:
            Trajectory object
        """
        waypoints = [start, goal]
        return self.plan_joint_trajectory(waypoints, method, duration)

    def _plan_linear(self, waypoints: List[np.ndarray],
                    duration: Optional[float],
                    timestamps: Optional[List[float]]) -> Trajectory:
        """Linear interpolation between waypoints"""
        waypoints = [np.array(w) for w in waypoints]
        resolution = config.TRAJECTORY_RESOLUTION

        # Generate timestamps if not provided
        if timestamps is None:
            if duration is None:
                duration = self._estimate_duration(waypoints)
            timestamps = np.linspace(0, duration, len(waypoints))

        # Interpolate between waypoints
        positions = []
        velocities = []
        time_stamps = []

        for i in range(len(waypoints) - 1):
            start = waypoints[i]
            end = waypoints[i + 1]
            t_start = timestamps[i]
            t_end = timestamps[i + 1]
            segment_duration = t_end - t_start

            # Linear interpolation
            for j in range(resolution):
                alpha = j / resolution
                t = t_start + alpha * segment_duration

                pos = (1 - alpha) * start + alpha * end
                vel = (end - start) / segment_duration

                positions.append(pos)
                velocities.append(vel)
                time_stamps.append(t)

        # Add final point
        positions.append(waypoints[-1])
        velocities.append(np.zeros(self.dof))
        time_stamps.append(timestamps[-1])

        return Trajectory(positions, velocities, timestamps=time_stamps)

    def _plan_cubic(self, waypoints: List[np.ndarray],
                   duration: Optional[float],
                   timestamps: Optional[List[float]]) -> Trajectory:
        """Cubic polynomial interpolation with continuous velocities"""
        waypoints = [np.array(w) for w in waypoints]
        resolution = config.TRAJECTORY_RESOLUTION

        # Generate timestamps
        if timestamps is None:
            if duration is None:
                duration = self._estimate_duration(waypoints)
            timestamps = np.linspace(0, duration, len(waypoints))

        positions = []
        velocities = []
        accelerations = []
        time_stamps = []

        # Initial and final velocities (assume zero)
        v0 = np.zeros(self.dof)
        vf = np.zeros(self.dof)

        for i in range(len(waypoints) - 1):
            q0 = waypoints[i]
            q1 = waypoints[i + 1]
            t0 = timestamps[i]
            t1 = timestamps[i + 1]
            T = t1 - t0

            # Cubic polynomial coefficients: q(t) = a0 + a1*t + a2*t^2 + a3*t^3
            # With boundary conditions: q(0)=q0, q(T)=q1, v(0)=v0, v(T)=vf
            a0 = q0
            a1 = v0
            a2 = (3 * (q1 - q0) - (2 * v0 + vf) * T) / (T ** 2)
            a3 = (2 * (q0 - q1) + (v0 + vf) * T) / (T ** 3)

            # Sample trajectory segment
            for j in range(resolution):
                t_local = (j / resolution) * T
                t_global = t0 + t_local

                # Position
                pos = a0 + a1 * t_local + a2 * (t_local ** 2) + a3 * (t_local ** 3)

                # Velocity
                vel = a1 + 2 * a2 * t_local + 3 * a3 * (t_local ** 2)

                # Acceleration
                acc = 2 * a2 + 6 * a3 * t_local

                positions.append(pos)
                velocities.append(vel)
                accelerations.append(acc)
                time_stamps.append(t_global)

            # Update velocity for next segment
            v0 = a1 + 2 * a2 * T + 3 * a3 * (T ** 2)

        # Add final point
        positions.append(waypoints[-1])
        velocities.append(np.zeros(self.dof))
        accelerations.append(np.zeros(self.dof))
        time_stamps.append(timestamps[-1])

        return Trajectory(positions, velocities, accelerations, time_stamps)

    def _plan_quintic(self, waypoints: List[np.ndarray],
                     duration: Optional[float],
                     timestamps: Optional[List[float]]) -> Trajectory:
        """Quintic polynomial interpolation with continuous accelerations"""
        waypoints = [np.array(w) for w in waypoints]
        resolution = config.TRAJECTORY_RESOLUTION

        if timestamps is None:
            if duration is None:
                duration = self._estimate_duration(waypoints)
            timestamps = np.linspace(0, duration, len(waypoints))

        positions = []
        velocities = []
        accelerations = []
        time_stamps = []

        # Initial conditions (zero velocity and acceleration)
        v0 = np.zeros(self.dof)
        a0 = np.zeros(self.dof)
        vf = np.zeros(self.dof)
        af = np.zeros(self.dof)

        for i in range(len(waypoints) - 1):
            q0 = waypoints[i]
            q1 = waypoints[i + 1]
            t0 = timestamps[i]
            t1 = timestamps[i + 1]
            T = t1 - t0

            # Quintic polynomial coefficients
            c0 = q0
            c1 = v0
            c2 = a0 / 2
            c3 = (20 * (q1 - q0) - (8 * vf + 12 * v0) * T - (3 * a0 - af) * T ** 2) / (2 * T ** 3)
            c4 = (30 * (q0 - q1) + (14 * vf + 16 * v0) * T + (3 * a0 - 2 * af) * T ** 2) / (2 * T ** 4)
            c5 = (12 * (q1 - q0) - 6 * (vf + v0) * T - (a0 - af) * T ** 2) / (2 * T ** 5)

            # Sample segment
            for j in range(resolution):
                t_local = (j / resolution) * T
                t_global = t0 + t_local

                pos = c0 + c1 * t_local + c2 * t_local ** 2 + c3 * t_local ** 3 + c4 * t_local ** 4 + c5 * t_local ** 5
                vel = c1 + 2 * c2 * t_local + 3 * c3 * t_local ** 2 + 4 * c4 * t_local ** 3 + 5 * c5 * t_local ** 4
                acc = 2 * c2 + 6 * c3 * t_local + 12 * c4 * t_local ** 2 + 20 * c5 * t_local ** 3

                positions.append(pos)
                velocities.append(vel)
                accelerations.append(acc)
                time_stamps.append(t_global)

        # Add final point
        positions.append(waypoints[-1])
        velocities.append(np.zeros(self.dof))
        accelerations.append(np.zeros(self.dof))
        time_stamps.append(timestamps[-1])

        return Trajectory(positions, velocities, accelerations, time_stamps)

    def _plan_trapezoidal(self, waypoints: List[np.ndarray],
                         duration: Optional[float]) -> Trajectory:
        """Trapezoidal velocity profile"""
        waypoints = [np.array(w) for w in waypoints]

        # This is a simplified version
        # For full implementation, would need acceleration/deceleration phases
        return self._plan_cubic(waypoints, duration, None)

    def _cartesian_linear_path(self, waypoints: List[np.ndarray],
                              resolution: int) -> List[np.ndarray]:
        """Generate linear Cartesian path through waypoints"""
        path = []

        for i in range(len(waypoints) - 1):
            start = np.array(waypoints[i])
            end = np.array(waypoints[i + 1])

            for j in range(resolution):
                alpha = j / resolution
                point = (1 - alpha) * start + alpha * end
                path.append(point)

        path.append(waypoints[-1])
        return path

    def _cartesian_spline_path(self, waypoints: List[np.ndarray],
                              resolution: int) -> List[np.ndarray]:
        """Generate smooth spline Cartesian path"""
        try:
            from scipy.interpolate import CubicSpline

            waypoints = np.array(waypoints)
            t = np.arange(len(waypoints))
            cs = CubicSpline(t, waypoints)

            t_fine = np.linspace(0, len(waypoints) - 1, resolution * (len(waypoints) - 1))
            path = cs(t_fine)

            return [p for p in path]
        except ImportError:
            # Fallback to linear if scipy not available
            return self._cartesian_linear_path(waypoints, resolution)

    def _estimate_duration(self, waypoints: List[np.ndarray]) -> float:
        """Estimate reasonable duration based on joint distances and velocity limits"""
        max_vel = config.MAX_JOINT_VELOCITY

        total_distance = 0
        for i in range(len(waypoints) - 1):
            distance = np.linalg.norm(waypoints[i + 1] - waypoints[i])
            total_distance += distance

        # Estimate duration (with some margin)
        duration = (total_distance / max_vel) * 1.5
        return max(duration, 1.0)  # Minimum 1 second

    def __repr__(self) -> str:
        return f"TrajectoryPlanner(robot='{self.dh_table.name}', dof={self.dof})"


# ============================================================================
# CONVENIENCE FUNCTIONS
# ============================================================================

def plan_trajectory(dh_table: DHTable, waypoints: List[np.ndarray],
                   method: str = 'cubic') -> Trajectory:
    """
    Convenience function to plan trajectory

    Args:
        dh_table: DH parameters table
        waypoints: List of joint configurations
        method: Interpolation method

    Returns:
        Trajectory object
    """
    planner = TrajectoryPlanner(dh_table)
    return planner.plan_joint_trajectory(waypoints, method)


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    from d_h_table import create_2dof_planar

    print("=" * 70)
    print("Trajectory Planning Module - Example Usage")
    print("=" * 70)

    # Example 1: Linear trajectory
    print("\nExample 1: Linear Trajectory")
    print("-" * 70)

    robot = create_2dof_planar()
    planner = TrajectoryPlanner(robot)

    waypoints = [
        np.array([0, 0]),
        np.array([45, 30]),
        np.array([90, 60])
    ]

    traj_linear = planner.plan_joint_trajectory(waypoints, method='linear', duration=3.0)
    print(f"Trajectory: {traj_linear}")
    print(f"Number of points: {len(traj_linear)}")
    print(f"Duration: {traj_linear.duration():.2f}s")

    # Example 2: Cubic trajectory
    print("\nExample 2: Cubic Polynomial Trajectory")
    print("-" * 70)

    traj_cubic = planner.plan_joint_trajectory(waypoints, method='cubic', duration=3.0)
    print(f"Trajectory: {traj_cubic}")
    print(f"First position: {traj_cubic.get_position_at(0)}")
    print(f"First velocity: {traj_cubic.get_velocity_at(0)}")

    # Example 3: Point-to-point
    print("\nExample 3: Point-to-Point Motion")
    print("-" * 70)

    start = np.array([0, 0])
    goal = np.array([90, 90])

    traj_p2p = planner.plan_point_to_point(start, goal, duration=2.0, method='quintic')
    print(f"Trajectory: {traj_p2p}")
    print(f"Duration: {traj_p2p.duration():.2f}s")

    # Example 4: Cartesian trajectory
    print("\nExample 4: Cartesian Space Trajectory")
    print("-" * 70)

    start_joints = np.array([0, 0])
    cartesian_waypoints = [
        np.array([1.5, 0.5, 0]),
        np.array([1.5, 1.0, 0]),
        np.array([1.0, 1.0, 0])
    ]

    traj_cart = planner.plan_cartesian_trajectory(start_joints, cartesian_waypoints, resolution=20)
    if traj_cart:
        print(f"Cartesian trajectory: {traj_cart}")
        print("Successfully generated Cartesian trajectory")
    else:
        print("Failed to generate Cartesian trajectory (IK failure)")

    print("\n" + "=" * 70)
