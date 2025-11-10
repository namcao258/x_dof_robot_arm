"""
Inverse Kinematics Module

This module solves inverse kinematics for robot manipulators.
Multiple methods are supported: analytical, numerical (Jacobian-based),
and optimization-based approaches.
"""

import numpy as np
from typing import List, Tuple, Optional, Union, Dict, Callable
import config
import utils
from d_h_table import DHTable
from fk import ForwardKinematics
import warnings


class IKSolution:
    """Container for a single IK solution"""

    def __init__(self, joint_values: np.ndarray, error: float, success: bool,
                 iterations: int = 0, method: str = ""):
        """
        Initialize IK solution

        Args:
            joint_values: Joint angles/positions
            error: Position/orientation error
            success: Whether solution meets tolerance
            iterations: Number of iterations taken
            method: Method used to find solution
        """
        self.joint_values = joint_values
        self.error = error
        self.success = success
        self.iterations = iterations
        self.method = method

    def __repr__(self) -> str:
        status = "SUCCESS" if self.success else "FAILED"
        return f"IKSolution({status}, error={self.error:.6f}, iterations={self.iterations}, joints={self.joint_values})"


class InverseKinematics:
    """
    Inverse Kinematics solver for robot manipulators

    Computes joint angles from desired end-effector pose.
    Supports multiple solution methods and finds optimal solutions.
    """

    def __init__(self, dh_table: DHTable, fk_solver: Optional[ForwardKinematics] = None):
        """
        Initialize Inverse Kinematics solver

        Args:
            dh_table: DHTable object containing robot DH parameters
            fk_solver: Optional ForwardKinematics solver (created if not provided)
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof
        self.fk = fk_solver if fk_solver else ForwardKinematics(dh_table)

        # IK configuration
        self.max_iterations = config.IK_MAX_ITERATIONS
        self.tolerance = config.IK_TOLERANCE
        self.damping = config.IK_DAMPING_FACTOR

    def solve(self, target_position: np.ndarray,
             target_orientation: Optional[np.ndarray] = None,
             initial_guess: Optional[np.ndarray] = None,
             method: str = None,
             joint_limits: Optional[List[Tuple[float, float]]] = None) -> IKSolution:
        """
        Solve inverse kinematics for target pose

        Args:
            target_position: Desired end-effector position [x, y, z]
            target_orientation: Desired orientation (RPY angles, quaternion, or rotation matrix)
            initial_guess: Initial joint configuration for iterative methods
            method: IK method ('numerical', 'analytical', 'optimization')
            joint_limits: Joint limits [(min, max), ...]

        Returns:
            IKSolution object
        """
        if method is None:
            method = config.IK_METHOD

        target_position = np.array(target_position).flatten()

        if method == 'numerical':
            return self._solve_numerical(target_position, target_orientation,
                                        initial_guess, joint_limits)
        elif method == 'analytical':
            return self._solve_analytical(target_position, target_orientation)
        elif method == 'optimization':
            return self._solve_optimization(target_position, target_orientation,
                                           initial_guess, joint_limits)
        else:
            raise ValueError(f"Unknown IK method: {method}")

    def solve_multiple(self, target_position: np.ndarray,
                      target_orientation: Optional[np.ndarray] = None,
                      num_attempts: int = 10,
                      method: str = None,
                      joint_limits: Optional[List[Tuple[float, float]]] = None) -> List[IKSolution]:
        """
        Solve IK multiple times with different initial guesses to find multiple solutions

        Args:
            target_position: Desired end-effector position
            target_orientation: Desired orientation
            num_attempts: Number of random initial guesses to try
            method: IK method to use
            joint_limits: Joint limits

        Returns:
            List of IKSolution objects (sorted by error)
        """
        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        solutions = []

        for i in range(num_attempts):
            # Generate random initial guess
            if i == 0:
                # First attempt: use home position
                initial_guess = np.array(config.DefaultRobotConfig.HOME_POSITION[:self.dof])
            else:
                # Random initial guess within joint limits
                initial_guess = np.array([
                    np.random.uniform(low, high) for low, high in joint_limits
                ])

            # Solve IK
            solution = self.solve(target_position, target_orientation,
                                 initial_guess, method, joint_limits)

            if solution.success:
                # Check if this is a unique solution
                is_unique = True
                for existing_sol in solutions:
                    if utils.is_close(solution.joint_values, existing_sol.joint_values, tol=1e-3):
                        is_unique = False
                        break

                if is_unique:
                    solutions.append(solution)

        # Sort by error
        solutions.sort(key=lambda s: s.error)

        return solutions

    def find_best_solution(self, target_position: np.ndarray,
                          target_orientation: Optional[np.ndarray] = None,
                          current_joints: Optional[np.ndarray] = None,
                          num_attempts: int = 10,
                          method: str = None,
                          joint_limits: Optional[List[Tuple[float, float]]] = None,
                          avoid_singularities: bool = True) -> Optional[IKSolution]:
        """
        Find the best IK solution based on multiple criteria

        Args:
            target_position: Desired end-effector position
            target_orientation: Desired orientation
            current_joints: Current joint configuration (for continuity)
            num_attempts: Number of attempts
            method: IK method
            joint_limits: Joint limits
            avoid_singularities: Prefer solutions away from singularities

        Returns:
            Best IKSolution or None if no valid solution found
        """
        # Get all solutions
        solutions = self.solve_multiple(target_position, target_orientation,
                                       num_attempts, method, joint_limits)

        if not solutions:
            return None

        # Score each solution
        scored_solutions = []
        for sol in solutions:
            score = self._score_solution(sol, current_joints, avoid_singularities)
            scored_solutions.append((score, sol))

        # Sort by score (lower is better)
        scored_solutions.sort(key=lambda x: x[0])

        return scored_solutions[0][1]

    def _score_solution(self, solution: IKSolution,
                       current_joints: Optional[np.ndarray],
                       avoid_singularities: bool) -> float:
        """
        Score a solution based on multiple criteria

        Args:
            solution: IK solution to score
            current_joints: Current joint configuration
            avoid_singularities: Whether to penalize near-singular configurations

        Returns:
            Score (lower is better)
        """
        score = 0.0

        # Criterion 1: Position/orientation error (weight: 100)
        score += solution.error * 100

        # Criterion 2: Distance from current configuration (weight: 1)
        if current_joints is not None:
            distance = utils.angular_distance(solution.joint_values, current_joints)
            score += distance

        # Criterion 3: Singularity avoidance (weight: 10)
        if avoid_singularities:
            manipulability = self.fk.compute_manipulability(solution.joint_values)
            # Penalize low manipulability
            if manipulability < 0.1:
                score += 10 / (manipulability + 1e-6)

        return score

    def _solve_numerical(self, target_position: np.ndarray,
                        target_orientation: Optional[np.ndarray],
                        initial_guess: Optional[np.ndarray],
                        joint_limits: Optional[List[Tuple[float, float]]]) -> IKSolution:
        """
        Solve IK using numerical methods (Jacobian-based)

        Uses damped least squares (Levenberg-Marquardt) or Newton-Raphson
        """
        if initial_guess is None:
            initial_guess = np.array(config.DefaultRobotConfig.HOME_POSITION[:self.dof])
        else:
            initial_guess = np.array(initial_guess).flatten()

        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        # Current joint values
        q = initial_guess.copy()

        # Target pose
        if target_orientation is not None:
            target_orientation = np.array(target_orientation)
            position_only = False
        else:
            position_only = True

        # Iterative solver
        for iteration in range(self.max_iterations):
            # Compute current pose
            current_T = self.fk.compute(q)
            current_pos = utils.extract_position(current_T)

            # Position error
            pos_error = target_position - current_pos

            if position_only:
                # Position-only IK
                error_vector = pos_error
                J = self.fk.get_jacobian(q)[:3, :]  # Only position part
            else:
                # Position + orientation IK
                current_R = utils.extract_rotation(current_T)

                # Orientation error (simplified using rotation vector)
                if len(target_orientation) == 3:
                    # Assume RPY
                    target_R = utils.rpy_to_rotation_matrix(*target_orientation)
                elif len(target_orientation) == 4:
                    # Assume quaternion
                    target_R = utils.quaternion_to_rotation_matrix(target_orientation)
                else:
                    # Assume rotation matrix
                    target_R = target_orientation

                R_error = target_R @ current_R.T
                # Convert to axis-angle (simplified)
                orient_error = np.array([R_error[2, 1] - R_error[1, 2],
                                        R_error[0, 2] - R_error[2, 0],
                                        R_error[1, 0] - R_error[0, 1]]) / 2

                error_vector = np.concatenate([pos_error, orient_error])
                J = self.fk.get_jacobian(q)

            # Check convergence
            error_magnitude = np.linalg.norm(error_vector)
            if error_magnitude < self.tolerance:
                return IKSolution(q, error_magnitude, True, iteration, "numerical")

            # Compute pseudo-inverse with damping
            J_pinv = utils.pseudo_inverse(J, damping=self.damping)

            # Compute joint update
            dq = J_pinv @ error_vector

            # Update joints
            q = q + dq

            # Apply joint limits
            if joint_limits:
                for i in range(len(q)):
                    q[i] = np.clip(q[i], joint_limits[i][0], joint_limits[i][1])

        # Failed to converge
        final_error = np.linalg.norm(error_vector)
        return IKSolution(q, final_error, False, self.max_iterations, "numerical")

    def _solve_analytical(self, target_position: np.ndarray,
                         target_orientation: Optional[np.ndarray]) -> IKSolution:
        """
        Solve IK using analytical methods (closed-form solutions)

        Note: Analytical solutions are robot-specific.
        This is a placeholder that falls back to numerical method.
        """
        warnings.warn("Analytical IK not implemented for this robot. Using numerical method.")
        return self._solve_numerical(target_position, target_orientation, None, None)

    def _solve_optimization(self, target_position: np.ndarray,
                           target_orientation: Optional[np.ndarray],
                           initial_guess: Optional[np.ndarray],
                           joint_limits: Optional[List[Tuple[float, float]]]) -> IKSolution:
        """
        Solve IK using optimization (scipy.optimize)

        This method minimizes the pose error using general-purpose optimizers
        """
        try:
            from scipy.optimize import minimize
        except ImportError:
            warnings.warn("scipy not available. Using numerical method instead.")
            return self._solve_numerical(target_position, target_orientation,
                                        initial_guess, joint_limits)

        if initial_guess is None:
            initial_guess = np.array(config.DefaultRobotConfig.HOME_POSITION[:self.dof])

        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        # Define objective function
        def objective(q):
            current_pos = self.fk.get_position(q)
            pos_error = np.linalg.norm(target_position - current_pos)

            if target_orientation is not None:
                current_T = self.fk.compute(q)
                current_R = utils.extract_rotation(current_T)

                # Compute orientation error
                if len(target_orientation) == 3:
                    target_R = utils.rpy_to_rotation_matrix(*target_orientation)
                else:
                    target_R = target_orientation

                R_error = target_R @ current_R.T
                orient_error = np.linalg.norm(R_error - np.eye(3))

                return pos_error + orient_error
            else:
                return pos_error

        # Bounds
        bounds = [(low, high) for low, high in joint_limits]

        # Optimize
        result = minimize(objective, initial_guess, method='SLSQP',
                         bounds=bounds, options={'maxiter': self.max_iterations})

        success = result.fun < self.tolerance
        return IKSolution(result.x, result.fun, success, result.nit, "optimization")

    def solve_for_trajectory(self, waypoints: List[np.ndarray],
                           initial_joints: Optional[np.ndarray] = None,
                           method: str = None) -> List[Optional[IKSolution]]:
        """
        Solve IK for a sequence of waypoints (trajectory)

        Uses previous solution as initial guess for next waypoint to ensure continuity

        Args:
            waypoints: List of target positions
            initial_joints: Initial joint configuration
            method: IK method

        Returns:
            List of IKSolution objects (one per waypoint)
        """
        solutions = []
        current_joints = initial_joints

        for waypoint in waypoints:
            solution = self.find_best_solution(
                waypoint,
                current_joints=current_joints,
                method=method
            )

            solutions.append(solution)

            if solution and solution.success:
                current_joints = solution.joint_values

        return solutions

    def __repr__(self) -> str:
        return f"InverseKinematics(robot='{self.dh_table.name}', dof={self.dof})"


# ============================================================================
# ANALYTICAL IK SOLVERS FOR SPECIFIC ROBOTS
# ============================================================================

class IK_2DOF_Planar:
    """Analytical IK solver for 2-DOF planar robot"""

    @staticmethod
    def solve(target_position: np.ndarray, link_lengths: List[float],
             elbow_up: bool = True) -> List[np.ndarray]:
        """
        Analytical IK for 2-DOF planar robot

        Args:
            target_position: Target [x, y] position
            link_lengths: [L1, L2] link lengths
            elbow_up: True for elbow-up configuration

        Returns:
            List of solutions (joint angles)
        """
        x, y = target_position[0], target_position[1]
        L1, L2 = link_lengths

        # Distance to target
        d = np.sqrt(x**2 + y**2)

        # Check reachability
        if d > L1 + L2 or d < abs(L1 - L2):
            return []  # Target unreachable

        # Cosine law
        cos_theta2 = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)
        cos_theta2 = np.clip(cos_theta2, -1, 1)  # Numerical safety

        # Two solutions for theta2
        theta2_1 = np.arccos(cos_theta2)
        theta2_2 = -theta2_1

        solutions = []

        for theta2 in [theta2_1, theta2_2]:
            # Compute theta1
            k1 = L1 + L2 * np.cos(theta2)
            k2 = L2 * np.sin(theta2)

            theta1 = np.arctan2(y, x) - np.arctan2(k2, k1)

            if config.USE_DEGREES:
                theta1 = utils.rad2deg(theta1)
                theta2 = utils.rad2deg(theta2)

            solutions.append(np.array([theta1, theta2]))

        return solutions


class IK_3DOF_Planar:
    """Analytical IK solver for 3-DOF planar robot"""

    @staticmethod
    def solve(target_position: np.ndarray, target_orientation: float,
             link_lengths: List[float]) -> List[np.ndarray]:
        """
        Analytical IK for 3-DOF planar robot with orientation control

        Args:
            target_position: Target [x, y] position
            target_orientation: Target orientation angle
            link_lengths: [L1, L2, L3] link lengths

        Returns:
            List of solutions (joint angles)
        """
        x, y = target_position[0], target_position[1]
        phi = target_orientation if not config.USE_DEGREES else utils.deg2rad(target_orientation)
        L1, L2, L3 = link_lengths

        # Compute wrist position
        x_wrist = x - L3 * np.cos(phi)
        y_wrist = y - L3 * np.sin(phi)

        # Solve 2-DOF problem for first two joints
        ik_2dof = IK_2DOF_Planar()
        solutions_2dof = ik_2dof.solve(np.array([x_wrist, y_wrist]), [L1, L2])

        solutions = []
        for sol in solutions_2dof:
            theta1, theta2 = sol
            # Third joint ensures desired orientation
            theta3 = phi - theta1 - theta2

            if config.USE_DEGREES:
                theta3 = utils.rad2deg(theta3)

            theta3 = utils.normalize_angle(theta3)
            solutions.append(np.array([theta1, theta2, theta3]))

        return solutions


# ============================================================================
# CONVENIENCE FUNCTIONS
# ============================================================================

def solve_ik(dh_table: DHTable, target_position: np.ndarray,
            target_orientation: Optional[np.ndarray] = None,
            initial_guess: Optional[np.ndarray] = None,
            method: str = None) -> IKSolution:
    """
    Convenience function to solve inverse kinematics

    Args:
        dh_table: DH parameters table
        target_position: Desired position
        target_orientation: Desired orientation
        initial_guess: Initial joint guess
        method: IK method

    Returns:
        IKSolution object
    """
    ik = InverseKinematics(dh_table)
    return ik.solve(target_position, target_orientation, initial_guess, method)


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    from d_h_table import create_2dof_planar, create_3dof_planar

    print("=" * 70)
    print("Inverse Kinematics Module - Example Usage")
    print("=" * 70)

    # Example 1: 2-DOF Planar Robot - Analytical
    print("\nExample 1: 2-DOF Planar Robot (Analytical)")
    print("-" * 70)

    target = np.array([1.5, 0.5])
    link_lengths = [1.0, 1.0]

    solutions = IK_2DOF_Planar.solve(target, link_lengths)
    print(f"Target position: {target}")
    print(f"Number of solutions: {len(solutions)}")
    for i, sol in enumerate(solutions):
        print(f"  Solution {i+1}: {sol}")

    # Example 2: 2-DOF Robot - Numerical
    print("\n" + "=" * 70)
    print("Example 2: 2-DOF Planar Robot (Numerical)")
    print("-" * 70)

    robot_2dof = create_2dof_planar()
    ik_2dof = InverseKinematics(robot_2dof)

    target_pos = np.array([1.2, 0.8, 0])
    solution = ik_2dof.solve(target_pos, method='numerical')

    print(f"Target position: {target_pos}")
    print(f"Solution: {solution}")
    print(f"Joint values: {solution.joint_values}")

    # Verify with FK
    fk_2dof = ForwardKinematics(robot_2dof)
    computed_pos = fk_2dof.get_position(solution.joint_values)
    print(f"Computed position (FK): {computed_pos}")
    print(f"Error: {np.linalg.norm(target_pos - computed_pos):.6f}")

    # Example 3: Multiple solutions
    print("\n" + "=" * 70)
    print("Example 3: Finding Multiple Solutions")
    print("-" * 70)

    target_pos = np.array([1.0, 1.0, 0])
    solutions = ik_2dof.solve_multiple(target_pos, num_attempts=5)

    print(f"Target position: {target_pos}")
    print(f"Found {len(solutions)} unique solutions:")
    for i, sol in enumerate(solutions):
        print(f"  Solution {i+1}: joints={sol.joint_values}, error={sol.error:.6f}")

    # Example 4: Best solution
    print("\n" + "=" * 70)
    print("Example 4: Finding Best Solution")
    print("-" * 70)

    current_joints = np.array([30, 45])
    best_sol = ik_2dof.find_best_solution(target_pos, current_joints=current_joints)

    print(f"Target position: {target_pos}")
    print(f"Current joints: {current_joints}")
    print(f"Best solution: {best_sol}")

    print("\n" + "=" * 70)
