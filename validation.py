"""
Validation Module

This module provides validation and safety checking functions for
robot configurations, including joint limits, singularities, collisions,
and workspace boundaries.
"""

import numpy as np
from typing import List, Tuple, Optional, Union, Dict
import config
import utils
from d_h_table import DHTable
from fk import ForwardKinematics


class ValidationResult:
    """Container for validation results"""

    def __init__(self, valid: bool, violations: List[str] = None, warnings: List[str] = None):
        """
        Initialize validation result

        Args:
            valid: Whether configuration is valid
            violations: List of constraint violations
            warnings: List of warnings (non-critical issues)
        """
        self.valid = valid
        self.violations = violations if violations else []
        self.warnings = warnings if warnings else []

    def add_violation(self, message: str):
        """Add a constraint violation"""
        self.violations.append(message)
        self.valid = False

    def add_warning(self, message: str):
        """Add a warning"""
        self.warnings.append(message)

    def __bool__(self) -> bool:
        return self.valid

    def __repr__(self) -> str:
        status = "VALID" if self.valid else "INVALID"
        return f"ValidationResult({status}, violations={len(self.violations)}, warnings={len(self.warnings)})"

    def print_report(self):
        """Print detailed validation report"""
        print("=" * 70)
        print("VALIDATION REPORT")
        print("=" * 70)

        if self.valid:
            print("Status: VALID")
        else:
            print("Status: INVALID")

        if self.violations:
            print(f"\nViolations ({len(self.violations)}):")
            for i, violation in enumerate(self.violations, 1):
                print(f"  {i}. {violation}")

        if self.warnings:
            print(f"\nWarnings ({len(self.warnings)}):")
            for i, warning in enumerate(self.warnings, 1):
                print(f"  {i}. {warning}")

        if not self.violations and not self.warnings:
            print("\nNo issues detected.")

        print("=" * 70)


class RobotValidator:
    """
    Validator for robot configurations and motions

    Checks joint limits, singularities, workspace boundaries, and other constraints
    """

    def __init__(self, dh_table: DHTable, fk_solver: Optional[ForwardKinematics] = None):
        """
        Initialize robot validator

        Args:
            dh_table: DHTable object
            fk_solver: Optional ForwardKinematics solver
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof
        self.fk = fk_solver if fk_solver else ForwardKinematics(dh_table)

        # Load configuration
        self.check_joint_limits = config.ValidationConfig.CHECK_JOINT_LIMITS
        self.check_singularities = config.ValidationConfig.CHECK_SINGULARITIES
        self.check_collisions = config.ValidationConfig.CHECK_COLLISIONS
        self.check_workspace = config.ValidationConfig.CHECK_WORKSPACE

        self.singularity_threshold = config.ValidationConfig.SINGULARITY_THRESHOLD
        self.workspace_limits = config.ValidationConfig.WORKSPACE_LIMITS

    def validate(self, joint_values: Union[List[float], np.ndarray],
                joint_limits: Optional[List[Tuple[float, float]]] = None) -> ValidationResult:
        """
        Validate a joint configuration

        Args:
            joint_values: Joint angles/positions to validate
            joint_limits: Optional joint limits (uses config defaults if not provided)

        Returns:
            ValidationResult object
        """
        joint_values = np.array(joint_values).flatten()
        result = ValidationResult(valid=True)

        if len(joint_values) != self.dof:
            result.add_violation(f"Expected {self.dof} joint values, got {len(joint_values)}")
            return result

        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        # Check joint limits
        if self.check_joint_limits:
            self._check_joint_limits(joint_values, joint_limits, result)

        # Check singularities
        if self.check_singularities:
            self._check_singularities(joint_values, result)

        # Check workspace
        if self.check_workspace:
            self._check_workspace(joint_values, result)

        # Check collisions
        if self.check_collisions:
            self._check_collisions(joint_values, result)

        return result

    def validate_trajectory(self, trajectory: List[np.ndarray],
                          joint_limits: Optional[List[Tuple[float, float]]] = None,
                          check_velocity: bool = True,
                          check_acceleration: bool = True,
                          dt: float = None) -> ValidationResult:
        """
        Validate a trajectory (sequence of joint configurations)

        Args:
            trajectory: List of joint configurations
            joint_limits: Joint limits
            check_velocity: Check velocity constraints
            check_acceleration: Check acceleration constraints
            dt: Time step between configurations

        Returns:
            ValidationResult object
        """
        if dt is None:
            dt = config.TRAJECTORY_TIME_STEP

        result = ValidationResult(valid=True)

        # Validate each configuration
        for i, joints in enumerate(trajectory):
            config_result = self.validate(joints, joint_limits)
            if not config_result.valid:
                result.add_violation(f"Configuration {i}: {', '.join(config_result.violations)}")

        # Check velocity constraints
        if check_velocity and len(trajectory) > 1:
            max_velocities = config.DefaultRobotConfig.MAX_JOINT_VELOCITIES[:self.dof]
            for i in range(len(trajectory) - 1):
                velocities = (trajectory[i+1] - trajectory[i]) / dt
                for j, vel in enumerate(velocities):
                    if abs(vel) > max_velocities[j]:
                        result.add_violation(
                            f"Step {i}->{i+1}, Joint {j}: Velocity {vel:.2f} exceeds limit {max_velocities[j]:.2f}"
                        )

        # Check acceleration constraints
        if check_acceleration and len(trajectory) > 2:
            max_accelerations = config.DefaultRobotConfig.MAX_JOINT_ACCELERATIONS[:self.dof]
            for i in range(len(trajectory) - 2):
                vel1 = (trajectory[i+1] - trajectory[i]) / dt
                vel2 = (trajectory[i+2] - trajectory[i+1]) / dt
                accelerations = (vel2 - vel1) / dt

                for j, acc in enumerate(accelerations):
                    if abs(acc) > max_accelerations[j]:
                        result.add_violation(
                            f"Step {i}->{i+1}, Joint {j}: Acceleration {acc:.2f} exceeds limit {max_accelerations[j]:.2f}"
                        )

        return result

    def _check_joint_limits(self, joint_values: np.ndarray,
                           joint_limits: List[Tuple[float, float]],
                           result: ValidationResult):
        """Check if joints are within limits"""
        for i, (joint_val, (min_val, max_val)) in enumerate(zip(joint_values, joint_limits)):
            if joint_val < min_val:
                result.add_violation(
                    f"Joint {i}: value {joint_val:.2f} below minimum {min_val:.2f}"
                )
            elif joint_val > max_val:
                result.add_violation(
                    f"Joint {i}: value {joint_val:.2f} above maximum {max_val:.2f}"
                )

            # Warning for near-limit values
            range_size = max_val - min_val
            margin = range_size * 0.1  # 10% margin
            if joint_val < min_val + margin:
                result.add_warning(
                    f"Joint {i}: value {joint_val:.2f} close to minimum limit {min_val:.2f}"
                )
            elif joint_val > max_val - margin:
                result.add_warning(
                    f"Joint {i}: value {joint_val:.2f} close to maximum limit {max_val:.2f}"
                )

    def _check_singularities(self, joint_values: np.ndarray, result: ValidationResult):
        """Check if configuration is near singularity"""
        try:
            manipulability = self.fk.compute_manipulability(joint_values)

            if manipulability < self.singularity_threshold:
                result.add_violation(
                    f"Near singularity: manipulability {manipulability:.6f} below threshold {self.singularity_threshold}"
                )
            elif manipulability < self.singularity_threshold * 2:
                result.add_warning(
                    f"Approaching singularity: manipulability {manipulability:.6f}"
                )
        except Exception as e:
            result.add_warning(f"Could not compute manipulability: {str(e)}")

    def _check_workspace(self, joint_values: np.ndarray, result: ValidationResult):
        """Check if end-effector is within workspace limits"""
        try:
            position = self.fk.get_position(joint_values)

            for axis, (min_val, max_val) in self.workspace_limits.items():
                axis_idx = {'x': 0, 'y': 1, 'z': 2}[axis]
                pos_val = position[axis_idx]

                if pos_val < min_val or pos_val > max_val:
                    result.add_violation(
                        f"End-effector {axis.upper()}-position {pos_val:.3f}m outside workspace [{min_val:.3f}, {max_val:.3f}]"
                    )
        except Exception as e:
            result.add_warning(f"Could not check workspace: {str(e)}")

    def _check_collisions(self, joint_values: np.ndarray, result: ValidationResult):
        """Check for self-collisions (simplified check)"""
        # This is a placeholder for collision detection
        # Real collision detection would require detailed geometric models
        result.add_warning("Collision detection not fully implemented")

    def is_configuration_valid(self, joint_values: Union[List[float], np.ndarray],
                              joint_limits: Optional[List[Tuple[float, float]]] = None) -> bool:
        """
        Quick check if configuration is valid

        Args:
            joint_values: Joint configuration
            joint_limits: Joint limits

        Returns:
            True if valid, False otherwise
        """
        result = self.validate(joint_values, joint_limits)
        return result.valid

    def clip_to_limits(self, joint_values: Union[List[float], np.ndarray],
                      joint_limits: Optional[List[Tuple[float, float]]] = None) -> np.ndarray:
        """
        Clip joint values to be within limits

        Args:
            joint_values: Joint configuration
            joint_limits: Joint limits

        Returns:
            Clipped joint values
        """
        joint_values = np.array(joint_values).flatten()

        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        clipped = np.array([
            np.clip(val, min_val, max_val)
            for val, (min_val, max_val) in zip(joint_values, joint_limits)
        ])

        return clipped

    def get_distance_to_limits(self, joint_values: Union[List[float], np.ndarray],
                              joint_limits: Optional[List[Tuple[float, float]]] = None) -> np.ndarray:
        """
        Get minimum distance of each joint to its limits

        Args:
            joint_values: Joint configuration
            joint_limits: Joint limits

        Returns:
            Array of distances to nearest limit for each joint
        """
        joint_values = np.array(joint_values).flatten()

        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        distances = np.array([
            min(val - min_val, max_val - val)
            for val, (min_val, max_val) in zip(joint_values, joint_limits)
        ])

        return distances

    def __repr__(self) -> str:
        return f"RobotValidator(robot='{self.dh_table.name}', dof={self.dof})"


# ============================================================================
# CONVENIENCE FUNCTIONS
# ============================================================================

def validate_configuration(dh_table: DHTable, joint_values: Union[List[float], np.ndarray],
                          joint_limits: Optional[List[Tuple[float, float]]] = None) -> ValidationResult:
    """
    Convenience function to validate a configuration

    Args:
        dh_table: DH parameters table
        joint_values: Joint configuration
        joint_limits: Joint limits

    Returns:
        ValidationResult object
    """
    validator = RobotValidator(dh_table)
    return validator.validate(joint_values, joint_limits)


def is_valid_configuration(dh_table: DHTable, joint_values: Union[List[float], np.ndarray],
                          joint_limits: Optional[List[Tuple[float, float]]] = None) -> bool:
    """
    Quick check if configuration is valid

    Args:
        dh_table: DH parameters table
        joint_values: Joint configuration
        joint_limits: Joint limits

    Returns:
        True if valid
    """
    validator = RobotValidator(dh_table)
    return validator.is_configuration_valid(joint_values, joint_limits)


# ============================================================================
# SAFETY FUNCTIONS
# ============================================================================

def check_safety(joint_values: Union[List[float], np.ndarray],
                joint_velocities: Optional[np.ndarray] = None,
                joint_limits: Optional[List[Tuple[float, float]]] = None,
                velocity_limits: Optional[List[float]] = None) -> Tuple[bool, List[str]]:
    """
    Comprehensive safety check

    Args:
        joint_values: Current joint values
        joint_velocities: Current joint velocities (optional)
        joint_limits: Position limits
        velocity_limits: Velocity limits

    Returns:
        Tuple of (is_safe, list_of_issues)
    """
    joint_values = np.array(joint_values).flatten()
    issues = []
    is_safe = True

    # Check position limits
    if joint_limits is not None:
        for i, (val, (min_val, max_val)) in enumerate(zip(joint_values, joint_limits)):
            if val < min_val or val > max_val:
                issues.append(f"Joint {i} out of position limits")
                is_safe = False

    # Check velocity limits
    if joint_velocities is not None and velocity_limits is not None:
        joint_velocities = np.array(joint_velocities).flatten()
        for i, (vel, max_vel) in enumerate(zip(joint_velocities, velocity_limits)):
            if abs(vel) > max_vel:
                issues.append(f"Joint {i} exceeds velocity limit")
                is_safe = False

    return is_safe, issues


def emergency_stop_trajectory(current_joints: np.ndarray,
                             current_velocities: np.ndarray,
                             max_deceleration: Optional[List[float]] = None,
                             dt: float = None) -> List[np.ndarray]:
    """
    Generate emergency stop trajectory

    Args:
        current_joints: Current joint positions
        current_velocities: Current joint velocities
        max_deceleration: Maximum deceleration for each joint
        dt: Time step

    Returns:
        List of joint configurations for emergency stop
    """
    if dt is None:
        dt = config.TRAJECTORY_TIME_STEP

    if max_deceleration is None:
        max_deceleration = config.DefaultRobotConfig.MAX_JOINT_ACCELERATIONS

    current_joints = np.array(current_joints).flatten()
    current_velocities = np.array(current_velocities).flatten()
    max_deceleration = np.array(max_deceleration)

    trajectory = [current_joints.copy()]

    # Decelerate each joint independently
    while np.linalg.norm(current_velocities) > 1e-3:
        # Compute deceleration
        decel = np.sign(current_velocities) * max_deceleration
        new_velocities = current_velocities - decel * dt

        # Don't overshoot zero
        for i in range(len(new_velocities)):
            if np.sign(new_velocities[i]) != np.sign(current_velocities[i]):
                new_velocities[i] = 0

        # Update position
        current_joints = current_joints + current_velocities * dt
        current_velocities = new_velocities

        trajectory.append(current_joints.copy())

    return trajectory


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    from d_h_table import create_2dof_planar

    print("=" * 70)
    print("Validation Module - Example Usage")
    print("=" * 70)

    # Example 1: Validate valid configuration
    print("\nExample 1: Valid Configuration")
    print("-" * 70)

    robot = create_2dof_planar()
    validator = RobotValidator(robot)

    joints_valid = [45, 30]
    result1 = validator.validate(joints_valid)

    print(f"Joint values: {joints_valid}")
    print(f"Valid: {result1.valid}")
    result1.print_report()

    # Example 2: Validate invalid configuration (out of limits)
    print("\nExample 2: Invalid Configuration (Out of Limits)")
    print("-" * 70)

    joints_invalid = [200, 30]  # Exceeds joint limit
    joint_limits = [(-180, 180), (-180, 180)]
    result2 = validator.validate(joints_invalid, joint_limits)

    print(f"Joint values: {joints_invalid}")
    print(f"Valid: {result2.valid}")
    result2.print_report()

    # Example 3: Validate trajectory
    print("\nExample 3: Validate Trajectory")
    print("-" * 70)

    trajectory = [
        np.array([0, 0]),
        np.array([10, 10]),
        np.array([20, 20]),
        np.array([30, 30])
    ]

    result3 = validator.validate_trajectory(trajectory, joint_limits, dt=0.1)
    print("Trajectory validation:")
    result3.print_report()

    # Example 4: Clip to limits
    print("\nExample 4: Clip to Limits")
    print("-" * 70)

    joints_out = [200, -200]
    joints_clipped = validator.clip_to_limits(joints_out, joint_limits)
    print(f"Original: {joints_out}")
    print(f"Clipped: {joints_clipped}")

    # Example 5: Safety check
    print("\nExample 5: Safety Check")
    print("-" * 70)

    is_safe, issues = check_safety([45, 30], joint_limits=joint_limits)
    print(f"Is safe: {is_safe}")
    if issues:
        print("Issues:", issues)
    else:
        print("No safety issues detected")

    print("\n" + "=" * 70)
