"""
Configuration module for xDOF Robot Arm project
Contains global settings, constants, and robot configurations
"""

import numpy as np
from typing import Dict, List, Tuple, Optional

# ============================================================================
# MATHEMATICAL CONSTANTS
# ============================================================================
EPSILON = 1e-10  # Small value for numerical comparisons
MAX_ITERATIONS = 1000  # Maximum iterations for iterative algorithms
CONVERGENCE_THRESHOLD = 1e-6  # Convergence threshold for iterative solvers

# ============================================================================
# ANGLE UNITS
# ============================================================================
USE_DEGREES = True  # Set to False to use radians throughout

# ============================================================================
# INVERSE KINEMATICS SETTINGS
# ============================================================================
IK_METHOD = "numerical"  # Options: "analytical", "numerical", "geometric"
IK_SOLVER = "jacobian"  # Options: "jacobian", "levenberg_marquardt", "newton"
IK_MAX_ITERATIONS = 100
IK_TOLERANCE = 1e-4
IK_DAMPING_FACTOR = 0.01  # For damped least squares

# ============================================================================
# TRAJECTORY PLANNING SETTINGS
# ============================================================================
TRAJECTORY_RESOLUTION = 100  # Number of points in trajectory
TRAJECTORY_TIME_STEP = 0.01  # Time step in seconds
MAX_JOINT_VELOCITY = 180.0  # degrees/second (or rad/s if USE_DEGREES=False)
MAX_JOINT_ACCELERATION = 360.0  # degrees/second^2

# ============================================================================
# VISUALIZATION SETTINGS
# ============================================================================
PLOT_STYLE = "modern"  # Options: "classic", "modern", "minimal"
SHOW_FRAMES = True  # Show coordinate frames for each link
SHOW_TRAJECTORY = True  # Show end-effector trajectory
ANIMATION_FPS = 30  # Frames per second for animation
FIGURE_SIZE = (12, 9)  # Figure size in inches

# Color schemes for visualization
COLORS = {
    'link': '#2E86AB',
    'joint': '#A23B72',
    'end_effector': '#F18F01',
    'trajectory': '#C73E1D',
    'frame_x': '#FF0000',
    'frame_y': '#00FF00',
    'frame_z': '#0000FF',
    'workspace': '#CCCCCC',
    'grid': '#EEEEEE'
}

# ============================================================================
# ROBOT PRESETS
# ============================================================================
# Common robot configurations that can be loaded

ROBOT_PRESETS = {
    "2DOF_PLANAR": {
        "name": "2-DOF Planar Robot",
        "dof": 2,
        "description": "Simple 2-link planar robot arm",
        "default_lengths": [1.0, 1.0],
        "joint_limits": [(-180, 180), (-180, 180)],
    },

    "3DOF_PLANAR": {
        "name": "3-DOF Planar Robot",
        "dof": 3,
        "description": "3-link planar robot arm",
        "default_lengths": [1.0, 0.8, 0.6],
        "joint_limits": [(-180, 180), (-180, 180), (-180, 180)],
    },

    "PUMA560": {
        "name": "PUMA 560",
        "dof": 6,
        "description": "Classic 6-DOF industrial robot",
        "joint_limits": [
            (-160, 160),  # Joint 1
            (-225, 45),   # Joint 2
            (-45, 225),   # Joint 3
            (-110, 170),  # Joint 4
            (-100, 100),  # Joint 5
            (-266, 266),  # Joint 6
        ],
    },

    "SCARA": {
        "name": "SCARA Robot",
        "dof": 4,
        "description": "Selective Compliance Assembly Robot Arm",
        "joint_limits": [
            (-180, 180),  # Joint 1 (rotation)
            (-180, 180),  # Joint 2 (rotation)
            (0, 0.5),     # Joint 3 (prismatic, meters)
            (-180, 180),  # Joint 4 (rotation)
        ],
    },

    "STANFORD": {
        "name": "Stanford Arm",
        "dof": 6,
        "description": "Classic research robot with spherical wrist",
        "joint_limits": [
            (-180, 180),
            (-180, 180),
            (0, 1.0),     # Prismatic joint
            (-180, 180),
            (-180, 180),
            (-180, 180),
        ],
    }
}

# ============================================================================
# DEFAULT ROBOT CONFIGURATION
# ============================================================================
class DefaultRobotConfig:
    """Default configuration for a generic robot"""

    DOF = 6  # Degrees of freedom

    # Joint limits in degrees (or radians if USE_DEGREES=False)
    # Format: [(min1, max1), (min2, max2), ...]
    JOINT_LIMITS = [
        (-180, 180),
        (-180, 180),
        (-180, 180),
        (-180, 180),
        (-180, 180),
        (-180, 180),
    ]

    # Initial joint positions (home position)
    HOME_POSITION = [0, 0, 0, 0, 0, 0]

    # Maximum joint velocities (degrees/second or rad/s)
    MAX_JOINT_VELOCITIES = [180, 180, 180, 180, 180, 180]

    # Maximum joint accelerations
    MAX_JOINT_ACCELERATIONS = [360, 360, 360, 360, 360, 360]

    # Joint names for reference
    JOINT_NAMES = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]

# ============================================================================
# VALIDATION SETTINGS
# ============================================================================
class ValidationConfig:
    """Configuration for validation and safety checks"""

    CHECK_JOINT_LIMITS = True
    CHECK_SINGULARITIES = True
    CHECK_COLLISIONS = False  # Set to True if collision detection is implemented
    CHECK_WORKSPACE = True

    SINGULARITY_THRESHOLD = 0.01  # Minimum manipulability for singularity detection
    COLLISION_MARGIN = 0.05  # Safety margin for collision detection (meters)

    # Workspace limits (x, y, z) in meters
    WORKSPACE_LIMITS = {
        'x': (-3.0, 3.0),
        'y': (-3.0, 3.0),
        'z': (-1.0, 3.0),
    }

# ============================================================================
# LOGGING SETTINGS
# ============================================================================
class LoggingConfig:
    """Logging configuration"""

    ENABLE_LOGGING = True
    LOG_LEVEL = "INFO"  # Options: "DEBUG", "INFO", "WARNING", "ERROR"
    LOG_TO_FILE = False
    LOG_FILE_PATH = "robot_arm.log"

    # What to log
    LOG_FK_CALCULATIONS = False
    LOG_IK_CALCULATIONS = True
    LOG_TRAJECTORY_GENERATION = True
    LOG_VALIDATION_CHECKS = True

# ============================================================================
# PERFORMANCE SETTINGS
# ============================================================================
class PerformanceConfig:
    """Performance and optimization settings"""

    USE_NUMBA = False  # Set to True to use Numba JIT compilation (requires numba package)
    USE_CACHING = True  # Cache frequently computed values
    PARALLEL_PROCESSING = False  # Use multiprocessing for batch calculations

    # Memory settings
    MAX_CACHE_SIZE = 1000  # Maximum number of cached results
    CLEAR_CACHE_ON_CONFIG_CHANGE = True

# ============================================================================
# HELPER FUNCTIONS
# ============================================================================

def load_preset(preset_name: str) -> Dict:
    """
    Load a predefined robot configuration

    Args:
        preset_name: Name of the preset (e.g., "PUMA560")

    Returns:
        Dictionary containing robot configuration
    """
    if preset_name not in ROBOT_PRESETS:
        available = ", ".join(ROBOT_PRESETS.keys())
        raise ValueError(f"Unknown preset '{preset_name}'. Available: {available}")

    return ROBOT_PRESETS[preset_name].copy()


def get_all_presets() -> List[str]:
    """Get list of all available robot presets"""
    return list(ROBOT_PRESETS.keys())


def validate_config() -> Tuple[bool, List[str]]:
    """
    Validate current configuration settings

    Returns:
        Tuple of (is_valid, list_of_warnings)
    """
    warnings = []

    # Check DOF consistency
    if len(DefaultRobotConfig.JOINT_LIMITS) != DefaultRobotConfig.DOF:
        warnings.append("Number of joint limits doesn't match DOF")

    if len(DefaultRobotConfig.HOME_POSITION) != DefaultRobotConfig.DOF:
        warnings.append("Home position size doesn't match DOF")

    # Check physical constraints
    if MAX_JOINT_VELOCITY <= 0:
        warnings.append("MAX_JOINT_VELOCITY must be positive")

    if MAX_JOINT_ACCELERATION <= 0:
        warnings.append("MAX_JOINT_ACCELERATION must be positive")

    # Check numerical parameters
    if IK_TOLERANCE <= 0:
        warnings.append("IK_TOLERANCE must be positive")

    if IK_MAX_ITERATIONS <= 0:
        warnings.append("IK_MAX_ITERATIONS must be positive")

    is_valid = len(warnings) == 0
    return is_valid, warnings


def print_config_summary():
    """Print a summary of current configuration"""
    print("=" * 70)
    print("xDOF Robot Arm - Configuration Summary")
    print("=" * 70)
    print(f"Degrees of Freedom: {DefaultRobotConfig.DOF}")
    print(f"Angle Units: {'Degrees' if USE_DEGREES else 'Radians'}")
    print(f"IK Method: {IK_METHOD}")
    print(f"IK Solver: {IK_SOLVER}")
    print(f"Visualization: {'Enabled' if SHOW_FRAMES else 'Disabled'}")
    print(f"Validation Checks: {'Enabled' if ValidationConfig.CHECK_JOINT_LIMITS else 'Disabled'}")
    print("=" * 70)

    is_valid, warnings = validate_config()
    if not is_valid:
        print("⚠ Configuration Warnings:")
        for warning in warnings:
            print(f"  - {warning}")
        print("=" * 70)


# ============================================================================
# EXPORT CONFIGURATION
# ============================================================================

def export_config_to_dict() -> Dict:
    """Export current configuration as dictionary"""
    return {
        'math': {
            'epsilon': EPSILON,
            'max_iterations': MAX_ITERATIONS,
            'convergence_threshold': CONVERGENCE_THRESHOLD,
        },
        'units': {
            'use_degrees': USE_DEGREES,
        },
        'inverse_kinematics': {
            'method': IK_METHOD,
            'solver': IK_SOLVER,
            'max_iterations': IK_MAX_ITERATIONS,
            'tolerance': IK_TOLERANCE,
            'damping_factor': IK_DAMPING_FACTOR,
        },
        'trajectory': {
            'resolution': TRAJECTORY_RESOLUTION,
            'time_step': TRAJECTORY_TIME_STEP,
            'max_velocity': MAX_JOINT_VELOCITY,
            'max_acceleration': MAX_JOINT_ACCELERATION,
        },
        'robot': {
            'dof': DefaultRobotConfig.DOF,
            'joint_limits': DefaultRobotConfig.JOINT_LIMITS,
            'home_position': DefaultRobotConfig.HOME_POSITION,
        }
    }


if __name__ == "__main__":
    # Print configuration when run directly
    print_config_summary()

    print("\nAvailable Robot Presets:")
    for preset_name in get_all_presets():
        preset = ROBOT_PRESETS[preset_name]
        print(f"  - {preset_name}: {preset['description']}")
