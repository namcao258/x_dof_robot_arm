# -*- coding: utf-8 -*-
"""
Denavit-Hartenberg (DH) Parameters Table Module

This module handles DH parameter definitions for robot arms.
Supports both standard and modified DH conventions.

DH Parameters:
- theta (theta): Joint angle (rotation around z-axis)
- d: Link offset (translation along z-axis)
- a (or r): Link length (translation along x-axis)
- alpha (±): Link twist (rotation around x-axis)
"""

import numpy as np
from typing import List, Dict, Tuple, Optional, Union
from dataclasses import dataclass, field
import json


@dataclass
class DHParameter:
    """
    Single DH parameter set for one joint/link

    Attributes:
        theta: Joint angle (degrees or radians)
        d: Link offset
        a: Link length
        alpha: Link twist (degrees or radians)
        joint_type: 'revolute' or 'prismatic'
        offset: Additional offset for joint angle/distance
    """
    theta: float = 0.0
    d: float = 0.0
    a: float = 0.0
    alpha: float = 0.0
    joint_type: str = 'revolute'  # 'revolute' or 'prismatic'
    offset: float = 0.0
    name: str = ""

    def __post_init__(self):
        """Validate DH parameters after initialization"""
        if self.joint_type not in ['revolute', 'prismatic']:
            raise ValueError(f"joint_type must be 'revolute' or 'prismatic', got '{self.joint_type}'")

    def copy(self) -> 'DHParameter':
        """Create a deep copy of this DH parameter"""
        return DHParameter(
            theta=self.theta,
            d=self.d,
            a=self.a,
            alpha=self.alpha,
            joint_type=self.joint_type,
            offset=self.offset,
            name=self.name
        )

    def to_dict(self) -> Dict:
        """Convert to dictionary for serialization"""
        return {
            'theta': self.theta,
            'd': self.d,
            'a': self.a,
            'alpha': self.alpha,
            'joint_type': self.joint_type,
            'offset': self.offset,
            'name': self.name
        }

    @staticmethod
    def from_dict(data: Dict) -> 'DHParameter':
        """Create DHParameter from dictionary"""
        return DHParameter(**data)


class DHTable:
    """
    Complete DH parameters table for a robot manipulator

    This class manages the complete set of DH parameters for all joints
    and provides methods for manipulation and validation.
    """

    def __init__(self, dh_params: Optional[List[DHParameter]] = None,
                 convention: str = 'standard',
                 name: str = "Generic Robot",
                 base_transform: Optional[np.ndarray] = None):
        """
        Initialize DH table

        Args:
            dh_params: List of DH parameters for each joint
            convention: 'standard' (Craig) or 'modified' (Khalil & Kleinfinger)
            name: Name of the robot configuration
            base_transform: Optional 4x4 transformation matrix to apply to base frame
                          (useful for aligning DH frames with physical robot frames)
        """
        self.dh_params = dh_params if dh_params is not None else []
        self.convention = convention
        self.name = name
        self.base_transform = base_transform if base_transform is not None else np.eye(4)

        if convention not in ['standard', 'modified']:
            raise ValueError(f"Convention must be 'standard' or 'modified', got '{convention}'")

    @property
    def dof(self) -> int:
        """Get degrees of freedom (number of joints)"""
        return len(self.dh_params)

    def add_joint(self, dh_param: DHParameter) -> None:
        """Add a new joint to the table"""
        self.dh_params.append(dh_param)

    def remove_joint(self, index: int) -> None:
        """Remove a joint from the table"""
        if 0 <= index < len(self.dh_params):
            self.dh_params.pop(index)
        else:
            raise IndexError(f"Joint index {index} out of range")

    def get_joint(self, index: int) -> DHParameter:
        """Get DH parameters for a specific joint"""
        if 0 <= index < len(self.dh_params):
            return self.dh_params[index]
        else:
            raise IndexError(f"Joint index {index} out of range")

    def update_joint(self, index: int, dh_param: DHParameter) -> None:
        """Update DH parameters for a specific joint"""
        if 0 <= index < len(self.dh_params):
            self.dh_params[index] = dh_param
        else:
            raise IndexError(f"Joint index {index} out of range")

    def get_variable_indices(self) -> Tuple[List[int], List[int]]:
        """
        Get indices of revolute and prismatic joints

        Returns:
            Tuple of (revolute_indices, prismatic_indices)
        """
        revolute = [i for i, dh in enumerate(self.dh_params) if dh.joint_type == 'revolute']
        prismatic = [i for i, dh in enumerate(self.dh_params) if dh.joint_type == 'prismatic']
        return revolute, prismatic

    def to_numpy_array(self, joint_values: Optional[List[float]] = None) -> np.ndarray:
        """
        Convert DH table to numpy array format

        Args:
            joint_values: Optional joint values to apply. If None, uses default values from table

        Returns:
            numpy array of shape (n, 4) with columns [theta, d, a, alpha]
        """
        if joint_values is not None and len(joint_values) != self.dof:
            raise ValueError(f"Expected {self.dof} joint values, got {len(joint_values)}")

        table = np.zeros((self.dof, 4))

        for i, dh in enumerate(self.dh_params):
            if joint_values is not None:
                if dh.joint_type == 'revolute':
                    theta = joint_values[i] + dh.offset
                    d = dh.d
                else:  # prismatic
                    theta = dh.theta + dh.offset
                    d = joint_values[i]
            else:
                theta = dh.theta
                d = dh.d

            table[i] = [theta, d, dh.a, dh.alpha]

        return table

    def save_to_file(self, filename: str) -> None:
        """Save DH table to JSON file"""
        data = {
            'name': self.name,
            'convention': self.convention,
            'dof': self.dof,
            'parameters': [dh.to_dict() for dh in self.dh_params]
        }

        with open(filename, 'w', encoding='utf-8') as f:
            json.dump(data, f, indent=2, ensure_ascii=False)

    @staticmethod
    def load_from_file(filename: str) -> 'DHTable':
        """Load DH table from JSON file"""
        with open(filename, 'r', encoding='utf-8') as f:
            data = json.load(f)

        dh_params = [DHParameter.from_dict(param) for param in data['parameters']]
        return DHTable(
            dh_params=dh_params,
            convention=data.get('convention', 'standard'),
            name=data.get('name', 'Generic Robot')
        )

    def print_table(self, joint_values: Optional[List[float]] = None) -> None:
        """Print DH table in a formatted way"""
        print("=" * 90)
        print(f"DH Parameters Table: {self.name}")
        print(f"Convention: {self.convention.capitalize()}")
        print(f"DOF: {self.dof}")
        print("=" * 90)
        print(f"{'Joint':<8} {'Type':<10} {'theta (theta)':<12} {'d':<12} {'a':<12} {'± (alpha)':<12}")
        print("-" * 90)

        for i, dh in enumerate(self.dh_params):
            if joint_values is not None and i < len(joint_values):
                if dh.joint_type == 'revolute':
                    theta_val = joint_values[i] + dh.offset
                    d_val = dh.d
                    theta_str = f"{theta_val:.4f}*"
                    d_str = f"{d_val:.4f}"
                else:
                    theta_val = dh.theta + dh.offset
                    d_val = joint_values[i]
                    theta_str = f"{theta_val:.4f}"
                    d_str = f"{d_val:.4f}*"
            else:
                theta_str = f"{dh.theta:.4f}"
                d_str = f"{dh.d:.4f}"

            name = dh.name if dh.name else f"J{i+1}"
            print(f"{name:<8} {dh.joint_type:<10} {theta_str:<12} {d_str:<12} "
                  f"{dh.a:.4f}{''.ljust(8)} {dh.alpha:.4f}")

        print("=" * 90)
        if joint_values is not None:
            print("* = Variable (joint value applied)")
        print()

    def __repr__(self) -> str:
        return f"DHTable(name='{self.name}', dof={self.dof}, convention='{self.convention}')"

    def __len__(self) -> int:
        return self.dof


# ============================================================================
# PREDEFINED ROBOT CONFIGURATIONS
# ============================================================================

# ========== Universal Robots (UR Series) ==========

def create_ur3() -> DHTable:
    """
    Create DH table for Universal Robots UR3
    Collaborative robot with 3 kg payload
    Modified DH parameters

    Note: Uses pure Modified DH convention without base transformation.
    Motor placement and torque calculations are handled separately in motor selection module.
    """
    dh_params = [
        DHParameter(theta=0, d=0.1519, a=0, alpha=90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=-0.24365, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=-0.21325, alpha=0, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.11235, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0.08535, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.0819, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]

    # No base transformation - use pure DH frames
    # Motor placement logic handles physical motor locations
    return DHTable(dh_params, convention='modified', name='UR3')


def create_ur5() -> DHTable:
    """
    Create DH table for Universal Robots UR5
    Most popular collaborative robot, 5 kg payload
    Modified DH parameters

    Note: Uses pure Modified DH convention without base transformation.
    Motor placement and torque calculations are handled separately in motor selection module.
    """
    dh_params = [
        DHParameter(theta=0, d=0.089159, a=0, alpha=90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=-0.42500, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=-0.39225, alpha=0, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.10915, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0.09465, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.0823, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]

    # No base transformation - use pure DH frames
    # Motor placement logic handles physical motor locations
    return DHTable(dh_params, convention='modified', name='UR5')


def create_ur10() -> DHTable:
    """
    Create DH table for Universal Robots UR10
    Heavy-duty collaborative robot, 10 kg payload
    Modified DH parameters

    Note: Uses pure Modified DH convention without base transformation.
    Motor placement and torque calculations are handled separately in motor selection module.
    """
    dh_params = [
        DHParameter(theta=0, d=0.1273, a=0, alpha=90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=-0.612, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=-0.5723, alpha=0, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.163941, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0.1157, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.0922, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]

    # No base transformation - use pure DH frames
    # Motor placement logic handles physical motor locations
    return DHTable(dh_params, convention='modified', name='UR10')


def create_denso_vp6242m() -> DHTable:
    """
    Create DH table for Denso VP-6242M
    High-speed 6-axis robot
    Standard DH parameters
    """
    dh_params = [
        DHParameter(theta=0, d=0.330, a=0.075, alpha=-90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=0.365, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0.035, alpha=-90, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.405, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.080, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]
    return DHTable(dh_params, convention='standard', name='Denso VP-6242M')


def create_abb_irb120() -> DHTable:
    """
    Create DH table for ABB IRB 120
    Compact 6-axis robot
    """
    dh_params = [
        DHParameter(theta=0, d=0.290, a=0, alpha=-90, joint_type='revolute', name="theta1"),
        DHParameter(theta=-90, d=0, a=0.270, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0.070, alpha=-90, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.302, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.072, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]
    return DHTable(dh_params, convention='standard', name='ABB IRB 120')


def create_kuka_kr5() -> DHTable:
    """
    Create DH table for KUKA KR 5
    Small payload robot
    """
    dh_params = [
        DHParameter(theta=0, d=0.400, a=0.180, alpha=-90, joint_type='revolute', name="theta1"),
        DHParameter(theta=-90, d=0, a=0.600, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0.120, alpha=90, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.620, a=0, alpha=-90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0, a=0, alpha=90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.115, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]
    return DHTable(dh_params, convention='standard', name='KUKA KR 5')


# ========== Planar Robots (Educational) ==========

def create_2dof_planar() -> DHTable:
    """
    Create a simple 2-DOF planar robot arm

    Link 1: length = 1.0
    Link 2: length = 1.0
    """
    dh_params = [
        DHParameter(theta=0, d=0, a=1.0, alpha=0, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=1.0, alpha=0, joint_type='revolute', name="theta2"),
    ]
    return DHTable(dh_params, convention='standard', name='2-DOF Planar Robot')


def create_3dof_planar() -> DHTable:
    """
    Create a 3-DOF planar robot arm

    Link 1: length = 1.0
    Link 2: length = 0.8
    Link 3: length = 0.6
    """
    dh_params = [
        DHParameter(theta=0, d=0, a=1.0, alpha=0, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=0.8, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0.6, alpha=0, joint_type='revolute', name="theta3"),
    ]
    return DHTable(dh_params, convention='standard', name='3-DOF Planar Robot')


def create_puma560() -> DHTable:
    """
    Create DH table for PUMA 560 robot (standard configuration)

    Classic 6-DOF industrial robot with spherical wrist
    """
    dh_params = [
        DHParameter(theta=0, d=0.67183, a=0, alpha=90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=0.4318, alpha=0, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0.15005, a=0.0203, alpha=-90, joint_type='revolute', name="theta3"),
        DHParameter(theta=0, d=0.4318, a=0, alpha=90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0, a=0, alpha=-90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]
    return DHTable(dh_params, convention='standard', name='PUMA 560')


def create_stanford_arm() -> DHTable:
    """
    Create DH table for Stanford Arm

    6-DOF robot with one prismatic joint (joint 3)
    """
    dh_params = [
        DHParameter(theta=0, d=0.412, a=0, alpha=-90, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0.154, a=0, alpha=90, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0, alpha=0, joint_type='prismatic', name="d3"),
        DHParameter(theta=0, d=0, a=0, alpha=-90, joint_type='revolute', name="theta4"),
        DHParameter(theta=0, d=0, a=0, alpha=90, joint_type='revolute', name="theta5"),
        DHParameter(theta=0, d=0.263, a=0, alpha=0, joint_type='revolute', name="theta6"),
    ]
    return DHTable(dh_params, convention='standard', name='Stanford Arm')


def create_scara() -> DHTable:
    """
    Create DH table for SCARA robot

    4-DOF: 2 revolute + 1 prismatic + 1 revolute
    """
    dh_params = [
        DHParameter(theta=0, d=0.4, a=0.35, alpha=0, joint_type='revolute', name="theta1"),
        DHParameter(theta=0, d=0, a=0.25, alpha=180, joint_type='revolute', name="theta2"),
        DHParameter(theta=0, d=0, a=0, alpha=0, joint_type='prismatic', name="d3"),
        DHParameter(theta=0, d=0, a=0, alpha=0, joint_type='revolute', name="theta4"),
    ]
    return DHTable(dh_params, convention='standard', name='SCARA Robot')


def create_custom_robot(link_lengths: List[float],
                       link_twists: Optional[List[float]] = None,
                       link_offsets: Optional[List[float]] = None,
                       joint_types: Optional[List[str]] = None,
                       name: str = "Custom Robot") -> DHTable:
    """
    Create a custom robot configuration

    Args:
        link_lengths: List of 'a' parameters (link lengths)
        link_twists: List of 'alpha' parameters (default: all zeros)
        link_offsets: List of 'd' parameters (default: all zeros)
        joint_types: List of joint types (default: all revolute)
        name: Name of the robot

    Returns:
        DHTable object
    """
    n = len(link_lengths)

    if link_twists is None:
        link_twists = [0.0] * n
    if link_offsets is None:
        link_offsets = [0.0] * n
    if joint_types is None:
        joint_types = ['revolute'] * n

    if len(link_twists) != n or len(link_offsets) != n or len(joint_types) != n:
        raise ValueError("All parameter lists must have the same length")

    dh_params = []
    for i in range(n):
        dh_params.append(DHParameter(
            theta=0,
            d=link_offsets[i],
            a=link_lengths[i],
            alpha=link_twists[i],
            joint_type=joint_types[i],
            name=f"J{i+1}"
        ))

    return DHTable(dh_params, convention='standard', name=name)


# ============================================================================
# FACTORY FUNCTION
# ============================================================================

def get_robot(robot_name: str) -> DHTable:
    """
    Factory function to get predefined robot configurations

    Args:
        robot_name: Name of the robot

    Returns:
        DHTable object for the specified robot
    """
    robots = {
        # Educational planar robots
        '2dof': create_2dof_planar,
        '2dof_planar': create_2dof_planar,
        '3dof': create_3dof_planar,
        '3dof_planar': create_3dof_planar,

        # Classic industrial robots
        'puma560': create_puma560,
        'puma': create_puma560,
        'stanford': create_stanford_arm,
        'stanford_arm': create_stanford_arm,
        'scara': create_scara,

        # Universal Robots (UR)
        'ur3': create_ur3,
        'ur5': create_ur5,
        'ur10': create_ur10,

        # Denso
        'denso_vp6242m': create_denso_vp6242m,
        'denso': create_denso_vp6242m,
        'vp6242m': create_denso_vp6242m,

        # ABB
        'abb_irb120': create_abb_irb120,
        'irb120': create_abb_irb120,

        # KUKA
        'kuka_kr5': create_kuka_kr5,
        'kr5': create_kuka_kr5,
    }

    robot_name_lower = robot_name.lower()
    if robot_name_lower not in robots:
        available = ", ".join(sorted(set(robots.keys())))
        raise ValueError(f"Unknown robot '{robot_name}'. Available: {available}")

    return robots[robot_name_lower]()


def get_all_presets() -> list:
    """
    Get list of all available robot presets (organized by category)

    Returns:
        List of robot preset names
    """
    return [
        # Educational
        '2dof',
        '3dof',

        # Universal Robots
        'ur3',
        'ur5',
        'ur10',

        # Denso
        'denso_vp6242m',

        # ABB
        'abb_irb120',

        # KUKA
        'kuka_kr5',

        # Classic
        'puma560',
        'stanford',
        'scara',
    ]


def get_robot_info(robot_name: str) -> dict:
    """
    Get detailed information about a robot

    Args:
        robot_name: Name of the robot

    Returns:
        Dictionary with robot information
    """
    info = {
        '2dof': {
            'name': '2-DOF Planar Robot',
            'dof': 2,
            'type': 'Educational',
            'description': 'Simple 2-link planar robot for learning',
            'manufacturer': 'Generic',
        },
        '3dof': {
            'name': '3-DOF Planar Robot',
            'dof': 3,
            'type': 'Educational',
            'description': '3-link planar robot with orientation control',
            'manufacturer': 'Generic',
        },
        'ur3': {
            'name': 'Universal Robots UR3',
            'dof': 6,
            'type': 'Collaborative',
            'description': 'Compact cobot, 3kg payload, 500mm reach',
            'manufacturer': 'Universal Robots',
        },
        'ur5': {
            'name': 'Universal Robots UR5',
            'dof': 6,
            'type': 'Collaborative',
            'description': 'Popular cobot, 5kg payload, 850mm reach',
            'manufacturer': 'Universal Robots',
        },
        'ur10': {
            'name': 'Universal Robots UR10',
            'dof': 6,
            'type': 'Collaborative',
            'description': 'Heavy-duty cobot, 10kg payload, 1300mm reach',
            'manufacturer': 'Universal Robots',
        },
        'denso_vp6242m': {
            'name': 'Denso VP-6242M',
            'dof': 6,
            'type': 'Industrial',
            'description': 'High-speed 6-axis robot, 2kg payload',
            'manufacturer': 'Denso',
        },
        'abb_irb120': {
            'name': 'ABB IRB 120',
            'dof': 6,
            'type': 'Industrial',
            'description': 'Compact robot, 3kg payload, 580mm reach',
            'manufacturer': 'ABB',
        },
        'kuka_kr5': {
            'name': 'KUKA KR 5',
            'dof': 6,
            'type': 'Industrial',
            'description': 'Small payload robot, 5kg payload',
            'manufacturer': 'KUKA',
        },
        'puma560': {
            'name': 'PUMA 560',
            'dof': 6,
            'type': 'Industrial',
            'description': 'Classic 6-DOF industrial robot',
            'manufacturer': 'Unimation',
        },
        'stanford': {
            'name': 'Stanford Arm',
            'dof': 6,
            'type': 'Research',
            'description': 'Classic research robot with spherical wrist',
            'manufacturer': 'Stanford',
        },
        'scara': {
            'name': 'SCARA Robot',
            'dof': 4,
            'type': 'Industrial',
            'description': 'Selective Compliance Assembly Robot Arm',
            'manufacturer': 'Generic',
        },
    }

    robot_name_lower = robot_name.lower()

    # Handle aliases
    aliases = {
        '2dof_planar': '2dof',
        '3dof_planar': '3dof',
        'denso': 'denso_vp6242m',
        'vp6242m': 'denso_vp6242m',
        'irb120': 'abb_irb120',
        'kr5': 'kuka_kr5',
        'puma': 'puma560',
        'stanford_arm': 'stanford',
    }

    if robot_name_lower in aliases:
        robot_name_lower = aliases[robot_name_lower]

    return info.get(robot_name_lower, {
        'name': robot_name,
        'dof': 6,
        'type': 'Unknown',
        'description': 'Custom robot',
        'manufacturer': 'Unknown',
    })


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    print("DH Parameters Module - Example Usage\n")

    # Example 1: Create a 2-DOF planar robot
    print("Example 1: 2-DOF Planar Robot")
    robot_2dof = create_2dof_planar()
    robot_2dof.print_table()

    # Example 2: Apply joint values
    print("\nExample 2: 2-DOF Robot with Joint Values")
    joint_values = [45, 30]  # degrees
    robot_2dof.print_table(joint_values)

    # Example 3: PUMA 560
    print("\nExample 3: PUMA 560 Robot")
    puma = create_puma560()
    puma.print_table()

    # Example 4: Custom robot
    print("\nExample 4: Custom 4-DOF Robot")
    custom = create_custom_robot(
        link_lengths=[1.0, 0.8, 0.6, 0.4],
        link_twists=[0, 0, 0, 90],
        name="Custom 4-DOF"
    )
    custom.print_table()

    # Example 5: Save and load
    print("\nExample 5: Save to file")
    robot_2dof.save_to_file("robot_2dof.json")
    print("Saved to robot_2dof.json")

    loaded_robot = DHTable.load_from_file("robot_2dof.json")
    print(f"Loaded: {loaded_robot}")
