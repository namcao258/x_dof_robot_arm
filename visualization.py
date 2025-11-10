"""
Visualization Module

This module provides 3D visualization capabilities for robot manipulators,
including static plots, animations, workspace visualization, and trajectory display.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D
from typing import List, Optional, Union, Tuple
import config
import utils
from d_h_table import DHTable
from fk import ForwardKinematics
from trajectory_planning import Trajectory


class RobotVisualizer:
    """
    3D Visualizer for robot manipulators

    Provides methods to plot robot configurations, animate trajectories,
    and visualize workspaces.
    """

    def __init__(self, dh_table: DHTable, fk_solver: Optional[ForwardKinematics] = None):
        """
        Initialize robot visualizer

        Args:
            dh_table: DH parameters table
            fk_solver: Forward kinematics solver
        """
        self.dh_table = dh_table
        self.dof = dh_table.dof
        self.fk = fk_solver if fk_solver else ForwardKinematics(dh_table)

        # Visualization settings
        self.colors = config.COLORS
        self.show_frames = config.SHOW_FRAMES
        self.figure_size = config.FIGURE_SIZE

        # Calculate and store fixed workspace limits
        self._compute_fixed_workspace_limits()

    def plot_robot(self, joint_values: Union[List[float], np.ndarray],
                   ax: Optional[plt.Axes] = None,
                   show_frames: bool = None,
                   show_labels: bool = True,
                   title: str = None) -> plt.Axes:
        """
        Plot robot in 3D at given configuration

        Args:
            joint_values: Joint angles/positions
            ax: Matplotlib 3D axis (creates new if None)
            show_frames: Show coordinate frames for each link
            show_labels: Show joint labels
            title: Plot title

        Returns:
            Matplotlib 3D axis
        """
        if ax is None:
            fig = plt.figure(figsize=self.figure_size)
            ax = fig.add_subplot(111, projection='3d')

        if show_frames is None:
            show_frames = self.show_frames

        # Get link positions
        link_positions = self.fk.get_link_positions(joint_values)

        # Plot links
        for i in range(len(link_positions) - 1):
            p1 = link_positions[i]
            p2 = link_positions[i + 1]

            # Draw link
            ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                   'o-', color=self.colors['link'], linewidth=3, markersize=8,
                   label='Links' if i == 0 else '')

        # Plot joints
        for i, pos in enumerate(link_positions[:-1]):
            ax.scatter(pos[0], pos[1], pos[2], color=self.colors['joint'],
                      s=100, marker='o', edgecolors='black', linewidth=2,
                      label='Joints' if i == 0 else '', zorder=5)

            if show_labels:
                # Label Base for first position, J1, J2, ... for joints
                label_text = 'Base' if i == 0 else f'J{i}'
                ax.text(pos[0], pos[1], pos[2], f'  {label_text}', fontsize=9)

        # Plot end-effector
        ee_pos = link_positions[-1]
        ax.scatter(ee_pos[0], ee_pos[1], ee_pos[2],
                  color=self.colors['end_effector'], s=150, marker='*',
                  edgecolors='black', linewidth=2, label='End-Effector', zorder=5)

        if show_labels:
            ax.text(ee_pos[0], ee_pos[1], ee_pos[2], '  EE', fontsize=9, fontweight='bold')

        # Plot coordinate frames
        if show_frames:
            link_transforms = self.fk.get_link_transforms(joint_values)

            # Draw base frame
            base_label = "Base"
            self._draw_frame(ax, self.dh_table.base_transform, scale=0.15, label=base_label)

            # Draw link frames (J1, J2, ...)
            for i, T in enumerate(link_transforms):
                frame_label = f"J{i+1}"
                self._draw_frame(ax, T, scale=0.15, label=frame_label)

        # Set labels and title
        ax.set_xlabel('X (m)', fontsize=10)
        ax.set_ylabel('Y (m)', fontsize=10)
        ax.set_zlabel('Z (m)', fontsize=10)

        if title:
            ax.set_title(title, fontsize=12, fontweight='bold')
        else:
            ax.set_title(f'{self.dh_table.name} - Configuration', fontsize=12, fontweight='bold')

        # Set equal aspect ratio
        self._set_axes_equal(ax, link_positions)

        # Grid
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right')

        return ax

    def plot_trajectory(self, trajectory: Trajectory,
                       show_path: bool = True,
                       show_robot: bool = True,
                       num_robots: int = 5,
                       title: str = None) -> plt.Figure:
        """
        Plot trajectory with multiple robot configurations

        Args:
            trajectory: Trajectory object
            show_path: Show end-effector path
            show_robot: Show robot at intermediate configurations
            num_robots: Number of robot configurations to show
            title: Plot title

        Returns:
            Matplotlib figure
        """
        fig = plt.figure(figsize=self.figure_size)
        ax = fig.add_subplot(111, projection='3d')

        # Plot end-effector trajectory
        if show_path:
            ee_positions = []
            for joints in trajectory.positions:
                ee_pos = self.fk.get_position(joints)
                ee_positions.append(ee_pos)

            ee_positions = np.array(ee_positions)
            ax.plot(ee_positions[:, 0], ee_positions[:, 1], ee_positions[:, 2],
                   color=self.colors['trajectory'], linewidth=2, alpha=0.7,
                   label='End-Effector Path')

            # Mark start and end
            ax.scatter(*ee_positions[0], color='green', s=200, marker='o',
                      edgecolors='black', linewidth=2, label='Start', zorder=10)
            ax.scatter(*ee_positions[-1], color='red', s=200, marker='s',
                      edgecolors='black', linewidth=2, label='Goal', zorder=10)

        # Plot robot at intermediate configurations
        if show_robot:
            indices = np.linspace(0, len(trajectory) - 1, num_robots, dtype=int)

            for idx in indices:
                joints = trajectory.positions[idx]
                link_positions = self.fk.get_link_positions(joints)

                # Draw links with fading alpha
                alpha = 0.3 + 0.4 * (idx / (len(trajectory) - 1))
                for i in range(len(link_positions) - 1):
                    p1 = link_positions[i]
                    p2 = link_positions[i + 1]
                    ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                           'o-', color=self.colors['link'], linewidth=2,
                           markersize=5, alpha=alpha)

        # Set labels and title
        ax.set_xlabel('X (m)', fontsize=10)
        ax.set_ylabel('Y (m)', fontsize=10)
        ax.set_zlabel('Z (m)', fontsize=10)

        if title:
            ax.set_title(title, fontsize=12, fontweight='bold')
        else:
            ax.set_title(f'{self.dh_table.name} - Trajectory', fontsize=12, fontweight='bold')

        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right')

        # Set equal aspect ratio
        if show_path:
            all_positions = ee_positions.tolist()
            self._set_axes_equal(ax, all_positions)

        return fig

    def animate_trajectory(self, trajectory: Trajectory,
                          interval: int = 50,
                          repeat: bool = True,
                          save_path: Optional[str] = None) -> FuncAnimation:
        """
        Animate robot following trajectory

        Args:
            trajectory: Trajectory object
            interval: Time between frames (milliseconds)
            repeat: Whether to repeat animation
            save_path: Path to save animation (e.g., 'animation.gif')

        Returns:
            FuncAnimation object
        """
        fig = plt.figure(figsize=self.figure_size)
        ax = fig.add_subplot(111, projection='3d')

        # Pre-compute all link positions
        all_link_positions = []
        for joints in trajectory.positions:
            positions = self.fk.get_link_positions(joints)
            all_link_positions.append(positions)

        # Set up plot limits
        all_positions_flat = [pos for link_pos in all_link_positions for pos in link_pos]
        self._set_axes_equal(ax, all_positions_flat)

        # Initialize plot elements
        link_lines = []
        joint_points = []
        ee_point = None
        trajectory_line = None
        ee_trail = []

        def init():
            nonlocal link_lines, joint_points, ee_point, trajectory_line

            # Create line objects for links
            for i in range(self.dof):
                line, = ax.plot([], [], [], 'o-', color=self.colors['link'],
                              linewidth=3, markersize=8)
                link_lines.append(line)

            # Create scatter objects for joints
            for i in range(self.dof):
                point = ax.scatter([], [], [], color=self.colors['joint'],
                                 s=100, marker='o', edgecolors='black', linewidth=2)
                joint_points.append(point)

            # End-effector
            ee_point = ax.scatter([], [], [], color=self.colors['end_effector'],
                                s=150, marker='*', edgecolors='black', linewidth=2)

            # Trajectory trail
            trajectory_line, = ax.plot([], [], [], color=self.colors['trajectory'],
                                      linewidth=2, alpha=0.5)

            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_zlabel('Z (m)')
            ax.set_title(f'{self.dh_table.name} - Animation')
            ax.grid(True, alpha=0.3)

            return link_lines + joint_points + [ee_point, trajectory_line]

        def update(frame):
            nonlocal ee_trail

            link_positions = all_link_positions[frame]

            # Update links
            for i in range(len(link_positions) - 1):
                p1 = link_positions[i]
                p2 = link_positions[i + 1]
                link_lines[i].set_data([p1[0], p2[0]], [p1[1], p2[1]])
                link_lines[i].set_3d_properties([p1[2], p2[2]])

            # Update joints
            for i in range(len(link_positions) - 1):
                pos = link_positions[i]
                joint_points[i]._offsets3d = ([pos[0]], [pos[1]], [pos[2]])

            # Update end-effector
            ee_pos = link_positions[-1]
            ee_point._offsets3d = ([ee_pos[0]], [ee_pos[1]], [ee_pos[2]])

            # Update trajectory trail
            ee_trail.append(ee_pos)
            if len(ee_trail) > 1:
                trail_array = np.array(ee_trail)
                trajectory_line.set_data(trail_array[:, 0], trail_array[:, 1])
                trajectory_line.set_3d_properties(trail_array[:, 2])

            ax.set_title(f'{self.dh_table.name} - Frame {frame}/{len(trajectory)}')

            return link_lines + joint_points + [ee_point, trajectory_line]

        anim = FuncAnimation(fig, update, init_func=init,
                           frames=len(trajectory), interval=interval,
                           repeat=repeat, blit=False)

        if save_path:
            print(f"Saving animation to {save_path}...")
            anim.save(save_path, writer='pillow', fps=1000//interval)
            print("Animation saved!")

        return anim

    def plot_workspace(self, num_samples: int = 5000,
                      joint_limits: Optional[List[Tuple[float, float]]] = None,
                      plot_type: str = '3d') -> plt.Figure:
        """
        Plot robot workspace

        Args:
            num_samples: Number of random samples
            joint_limits: Joint limits
            plot_type: '3d' or '2d'

        Returns:
            Matplotlib figure
        """
        if joint_limits is None:
            joint_limits = config.DefaultRobotConfig.JOINT_LIMITS[:self.dof]

        # Sample random configurations
        positions = []
        for _ in range(num_samples):
            q = np.array([np.random.uniform(low, high) for low, high in joint_limits])
            pos = self.fk.get_position(q)
            positions.append(pos)

        positions = np.array(positions)

        if plot_type == '3d':
            fig = plt.figure(figsize=self.figure_size)
            ax = fig.add_subplot(111, projection='3d')

            ax.scatter(positions[:, 0], positions[:, 1], positions[:, 2],
                      c=positions[:, 2], cmap='viridis', alpha=0.3, s=1)

            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_zlabel('Z (m)')
            ax.set_title(f'{self.dh_table.name} - Workspace (3D)')

        else:  # 2d
            fig, axes = plt.subplots(1, 3, figsize=(15, 4))

            # XY plane
            axes[0].scatter(positions[:, 0], positions[:, 1], alpha=0.3, s=1)
            axes[0].set_xlabel('X (m)')
            axes[0].set_ylabel('Y (m)')
            axes[0].set_title('XY Plane')
            axes[0].grid(True, alpha=0.3)
            axes[0].axis('equal')

            # XZ plane
            axes[1].scatter(positions[:, 0], positions[:, 2], alpha=0.3, s=1)
            axes[1].set_xlabel('X (m)')
            axes[1].set_ylabel('Z (m)')
            axes[1].set_title('XZ Plane')
            axes[1].grid(True, alpha=0.3)
            axes[1].axis('equal')

            # YZ plane
            axes[2].scatter(positions[:, 1], positions[:, 2], alpha=0.3, s=1)
            axes[2].set_xlabel('Y (m)')
            axes[2].set_ylabel('Z (m)')
            axes[2].set_title('YZ Plane')
            axes[2].grid(True, alpha=0.3)
            axes[2].axis('equal')

            fig.suptitle(f'{self.dh_table.name} - Workspace (2D Projections)',
                        fontsize=14, fontweight='bold')

        plt.tight_layout()
        return fig

    def compare_configurations(self, configs: List[np.ndarray],
                              labels: Optional[List[str]] = None,
                              title: str = None) -> plt.Figure:
        """
        Compare multiple configurations side by side

        Args:
            configs: List of joint configurations
            labels: Labels for each configuration
            title: Overall title

        Returns:
            Matplotlib figure
        """
        n = len(configs)
        cols = min(n, 3)
        rows = (n + cols - 1) // cols

        fig = plt.figure(figsize=(6 * cols, 6 * rows))

        if title:
            fig.suptitle(title, fontsize=16, fontweight='bold')

        for i, config in enumerate(configs):
            ax = fig.add_subplot(rows, cols, i + 1, projection='3d')

            label = labels[i] if labels and i < len(labels) else f'Config {i + 1}'
            self.plot_robot(config, ax=ax, show_frames=False, title=label)

        plt.tight_layout()
        return fig

    def _draw_frame(self, ax: plt.Axes, T: np.ndarray, scale: float = 0.1, label: str = None):
        """
        Draw coordinate frame at transformation T

        Args:
            ax: Matplotlib 3D axis
            T: 4x4 transformation matrix
            scale: Scale of frame axes
            label: Optional label for the frame (e.g., "Base", "J1", "J2")
        """
        origin = utils.extract_position(T)
        R = utils.extract_rotation(T)

        # X-axis (red)
        x_axis = origin + scale * R[:, 0]
        ax.plot([origin[0], x_axis[0]], [origin[1], x_axis[1]], [origin[2], x_axis[2]],
               color=self.colors['frame_x'], linewidth=2, alpha=0.7)

        # Y-axis (green)
        y_axis = origin + scale * R[:, 1]
        ax.plot([origin[0], y_axis[0]], [origin[1], y_axis[1]], [origin[2], y_axis[2]],
               color=self.colors['frame_y'], linewidth=2, alpha=0.7)

        # Z-axis (blue)
        z_axis = origin + scale * R[:, 2]
        ax.plot([origin[0], z_axis[0]], [origin[1], z_axis[1]], [origin[2], z_axis[2]],
               color=self.colors['frame_z'], linewidth=2, alpha=0.7)

        # Add frame label if provided
        if label:
            # Place label slightly offset from origin
            offset = scale * 0.3
            ax.text(origin[0] + offset, origin[1] + offset, origin[2] + offset,
                   f'{label}', fontsize=8, fontweight='bold',
                   bbox=dict(boxstyle='round,pad=0.3', facecolor='white', alpha=0.7, edgecolor='gray'))

    def _compute_fixed_workspace_limits(self, num_samples: int = 500):
        """
        Compute fixed workspace limits by sampling robot configurations
        This is done once during initialization to ensure consistent visualization

        Args:
            num_samples: Number of random configurations to sample
        """
        print(f"Computing workspace limits for {self.dh_table.name}...")

        # Sample random joint configurations
        max_positions = []

        for _ in range(num_samples):
            # Generate random joint values within reasonable limits
            random_joints = []
            for i, param in enumerate(self.dh_table.dh_params):
                if param.joint_type == 'revolute':
                    # Sample full rotation range
                    random_joints.append(np.random.uniform(-180, 180))
                else:  # prismatic
                    # Sample reasonable prismatic range
                    random_joints.append(np.random.uniform(-0.5, 0.5))

            # Get all link positions for this configuration
            try:
                link_positions = self.fk.get_link_positions(np.array(random_joints))
                max_positions.extend(link_positions)
            except:
                continue

        if not max_positions:
            # Fallback to default if sampling failed
            self.fixed_xlim = (-2.0, 2.0)
            self.fixed_ylim = (-2.0, 2.0)
            self.fixed_zlim = (-0.5, 3.0)
            self.fixed_workspace_size = 2.0
            return

        max_positions = np.array(max_positions)

        # Calculate maximum reach from origin
        max_reach = np.max([
            np.abs(max_positions[:, 0]).max(),
            np.abs(max_positions[:, 1]).max(),
            np.abs(max_positions[:, 2]).max()
        ])

        # Add margin (20% extra space)
        workspace_size = max_reach * 1.2

        # Ensure minimum size
        if workspace_size < 0.5:
            workspace_size = 2.0

        # Store fixed limits centered at origin
        self.fixed_xlim = (-workspace_size, workspace_size)
        self.fixed_ylim = (-workspace_size, workspace_size)

        # Z-axis: usually workspace is above ground
        z_min = min(max_positions[:, 2].min(), 0) - workspace_size * 0.1
        z_max = max(max_positions[:, 2].max(), workspace_size * 0.8)
        self.fixed_zlim = (z_min, z_max)

        # Store workspace size for ground plane
        self.fixed_workspace_size = workspace_size

        print(f"  X limits: [{self.fixed_xlim[0]:.3f}, {self.fixed_xlim[1]:.3f}]")
        print(f"  Y limits: [{self.fixed_ylim[0]:.3f}, {self.fixed_ylim[1]:.3f}]")
        print(f"  Z limits: [{self.fixed_zlim[0]:.3f}, {self.fixed_zlim[1]:.3f}]")
        print(f"  Workspace size: {workspace_size:.3f} m")

    def _draw_ground_plane(self, ax: plt.Axes, size: float):
        """Draw ground plane at z=0 to show base reference"""
        # Create a subtle grid at z=0
        grid_size = size * 1.5
        grid_step = grid_size / 10

        # Draw grid lines
        for i in np.arange(-grid_size, grid_size + grid_step, grid_step):
            # Lines parallel to X-axis
            ax.plot([i, i], [-grid_size, grid_size], [0, 0],
                   color=self.colors['grid'], linewidth=0.5, alpha=0.3)
            # Lines parallel to Y-axis
            ax.plot([-grid_size, grid_size], [i, i], [0, 0],
                   color=self.colors['grid'], linewidth=0.5, alpha=0.3)

        # Draw main axes at origin (thicker)
        ax.plot([-grid_size, grid_size], [0, 0], [0, 0],
               color='red', linewidth=1, alpha=0.5, linestyle='--')
        ax.plot([0, 0], [-grid_size, grid_size], [0, 0],
               color='green', linewidth=1, alpha=0.5, linestyle='--')

        # Draw base coordinate frame (larger)
        scale = size * 0.15
        ax.plot([0, scale], [0, 0], [0, 0], color='red', linewidth=3, label='Base X')
        ax.plot([0, 0], [0, scale], [0, 0], color='green', linewidth=3, label='Base Y')
        ax.plot([0, 0], [0, 0], [0, scale], color='blue', linewidth=3, label='Base Z')

        # Add origin marker
        ax.scatter([0], [0], [0], color='black', s=100, marker='o', zorder=10)

    def _set_axes_equal(self, ax: plt.Axes, positions: List[np.ndarray]):
        """
        Set fixed workspace limits for consistent visualization
        Uses pre-computed limits from initialization - no dynamic rescaling
        """
        # Apply pre-computed fixed limits
        ax.set_xlim(self.fixed_xlim)
        ax.set_ylim(self.fixed_ylim)
        ax.set_zlim(self.fixed_zlim)

        # Draw ground plane at z=0 with fixed workspace size
        self._draw_ground_plane(ax, self.fixed_workspace_size)

    def __repr__(self) -> str:
        return f"RobotVisualizer(robot='{self.dh_table.name}', dof={self.dof})"


# ============================================================================
# CONVENIENCE FUNCTIONS
# ============================================================================

def plot_robot(dh_table: DHTable, joint_values: Union[List[float], np.ndarray],
              show_frames: bool = True) -> plt.Figure:
    """
    Quick plot of robot configuration

    Args:
        dh_table: DH parameters table
        joint_values: Joint configuration
        show_frames: Show coordinate frames

    Returns:
        Matplotlib figure
    """
    viz = RobotVisualizer(dh_table)
    fig = plt.figure(figsize=config.FIGURE_SIZE)
    ax = fig.add_subplot(111, projection='3d')
    viz.plot_robot(joint_values, ax=ax, show_frames=show_frames)
    return fig


def animate_robot(dh_table: DHTable, trajectory: Trajectory) -> FuncAnimation:
    """
    Quick animation of robot trajectory

    Args:
        dh_table: DH parameters table
        trajectory: Trajectory object

    Returns:
        FuncAnimation object
    """
    viz = RobotVisualizer(dh_table)
    return viz.animate_trajectory(trajectory)


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    from d_h_table import create_2dof_planar, create_3dof_planar
    from trajectory_planning import TrajectoryPlanner

    print("=" * 70)
    print("Visualization Module - Example Usage")
    print("=" * 70)

    # Example 1: Plot single configuration
    print("\nExample 1: Plot Single Configuration")
    print("-" * 70)

    robot_2dof = create_2dof_planar()
    viz_2dof = RobotVisualizer(robot_2dof)

    joints = [45, 30]
    fig1 = plot_robot(robot_2dof, joints, show_frames=True)
    plt.show()

    # Example 2: Compare configurations
    print("\nExample 2: Compare Multiple Configurations")
    print("-" * 70)

    configs = [
        np.array([0, 0]),
        np.array([45, 45]),
        np.array([90, -90]),
        np.array([-45, 90])
    ]

    fig2 = viz_2dof.compare_configurations(
        configs,
        labels=['Home', 'Config 1', 'Config 2', 'Config 3'],
        title='2-DOF Robot Configurations'
    )
    plt.show()

    # Example 3: Plot trajectory
    print("\nExample 3: Plot Trajectory")
    print("-" * 70)

    planner = TrajectoryPlanner(robot_2dof)
    waypoints = [
        np.array([0, 0]),
        np.array([45, 30]),
        np.array([90, 60]),
        np.array([45, 90])
    ]

    trajectory = planner.plan_joint_trajectory(waypoints, method='cubic', duration=4.0)
    fig3 = viz_2dof.plot_trajectory(trajectory, show_robot=True, num_robots=8)
    plt.show()

    # Example 4: Animate trajectory
    print("\nExample 4: Animate Trajectory")
    print("-" * 70)
    print("Creating animation... (close window to continue)")

    anim = viz_2dof.animate_trajectory(trajectory, interval=50, repeat=True)
    plt.show()

    # Example 5: Workspace visualization
    print("\nExample 5: Workspace Visualization")
    print("-" * 70)

    joint_limits = [(-180, 180), (-180, 180)]
    fig5 = viz_2dof.plot_workspace(num_samples=3000, joint_limits=joint_limits, plot_type='2d')
    plt.show()

    # Example 6: 3-DOF robot
    print("\nExample 6: 3-DOF Robot")
    print("-" * 70)

    robot_3dof = create_3dof_planar()
    viz_3dof = RobotVisualizer(robot_3dof)

    joints_3dof = [30, 45, -30]
    fig6 = plot_robot(robot_3dof, joints_3dof, show_frames=True)
    plt.show()

    print("\n" + "=" * 70)
    print("Visualization examples completed!")
    print("=" * 70)
