# -*- coding: utf-8 -*-
"""
Advanced Motor Selection GUI

Tich hop voi DH parameters va cau truc robot de tinh toan chinh xac
moment cho tung khop
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
from motor_selection import MotorSelector, LoadRequirement, MotorCalculator
from d_h_table import get_robot
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d import Axes3D
from visualization import RobotVisualizer
from fk import ForwardKinematics
from invk import InverseKinematics


class AdvancedMotorSelectionGUI:
    """Advanced GUI with robot structure integration"""

    def __init__(self, root):
        self.root = root
        self.root.title("Advanced Motor Selection - Custom Robots with Kinematics")
        self.root.geometry("1800x900")

        self.selector = MotorSelector()
        self.calculator = MotorCalculator()

        # Robot data
        self.robot = None
        self.link_masses = []
        self.link_cog_ratios = []  # Center of gravity position (0-1)

        # Kinematics solvers
        self.fk_solver = None
        self.ik_solver = None
        self.visualizer = None

        # Visualization
        self.figure = None
        self.canvas = None
        self.ax = None

        # Robot Control
        self.current_ee_position = np.array([0.0, 0.0, 0.0])
        self.control_step_size = 0.01  # meters
        self.control_joint_step = 5.0  # degrees

        self.create_widgets()

        # Initialize mode (preset by default, manual disabled)
        self.on_mode_changed()

    def create_widgets(self):
        """Create GUI widgets"""

        # Main container
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # Title
        title_label = ttk.Label(main_frame, text="Advanced Motor Selection - Custom Robot Analysis with Kinematics",
                               font=('Arial', 16, 'bold'))
        title_label.pack(pady=10)

        # Content area with 3 columns: Left (config), Middle (viz+kinematics), Right (results)
        content_frame = ttk.Frame(main_frame)
        content_frame.pack(fill=tk.BOTH, expand=True)

        # Left panel: Robot configuration (30% width)
        left_panel = ttk.Frame(content_frame, width=450)
        left_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=(0, 5))
        left_panel.pack_propagate(False)

        # Middle panel: Visualization and Kinematics (40% width)
        middle_panel = ttk.Frame(content_frame, width=600)
        middle_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        # Right panel: Results (30% width)
        right_panel = ttk.Frame(content_frame, width=450)
        right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=False, padx=(5, 0))
        right_panel.pack_propagate(False)

        self.create_left_panel(left_panel)
        self.create_middle_panel(middle_panel)
        self.create_right_panel(right_panel)

        # Status bar
        self.status_var = tk.StringVar(value="Ready - Select a preset robot or create manual robot")
        status_bar = ttk.Label(self.root, textvariable=self.status_var,
                              relief=tk.SUNKEN, anchor=tk.W)
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)

    def create_left_panel(self, parent):
        """Create left panel with robot configuration"""

        # Robot selection
        robot_frame = ttk.LabelFrame(parent, text="Robot Configuration", padding=10)
        robot_frame.pack(fill=tk.X, pady=5)

        # Mode selection
        ttk.Label(robot_frame, text="Input Mode:").grid(row=0, column=0, sticky=tk.W, padx=5)
        self.mode_var = tk.StringVar(value="preset")
        mode_frame = ttk.Frame(robot_frame)
        mode_frame.grid(row=0, column=1, columnspan=2, sticky=tk.W, padx=5)

        ttk.Radiobutton(mode_frame, text="Preset Robot", variable=self.mode_var,
                       value="preset", command=self.on_mode_changed).pack(side=tk.LEFT, padx=5)
        ttk.Radiobutton(mode_frame, text="Manual Input", variable=self.mode_var,
                       value="manual", command=self.on_mode_changed).pack(side=tk.LEFT, padx=5)

        # Preset selection (row 1)
        ttk.Label(robot_frame, text="Preset Robot:").grid(row=1, column=0, sticky=tk.W, padx=5)
        self.robot_var = tk.StringVar()
        # All available preset robots (educational, industrial, collaborative)
        preset_robots = [
            '2dof', '3dof', 'scara', 'stanford', 'puma560',  # Educational/Classic
            'ur3', 'ur5', 'ur10',  # Universal Robots
            'abb_irb120', 'kuka_kr5', 'denso_vp6242m'  # Industrial
        ]
        self.robot_combo = ttk.Combobox(robot_frame, textvariable=self.robot_var,
                                   values=preset_robots, state='readonly', width=25)
        self.robot_combo.grid(row=1, column=1, padx=5, pady=5)
        self.robot_combo.bind('<<ComboboxSelected>>', self.on_robot_selected)

        self.load_preset_btn = ttk.Button(robot_frame, text="Load Preset",
                                         command=self.load_preset_robot)
        self.load_preset_btn.grid(row=1, column=2, padx=5)

        # Manual DOF selection (row 2)
        ttk.Label(robot_frame, text="Number of DOF:").grid(row=2, column=0, sticky=tk.W, padx=5)
        self.dof_var = tk.IntVar(value=3)
        self.dof_spin = ttk.Spinbox(robot_frame, from_=1, to=10, textvariable=self.dof_var,
                                   width=10, command=self.on_dof_changed)
        self.dof_spin.grid(row=2, column=1, sticky=tk.W, padx=5, pady=5)

        self.create_manual_btn = ttk.Button(robot_frame, text="Create Manual Robot",
                                           command=self.create_manual_robot)
        self.create_manual_btn.grid(row=2, column=2, padx=5)

        # DH Convention selection (row 3)
        ttk.Label(robot_frame, text="DH Convention:").grid(row=3, column=0, sticky=tk.W, padx=5)
        self.dh_convention_var = tk.StringVar(value="standard")
        convention_combo = ttk.Combobox(robot_frame, textvariable=self.dh_convention_var,
                                       values=["standard", "modified"], state='readonly', width=10)
        convention_combo.grid(row=3, column=1, sticky=tk.W, padx=5, pady=5)
        ttk.Label(robot_frame, text="(UR5=modified)", font=('Arial', 8, 'italic')).grid(
            row=3, column=2, sticky=tk.W, padx=5)

        # Robot info
        self.robot_info_text = tk.Text(robot_frame, height=4, width=60, font=('Courier', 9))
        self.robot_info_text.grid(row=4, column=0, columnspan=3, padx=5, pady=5, sticky=tk.EW)

        # Link properties
        link_frame = ttk.LabelFrame(parent, text="Link Properties", padding=10)
        link_frame.pack(fill=tk.BOTH, expand=True, pady=5)

        # Canvas with both vertical and horizontal scrollbars for link properties
        canvas = tk.Canvas(link_frame, height=200)
        v_scrollbar = ttk.Scrollbar(link_frame, orient="vertical", command=canvas.yview)
        h_scrollbar = ttk.Scrollbar(link_frame, orient="horizontal", command=canvas.xview)
        self.link_props_frame = ttk.Frame(canvas)

        self.link_props_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=self.link_props_frame, anchor="nw")
        canvas.configure(yscrollcommand=v_scrollbar.set, xscrollcommand=h_scrollbar.set)

        canvas.grid(row=0, column=0, sticky="nsew")
        v_scrollbar.grid(row=0, column=1, sticky="ns")
        h_scrollbar.grid(row=1, column=0, sticky="ew")

        # Configure grid weights
        link_frame.grid_rowconfigure(0, weight=1)
        link_frame.grid_columnconfigure(0, weight=1)

        # Performance parameters
        perf_frame = ttk.LabelFrame(parent, text="Performance Parameters", padding=10)
        perf_frame.pack(fill=tk.X, pady=5)

        ttk.Label(perf_frame, text="Payload (kg):").grid(row=0, column=0, sticky=tk.W, padx=5)
        self.payload_var = tk.DoubleVar(value=2.0)
        ttk.Entry(perf_frame, textvariable=self.payload_var, width=12).grid(
            row=0, column=1, padx=5, pady=3)

        ttk.Label(perf_frame, text="Max Velocity (deg/s):").grid(row=1, column=0, sticky=tk.W, padx=5)
        self.max_vel_var = tk.DoubleVar(value=120)
        ttk.Entry(perf_frame, textvariable=self.max_vel_var, width=12).grid(
            row=1, column=1, padx=5, pady=3)

        ttk.Label(perf_frame, text="Max Accel (deg/s^2):").grid(row=2, column=0, sticky=tk.W, padx=5)
        self.max_accel_var = tk.DoubleVar(value=300)
        ttk.Entry(perf_frame, textvariable=self.max_accel_var, width=12).grid(
            row=2, column=1, padx=5, pady=3)

        ttk.Label(perf_frame, text="Safety Factor:").grid(row=0, column=2, sticky=tk.W, padx=5)
        self.safety_var = tk.DoubleVar(value=2.0)
        ttk.Entry(perf_frame, textvariable=self.safety_var, width=12).grid(
            row=0, column=3, padx=5, pady=3)

        ttk.Label(perf_frame, text="Duty Cycle:").grid(row=1, column=2, sticky=tk.W, padx=5)
        self.duty_var = tk.DoubleVar(value=0.7)
        ttk.Entry(perf_frame, textvariable=self.duty_var, width=12).grid(
            row=1, column=3, padx=5, pady=3)

        ttk.Label(perf_frame, text="Gear Ratio:").grid(row=2, column=2, sticky=tk.W, padx=5)
        self.gear_var = tk.DoubleVar(value=50.0)
        ttk.Entry(perf_frame, textvariable=self.gear_var, width=12).grid(
            row=2, column=3, padx=5, pady=3)

        # Buttons
        button_frame = ttk.Frame(parent)
        button_frame.pack(fill=tk.X, pady=10)

        ttk.Button(button_frame, text="Calculate All Joints",
                  command=self.calculate_all_joints).pack(side=tk.LEFT, padx=5)
        ttk.Button(button_frame, text="Export Report",
                  command=self.export_report).pack(side=tk.LEFT, padx=5)
        ttk.Button(button_frame, text="Clear",
                  command=self.clear_results).pack(side=tk.LEFT, padx=5)

        # Info button for motor placement explanation
        ttk.Button(button_frame, text="ℹ Motor Placement Info",
                  command=self.show_motor_placement_info).pack(side=tk.LEFT, padx=5)

    def create_middle_panel(self, parent):
        """Create middle panel with visualization and kinematics"""

        # Notebook for tabs
        notebook = ttk.Notebook(parent)
        notebook.pack(fill=tk.BOTH, expand=True)

        # Tab 1: Visualization + Robot Control (side by side)
        viz_control_tab = ttk.Frame(notebook)
        notebook.add(viz_control_tab, text="Visualization & Control")
        self.create_viz_control_tab(viz_control_tab)

        # Tab 2: Forward Kinematics
        fk_tab = ttk.Frame(notebook)
        notebook.add(fk_tab, text="Forward Kinematics")
        self.create_fk_tab(fk_tab)

        # Tab 3: Inverse Kinematics
        ik_tab = ttk.Frame(notebook)
        notebook.add(ik_tab, text="Inverse Kinematics")
        self.create_ik_tab(ik_tab)

    def create_viz_control_tab(self, parent):
        """Create combined visualization and control tab with horizontal split"""

        # Create PanedWindow for horizontal split
        paned = ttk.PanedWindow(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)

        # Left side: Visualization (60% width)
        viz_frame = ttk.Frame(paned)
        paned.add(viz_frame, weight=3)
        self.create_visualization_content(viz_frame)

        # Right side: Robot Control (40% width)
        control_frame = ttk.Frame(paned)
        paned.add(control_frame, weight=2)
        self.create_control_content(control_frame)

    def create_visualization_content(self, parent):
        """Create visualization content (was create_visualization_tab)"""

        # Control frame
        control_frame = ttk.Frame(parent)
        control_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Button(control_frame, text="Visualize Robot",
                  command=self.visualize_robot).pack(side=tk.LEFT, padx=5)
        ttk.Button(control_frame, text="Clear Plot",
                  command=self.clear_plot).pack(side=tk.LEFT, padx=5)

        ttk.Label(control_frame, text="Show Frames:").pack(side=tk.LEFT, padx=5)
        self.show_frames_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(control_frame, variable=self.show_frames_var).pack(side=tk.LEFT)

        # Matplotlib canvas
        self.figure = Figure(figsize=(6, 5), dpi=100)
        self.ax = self.figure.add_subplot(111, projection='3d')
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_zlabel('Z (m)')
        self.ax.set_title('Robot Visualization')
        self.ax.grid(True, alpha=0.3)

        self.canvas = FigureCanvasTkAgg(self.figure, parent)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Toolbar
        toolbar = NavigationToolbar2Tk(self.canvas, parent)
        toolbar.update()

    def create_control_content(self, parent):
        """Create robot control content (was create_control_tab)"""

        # Make parent scrollable
        canvas = tk.Canvas(parent)
        scrollbar = ttk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)

        scrollable_frame.bind(
            "<Configure>",
            lambda _e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Content inside scrollable frame
        ttk.Label(scrollable_frame, text="Robot Control",
                 font=('Arial', 12, 'bold')).pack(pady=5)

        # Current EE position display
        pos_display_frame = ttk.LabelFrame(scrollable_frame, text="Current EE Position", padding=5)
        pos_display_frame.pack(fill=tk.X, padx=5, pady=3)

        self.control_x_label = ttk.Label(pos_display_frame, text="X: 0.000 m", font=('Courier', 9))
        self.control_x_label.grid(row=0, column=0, padx=5, pady=2)

        self.control_y_label = ttk.Label(pos_display_frame, text="Y: 0.000 m", font=('Courier', 9))
        self.control_y_label.grid(row=0, column=1, padx=5, pady=2)

        self.control_z_label = ttk.Label(pos_display_frame, text="Z: 0.000 m", font=('Courier', 9))
        self.control_z_label.grid(row=0, column=2, padx=5, pady=2)

        # Control settings
        settings_frame = ttk.LabelFrame(scrollable_frame, text="Settings", padding=5)
        settings_frame.pack(fill=tk.X, padx=5, pady=3)

        ttk.Label(settings_frame, text="Step (m):").grid(row=0, column=0, padx=3, pady=2)
        self.step_size_var = tk.DoubleVar(value=0.01)
        ttk.Spinbox(settings_frame, textvariable=self.step_size_var,
                   from_=0.001, to=0.1, increment=0.005, width=8,
                   format="%.3f").grid(row=0, column=1, padx=3, pady=2)

        ttk.Label(settings_frame, text="Joint (°):").grid(row=0, column=2, padx=3, pady=2)
        self.joint_step_var = tk.DoubleVar(value=5.0)
        ttk.Spinbox(settings_frame, textvariable=self.joint_step_var,
                   from_=1.0, to=45.0, increment=5.0, width=8,
                   format="%.1f").grid(row=0, column=3, padx=3, pady=2)

        ttk.Button(settings_frame, text="Reset",
                  command=self.reset_to_home).grid(row=0, column=4, padx=5)

        # Cartesian control (compact)
        cartesian_frame = ttk.LabelFrame(scrollable_frame, text="Cartesian Control", padding=8)
        cartesian_frame.pack(fill=tk.X, padx=5, pady=3)

        # Compact arrow layout
        ttk.Button(cartesian_frame, text="↑ Z+", width=8,
                  command=lambda: self.move_ee_cartesian('z', 1)).grid(row=0, column=1, padx=2, pady=2)

        ttk.Button(cartesian_frame, text="← Y+", width=8,
                  command=lambda: self.move_ee_cartesian('y', 1)).grid(row=1, column=0, padx=2, pady=2)
        ttk.Label(cartesian_frame, text="EE", font=('Arial', 8, 'bold')).grid(row=1, column=1)
        ttk.Button(cartesian_frame, text="Y- →", width=8,
                  command=lambda: self.move_ee_cartesian('y', -1)).grid(row=1, column=2, padx=2, pady=2)

        ttk.Button(cartesian_frame, text="↓ Z-", width=8,
                  command=lambda: self.move_ee_cartesian('z', -1)).grid(row=2, column=1, padx=2, pady=2)

        ttk.Button(cartesian_frame, text="X- ▼", width=8,
                  command=lambda: self.move_ee_cartesian('x', -1)).grid(row=3, column=0, padx=2, pady=2)
        ttk.Button(cartesian_frame, text="X+ ▲", width=8,
                  command=lambda: self.move_ee_cartesian('x', 1)).grid(row=3, column=2, padx=2, pady=2)

        # Joint control
        joint_frame = ttk.LabelFrame(scrollable_frame, text="Joint Control", padding=8)
        joint_frame.pack(fill=tk.X, padx=5, pady=3)

        self.joint_control_frame = ttk.Frame(joint_frame)
        self.joint_control_frame.pack(fill=tk.BOTH, expand=True)
        self.joint_sliders = []

        # Status display (compact)
        status_frame = ttk.LabelFrame(scrollable_frame, text="Status", padding=5)
        status_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=3)

        self.control_status_text = scrolledtext.ScrolledText(status_frame, height=6, width=35,
                                                             font=('Courier', 8), wrap=tk.WORD)
        self.control_status_text.pack(fill=tk.BOTH, expand=True)
        self.control_status_text.insert(tk.END, "Load robot to start...\n")

    def create_fk_tab(self, parent):
        """Create Forward Kinematics tab with visualization"""

        # Instructions
        ttk.Label(parent, text="Forward Kinematics - Compute end-effector pose from joint angles",
                 font=('Arial', 10, 'bold')).pack(pady=5)

        # Joint inputs frame
        joint_frame = ttk.LabelFrame(parent, text="Joint Angles (degrees)", padding=10)
        joint_frame.pack(fill=tk.X, padx=10, pady=5)

        # We'll create joint entries dynamically when robot is loaded
        self.fk_joint_entries = []
        self.fk_joint_frame_container = joint_frame

        # Calculate button
        ttk.Button(parent, text="Calculate FK", command=self.calculate_fk).pack(pady=5)

        # Create horizontal paned window for results and visualization
        paned = ttk.PanedWindow(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)

        # Left side: Results text
        results_frame = ttk.LabelFrame(paned, text="FK Results", padding=10)
        paned.add(results_frame, weight=1)

        self.fk_results_text = scrolledtext.ScrolledText(results_frame, height=15, width=40,
                                                         font=('Courier', 9), wrap=tk.WORD)
        self.fk_results_text.pack(fill=tk.BOTH, expand=True)

        # Right side: 3D Visualization
        viz_frame = ttk.LabelFrame(paned, text="Robot Configuration", padding=5)
        paned.add(viz_frame, weight=1)

        # Create matplotlib figure for FK visualization
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from mpl_toolkits.mplot3d import Axes3D
        import matplotlib.pyplot as plt

        self.fk_fig = plt.Figure(figsize=(6, 6), dpi=80)
        self.fk_ax = self.fk_fig.add_subplot(111, projection='3d')
        self.fk_canvas = FigureCanvasTkAgg(self.fk_fig, master=viz_frame)
        self.fk_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Initial empty plot
        self.fk_ax.set_xlabel('X (m)')
        self.fk_ax.set_ylabel('Y (m)')
        self.fk_ax.set_zlabel('Z (m)')
        self.fk_ax.set_title('Forward Kinematics Result')

    def create_ik_tab(self, parent):
        """Create Inverse Kinematics tab"""

        # Instructions
        ttk.Label(parent, text="Inverse Kinematics - Compute joint angles from target position",
                 font=('Arial', 10, 'bold')).pack(pady=5)

        # Target position frame
        pos_frame = ttk.LabelFrame(parent, text="Target Position (meters)", padding=10)
        pos_frame.pack(fill=tk.X, padx=10, pady=5)

        ttk.Label(pos_frame, text="X:").grid(row=0, column=0, padx=5, pady=3)
        self.ik_x_var = tk.DoubleVar(value=0.5)
        ttk.Entry(pos_frame, textvariable=self.ik_x_var, width=12).grid(row=0, column=1, padx=5)

        ttk.Label(pos_frame, text="Y:").grid(row=0, column=2, padx=5, pady=3)
        self.ik_y_var = tk.DoubleVar(value=0.0)
        ttk.Entry(pos_frame, textvariable=self.ik_y_var, width=12).grid(row=0, column=3, padx=5)

        ttk.Label(pos_frame, text="Z:").grid(row=0, column=4, padx=5, pady=3)
        self.ik_z_var = tk.DoubleVar(value=0.3)
        ttk.Entry(pos_frame, textvariable=self.ik_z_var, width=12).grid(row=0, column=5, padx=5)

        # Target orientation frame (RPY - Roll, Pitch, Yaw in degrees)
        orient_frame = ttk.LabelFrame(parent, text="Target Orientation (degrees) - Optional", padding=10)
        orient_frame.pack(fill=tk.X, padx=10, pady=5)

        # Enable/disable orientation constraint
        self.ik_use_orientation_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(orient_frame, text="Use Orientation Constraint",
                       variable=self.ik_use_orientation_var,
                       command=self.toggle_orientation_inputs).grid(row=0, column=0, columnspan=6, pady=5, sticky='w')

        ttk.Label(orient_frame, text="Roll (X):").grid(row=1, column=0, padx=5, pady=3)
        self.ik_roll_var = tk.DoubleVar(value=0.0)
        self.ik_roll_entry = ttk.Entry(orient_frame, textvariable=self.ik_roll_var, width=12, state='disabled')
        self.ik_roll_entry.grid(row=1, column=1, padx=5)

        ttk.Label(orient_frame, text="Pitch (Y):").grid(row=1, column=2, padx=5, pady=3)
        self.ik_pitch_var = tk.DoubleVar(value=0.0)
        self.ik_pitch_entry = ttk.Entry(orient_frame, textvariable=self.ik_pitch_var, width=12, state='disabled')
        self.ik_pitch_entry.grid(row=1, column=3, padx=5)

        ttk.Label(orient_frame, text="Yaw (Z):").grid(row=1, column=4, padx=5, pady=3)
        self.ik_yaw_var = tk.DoubleVar(value=0.0)
        self.ik_yaw_entry = ttk.Entry(orient_frame, textvariable=self.ik_yaw_var, width=12, state='disabled')
        self.ik_yaw_entry.grid(row=1, column=5, padx=5)

        # Help text
        help_text = ttk.Label(orient_frame,
                             text="Roll/Pitch/Yaw (RPY): Rotation around X/Y/Z axes in degrees",
                             font=('Arial', 8), foreground='gray')
        help_text.grid(row=2, column=0, columnspan=6, pady=(5, 0))

        # Options frame
        opt_frame = ttk.LabelFrame(parent, text="IK Options", padding=10)
        opt_frame.pack(fill=tk.X, padx=10, pady=5)

        ttk.Label(opt_frame, text="Method:").grid(row=0, column=0, padx=5, pady=3)
        self.ik_method_var = tk.StringVar(value="numerical")
        ttk.Combobox(opt_frame, textvariable=self.ik_method_var,
                    values=["numerical", "optimization"], state='readonly', width=15).grid(
            row=0, column=1, padx=5)

        ttk.Label(opt_frame, text="Max Attempts:").grid(row=0, column=2, padx=5, pady=3)
        self.ik_attempts_var = tk.IntVar(value=5)
        ttk.Spinbox(opt_frame, textvariable=self.ik_attempts_var,
                   from_=1, to=20, width=8).grid(row=0, column=3, padx=5)

        # Calculate button
        ttk.Button(parent, text="Calculate IK", command=self.calculate_ik).pack(pady=5)

        # Create horizontal paned window for results and visualization
        paned = ttk.PanedWindow(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)

        # Left side: Results text
        results_frame = ttk.LabelFrame(paned, text="IK Results", padding=10)
        paned.add(results_frame, weight=1)

        self.ik_results_text = scrolledtext.ScrolledText(results_frame, height=15, width=40,
                                                         font=('Courier', 9), wrap=tk.WORD)
        self.ik_results_text.pack(fill=tk.BOTH, expand=True)

        # Right side: 3D Visualization
        viz_frame = ttk.LabelFrame(paned, text="Solution Configuration", padding=5)
        paned.add(viz_frame, weight=1)

        # Create matplotlib figure for IK visualization
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        import matplotlib.pyplot as plt

        self.ik_fig = plt.Figure(figsize=(6, 6), dpi=80)
        self.ik_ax = self.ik_fig.add_subplot(111, projection='3d')
        self.ik_canvas = FigureCanvasTkAgg(self.ik_fig, master=viz_frame)
        self.ik_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Initial empty plot
        self.ik_ax.set_xlabel('X (m)')
        self.ik_ax.set_ylabel('Y (m)')
        self.ik_ax.set_zlabel('Z (m)')
        self.ik_ax.set_title('Inverse Kinematics Solution')

    def create_right_panel(self, parent):
        """Create right panel with results"""

        results_frame = ttk.LabelFrame(parent, text="Motor Selection Results", padding=10)
        results_frame.pack(fill=tk.BOTH, expand=True)

        # Results text area
        self.results_text = scrolledtext.ScrolledText(results_frame, width=70, height=40,
                                                      font=('Courier', 9))
        self.results_text.pack(fill=tk.BOTH, expand=True)

    def on_robot_selected(self, event=None):
        """Robot selected from dropdown"""
        self.load_preset_robot()

    def load_preset_robot(self):
        """Load preset robot"""
        robot_name = self.robot_var.get()
        if not robot_name:
            messagebox.showwarning("Warning", "Please select a robot")
            return

        try:
            self.robot = get_robot(robot_name)

            # Initialize kinematics solvers
            self.initialize_kinematics_solvers()

            # Display robot info
            self.robot_info_text.delete(1.0, tk.END)
            self.robot_info_text.insert(tk.END, f"Robot: {self.robot.name}\n")
            self.robot_info_text.insert(tk.END, f"DOF: {self.robot.dof}\n")
            self.robot_info_text.insert(tk.END, f"Convention: {self.robot.convention.upper()}\n")

            # Calculate total link length
            total_length = sum([param.a for param in self.robot.dh_params])
            self.robot_info_text.insert(tk.END, f"Total reach: {total_length:.3f} m\n")

            # Create link property inputs
            self.create_link_property_inputs()

            # Create FK joint inputs
            self.create_fk_joint_inputs()

            # Create control sliders
            self.create_joint_control_sliders()
            self.update_ee_position_display()

            # Update control tab status
            self.control_status_text.delete(1.0, tk.END)
            self.control_status_text.insert(tk.END, f"✓ Robot loaded: {self.robot.name} ({self.robot.dof} DOF)\n")
            self.control_status_text.insert(tk.END, "Use arrow buttons or sliders to control the robot.\n")

            self.status_var.set(f"Loaded: {self.robot.name} ({self.robot.dof} DOF)")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to load robot: {e}")

    def on_mode_changed(self):
        """Handle mode change between preset and manual"""
        mode = self.mode_var.get()

        if mode == "preset":
            # Enable preset controls
            self.robot_combo.config(state='readonly')
            self.load_preset_btn.config(state='normal')
            # Disable manual controls
            self.dof_spin.config(state='disabled')
            self.create_manual_btn.config(state='disabled')
            # Clear link properties
            for widget in self.link_props_frame.winfo_children():
                widget.destroy()
            self.robot_info_text.delete(1.0, tk.END)
            self.status_var.set("Preset mode - Select a custom robot")
        else:
            # Disable preset controls
            self.robot_combo.config(state='disabled')
            self.load_preset_btn.config(state='disabled')
            # Enable manual controls
            self.dof_spin.config(state='normal')
            self.create_manual_btn.config(state='normal')
            # Show DH table immediately
            self.show_manual_dh_table()
            self.status_var.set("Manual mode - Fill in DH parameters and click Create")

    def on_dof_changed(self):
        """DOF spinbox changed - show DH table immediately"""
        if self.mode_var.get() == "manual":
            # Show empty DH table for user to fill in
            self.show_manual_dh_table()

    def show_manual_dh_table(self):
        """Show manual DH parameter input table without creating robot yet"""
        dof = self.dof_var.get()

        if dof < 1 or dof > 10:
            return

        # Clear existing widgets
        for widget in self.link_props_frame.winfo_children():
            widget.destroy()

        self.link_masses = []
        self.link_cog_ratios = []
        self.dh_theta_vars = []
        self.dh_d_vars = []
        self.dh_a_vars = []
        self.dh_alpha_vars = []
        self.dh_joint_types = []

        # Header
        headers = ["Link", "θ (deg)", "d (m)", "a (m)", "α (deg)",
                  "Joint Type", "Mass (kg)", "CoG Ratio"]
        for col, header in enumerate(headers):
            ttk.Label(self.link_props_frame, text=header,
                     font=('Arial', 9, 'bold')).grid(row=0, column=col, padx=5, pady=5)

        # Create rows for each link with default values
        for i in range(dof):
            col = 0

            # Link number
            ttk.Label(self.link_props_frame, text=f"{i+1}").grid(
                row=i+1, column=col, padx=5, pady=2)
            col += 1

            # DH parameters with default values
            theta_var = tk.DoubleVar(value=0.0)
            ttk.Entry(self.link_props_frame, textvariable=theta_var, width=8).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.dh_theta_vars.append(theta_var)
            col += 1

            d_var = tk.DoubleVar(value=0.0)
            ttk.Entry(self.link_props_frame, textvariable=d_var, width=8).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.dh_d_vars.append(d_var)
            col += 1

            a_var = tk.DoubleVar(value=0.3)
            ttk.Entry(self.link_props_frame, textvariable=a_var, width=8).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.dh_a_vars.append(a_var)
            col += 1

            alpha_var = tk.DoubleVar(value=0.0)
            ttk.Entry(self.link_props_frame, textvariable=alpha_var, width=8).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.dh_alpha_vars.append(alpha_var)
            col += 1

            # Joint type dropdown
            joint_type_var = tk.StringVar(value="revolute")
            type_combo = ttk.Combobox(self.link_props_frame, textvariable=joint_type_var,
                                     values=["revolute", "prismatic"], state='readonly', width=10)
            type_combo.grid(row=i+1, column=col, padx=5, pady=2)
            self.dh_joint_types.append(joint_type_var)
            col += 1

            # Mass (estimated from link length)
            estimated_mass = 0.3 * 0.5  # a * density_factor
            mass_var = tk.DoubleVar(value=round(estimated_mass, 2))
            ttk.Entry(self.link_props_frame, textvariable=mass_var, width=10).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.link_masses.append(mass_var)
            col += 1

            # CoG ratio (0.5 = center)
            cog_var = tk.DoubleVar(value=0.5)
            ttk.Entry(self.link_props_frame, textvariable=cog_var, width=10).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.link_cog_ratios.append(cog_var)

        # Update info
        self.robot_info_text.delete(1.0, tk.END)
        self.robot_info_text.insert(tk.END, f"Manual Mode: {dof} DOF\n")
        self.robot_info_text.insert(tk.END, f"Fill in DH parameters above\n")
        self.robot_info_text.insert(tk.END, f"Then click 'Create Manual Robot'\n")

        self.status_var.set(f"Manual mode - {dof} DOF - Fill in DH parameters, then click Create")

    def create_manual_robot(self):
        """Create manual robot from user-filled DH parameters"""
        try:
            from d_h_table import DHTable, DHParameter

            dof = self.dof_var.get()

            if dof < 1 or dof > 10:
                messagebox.showwarning("Warning", "DOF must be between 1 and 10")
                return

            # Check if DH table has been shown
            if not hasattr(self, 'dh_theta_vars') or len(self.dh_theta_vars) != dof:
                messagebox.showwarning("Warning", "Please adjust DOF first to show DH parameter table")
                return

            # Create DH table from user inputs
            dh_params = []
            for i in range(dof):
                dh_params.append(DHParameter(
                    theta=self.dh_theta_vars[i].get(),
                    d=self.dh_d_vars[i].get(),
                    a=self.dh_a_vars[i].get(),
                    alpha=self.dh_alpha_vars[i].get(),
                    joint_type=self.dh_joint_types[i].get()
                ))

            # Get selected convention
            convention = self.dh_convention_var.get()

            self.robot = DHTable(
                dh_params=dh_params,
                convention=convention,
                name=f"Custom {dof}DOF ({convention})"
            )

            # Initialize kinematics solvers
            self.initialize_kinematics_solvers()

            # Display robot info
            self.robot_info_text.delete(1.0, tk.END)
            self.robot_info_text.insert(tk.END, f"Robot: Custom {dof}DOF (Manual)\n")
            self.robot_info_text.insert(tk.END, f"DOF: {dof}\n")
            self.robot_info_text.insert(tk.END, f"Convention: {convention}\n")

            # Calculate total link length
            total_length = sum([param.a for param in self.robot.dh_params])
            self.robot_info_text.insert(tk.END, f"Total reach: {total_length:.3f} m\n")

            # Create FK joint inputs
            self.create_fk_joint_inputs()

            # Create control sliders
            self.create_joint_control_sliders()
            self.update_ee_position_display()

            # Update control tab status
            self.control_status_text.delete(1.0, tk.END)
            self.control_status_text.insert(tk.END, f"✓ Manual robot created: {dof} DOF\n")
            self.control_status_text.insert(tk.END, "Robot is ready! Use controls to move it.\n")
            self.control_status_text.insert(tk.END, "You can still edit DH parameters and recalculate.\n")

            self.status_var.set(f"✓ Created manual {dof}DOF robot - Ready to use!")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to create manual robot: {e}")

    def create_link_property_inputs(self, manual_mode=False):
        """Create input fields for link properties and DH parameters"""
        # Clear existing widgets
        for widget in self.link_props_frame.winfo_children():
            widget.destroy()

        self.link_masses = []
        self.link_cog_ratios = []

        # For manual mode, also store DH parameter inputs
        if manual_mode:
            self.dh_theta_vars = []
            self.dh_d_vars = []
            self.dh_a_vars = []
            self.dh_alpha_vars = []
            self.dh_joint_types = []

        # Header
        if manual_mode:
            # Manual mode: show full DH table + link properties
            headers = ["Link", "θ (deg)", "d (m)", "a (m)", "α (deg)",
                      "Joint Type", "Mass (kg)", "CoG Ratio"]
            for col, header in enumerate(headers):
                ttk.Label(self.link_props_frame, text=header,
                         font=('Arial', 9, 'bold')).grid(row=0, column=col, padx=5, pady=5)
        else:
            # Preset mode: show length + link properties only
            ttk.Label(self.link_props_frame, text="Link", font=('Arial', 9, 'bold')).grid(
                row=0, column=0, padx=5, pady=5)
            ttk.Label(self.link_props_frame, text="Length (m)", font=('Arial', 9, 'bold')).grid(
                row=0, column=1, padx=5, pady=5)
            ttk.Label(self.link_props_frame, text="Mass (kg)", font=('Arial', 9, 'bold')).grid(
                row=0, column=2, padx=5, pady=5)
            ttk.Label(self.link_props_frame, text="CoG Ratio", font=('Arial', 9, 'bold')).grid(
                row=0, column=3, padx=5, pady=5)
            ttk.Label(self.link_props_frame, text="Joint Type", font=('Arial', 9, 'bold')).grid(
                row=0, column=4, padx=5, pady=5)

        # Create rows for each link
        num_links = self.dof_var.get() if manual_mode else self.robot.dof

        for i in range(num_links):
            col = 0

            # Link number
            ttk.Label(self.link_props_frame, text=f"{i+1}").grid(
                row=i+1, column=col, padx=5, pady=2)
            col += 1

            if manual_mode:
                # DH parameters inputs
                theta_var = tk.DoubleVar(value=0.0)
                ttk.Entry(self.link_props_frame, textvariable=theta_var, width=8).grid(
                    row=i+1, column=col, padx=5, pady=2)
                self.dh_theta_vars.append(theta_var)
                col += 1

                d_var = tk.DoubleVar(value=0.0)
                ttk.Entry(self.link_props_frame, textvariable=d_var, width=8).grid(
                    row=i+1, column=col, padx=5, pady=2)
                self.dh_d_vars.append(d_var)
                col += 1

                a_var = tk.DoubleVar(value=0.3)
                ttk.Entry(self.link_props_frame, textvariable=a_var, width=8).grid(
                    row=i+1, column=col, padx=5, pady=2)
                self.dh_a_vars.append(a_var)
                col += 1

                alpha_var = tk.DoubleVar(value=0.0)
                ttk.Entry(self.link_props_frame, textvariable=alpha_var, width=8).grid(
                    row=i+1, column=col, padx=5, pady=2)
                self.dh_alpha_vars.append(alpha_var)
                col += 1

                # Joint type dropdown
                joint_type_var = tk.StringVar(value="revolute")
                type_combo = ttk.Combobox(self.link_props_frame, textvariable=joint_type_var,
                                         values=["revolute", "prismatic"], state='readonly', width=10)
                type_combo.grid(row=i+1, column=col, padx=5, pady=2)
                self.dh_joint_types.append(joint_type_var)
                col += 1

                # Mass and CoG
                link_length = a_var.get()
            else:
                # Link length (from DH) - preset mode
                param = self.robot.dh_params[i]
                link_length = param.a
                ttk.Label(self.link_props_frame, text=f"{link_length:.3f}").grid(
                    row=i+1, column=col, padx=5, pady=2)
                col += 1

            # Mass input (estimate based on length)
            estimated_mass = link_length * 0.5 if link_length > 0 else 0.2
            mass_var = tk.DoubleVar(value=round(estimated_mass, 2))
            ttk.Entry(self.link_props_frame, textvariable=mass_var, width=10).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.link_masses.append(mass_var)
            col += 1

            # CoG ratio (0.5 = center)
            cog_var = tk.DoubleVar(value=0.5)
            ttk.Entry(self.link_props_frame, textvariable=cog_var, width=10).grid(
                row=i+1, column=col, padx=5, pady=2)
            self.link_cog_ratios.append(cog_var)
            col += 1

            # Joint type label (preset mode only)
            if not manual_mode:
                ttk.Label(self.link_props_frame, text=param.joint_type).grid(
                    row=i+1, column=col, padx=5, pady=2)

    def update_robot_from_manual_inputs(self):
        """Update robot DH parameters from manual input fields"""
        from d_h_table import DHParameter

        if not hasattr(self, 'dh_theta_vars'):
            return

        # Update DH parameters from input fields
        for i in range(self.robot.dof):
            self.robot.dh_params[i] = DHParameter(
                theta=self.dh_theta_vars[i].get(),
                d=self.dh_d_vars[i].get(),
                a=self.dh_a_vars[i].get(),
                alpha=self.dh_alpha_vars[i].get(),
                joint_type=self.dh_joint_types[i].get()
            )

    def calculate_all_joints(self):
        """Calculate motor requirements for all joints"""
        if self.robot is None:
            messagebox.showwarning("Warning", "Please load or create a robot first")
            return

        try:
            # Update robot DH params if in manual mode
            if self.mode_var.get() == "manual":
                self.update_robot_from_manual_inputs()

            # Get parameters
            payload = self.payload_var.get()
            max_velocity = np.deg2rad(self.max_vel_var.get())
            max_accel = np.deg2rad(self.max_accel_var.get())
            safety_factor = self.safety_var.get()
            duty_cycle = self.duty_var.get()
            gear_ratio = self.gear_var.get()

            # Clear results
            self.results_text.delete(1.0, tk.END)

            self.results_text.insert(tk.END, "="*80 + "\n")
            self.results_text.insert(tk.END, f"MOTOR SELECTION REPORT - {self.robot.name}\n")
            self.results_text.insert(tk.END, "="*80 + "\n\n")

            self.results_text.insert(tk.END, f"Robot Configuration:\n")
            self.results_text.insert(tk.END, f"  DOF: {self.robot.dof}\n")
            self.results_text.insert(tk.END, f"  Payload: {payload} kg\n")
            self.results_text.insert(tk.END, f"  Max Velocity: {self.max_vel_var.get():.1f} deg/s\n")
            self.results_text.insert(tk.END, f"  Max Acceleration: {self.max_accel_var.get():.1f} deg/s^2\n")
            self.results_text.insert(tk.END, f"  Safety Factor: {safety_factor}\n")
            self.results_text.insert(tk.END, f"  Duty Cycle: {duty_cycle}\n")
            self.results_text.insert(tk.END, f"  Gear Ratio: {gear_ratio}\n\n")

            # Calculate for each joint
            for joint_idx in range(self.robot.dof):
                self.results_text.insert(tk.END, "-"*80 + "\n")
                self.results_text.insert(tk.END, f"MOTOR {joint_idx + 1} (Controls Joint {joint_idx + 1})\n")
                self.results_text.insert(tk.END, "-"*80 + "\n")

                # Motor location info
                motor_location = "Base" if joint_idx == 0 else f"J{joint_idx}"
                self.results_text.insert(tk.END, f"Motor Location: {motor_location}\n")
                self.results_text.insert(tk.END, f"Controls: Joint {joint_idx + 1}\n")
                self.results_text.insert(tk.END, f"Bears Load: From J{joint_idx + 1} to End-Effector\n\n")

                # Calculate cumulative load
                # Joint needs to support all links AFTER it + payload
                cumulative_mass = payload  # Start with payload
                cumulative_length = 0.0
                cumulative_cog_distance = 0.0

                # Sum all links after this joint
                for i in range(joint_idx, self.robot.dof):
                    link_mass = self.link_masses[i].get()
                    link_length = self.robot.dh_params[i].a
                    cog_ratio = self.link_cog_ratios[i].get()

                    if i == joint_idx:
                        # Current link: CoG is at cog_ratio * length
                        link_cog_dist = link_length * cog_ratio
                    else:
                        # Links after: add full length to distance
                        link_cog_dist = cumulative_length + link_length * cog_ratio

                    # Weighted average for combined CoG
                    total_mass = cumulative_mass + link_mass
                    if total_mass > 0:
                        cumulative_cog_distance = (
                            (cumulative_mass * cumulative_cog_distance + link_mass * link_cog_dist) / total_mass
                        )
                        cumulative_mass = total_mass

                    cumulative_length += link_length

                # For simplicity, use effective link model
                # Effective payload = all downstream mass at their CoG distance
                effective_payload = cumulative_mass
                effective_length = cumulative_cog_distance if cumulative_cog_distance > 0 else cumulative_length * 0.5

                # Current link properties
                current_link_mass = self.link_masses[joint_idx].get()
                current_link_length = self.robot.dh_params[joint_idx].a

                self.results_text.insert(tk.END, f"Load Analysis:\n")
                self.results_text.insert(tk.END, f"  Current Link Mass: {current_link_mass:.3f} kg\n")
                self.results_text.insert(tk.END, f"  Current Link Length: {current_link_length:.3f} m\n")
                self.results_text.insert(tk.END, f"  Downstream Mass: {cumulative_mass:.3f} kg\n")
                self.results_text.insert(tk.END, f"  Effective CoG Distance: {cumulative_cog_distance:.3f} m\n\n")

                # Create load requirement
                req = LoadRequirement(
                    payload=effective_payload - current_link_mass,  # Payload is everything except current link
                    link_mass=current_link_mass,
                    link_length=max(current_link_length, 0.01),  # Avoid zero length
                    max_velocity=max_velocity,
                    max_acceleration=max_accel,
                    safety_factor=safety_factor,
                    duty_cycle=duty_cycle
                )

                # Calculate torque requirements
                torque_req = self.calculator.calculate_required_torque(req)

                self.results_text.insert(tk.END, f"Torque Requirements:\n")
                self.results_text.insert(tk.END, f"  Static Torque:    {torque_req['static_torque']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  Dynamic Torque:   {torque_req['dynamic_torque']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  Friction Torque:  {torque_req['friction_torque']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  Total (raw):      {torque_req['total_raw']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  With Safety:      {torque_req['total_with_safety']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  Continuous Req:   {torque_req['continuous_required']:.3f} Nm\n")
                self.results_text.insert(tk.END, f"  Peak Req:         {torque_req['peak_required']:.3f} Nm\n\n")

                # Select motors
                results = self.selector.select_motors(req, gear_ratio=gear_ratio, max_results=3)

                if not results:
                    self.results_text.insert(tk.END, "  WARNING: No suitable motors found!\n")
                    self.results_text.insert(tk.END, "  Suggestions:\n")
                    self.results_text.insert(tk.END, "    - Increase gear ratio\n")
                    self.results_text.insert(tk.END, "    - Reduce payload or link mass\n")
                    self.results_text.insert(tk.END, "    - Use stronger motor (add to database)\n\n")
                else:
                    self.results_text.insert(tk.END, f"Motor Recommendations (Top 3):\n\n")

                    for i, result in enumerate(results, 1):
                        motor = result['motor']
                        self.results_text.insert(tk.END, f"  #{i}. {motor.manufacturer} {motor.model}\n")
                        self.results_text.insert(tk.END, f"      Score: {result['score']:.1f}\n")
                        self.results_text.insert(tk.END, f"      Torque (cont): {result['torque_continuous_available']:.2f} Nm ")
                        self.results_text.insert(tk.END, f"(+{result['torque_margin_continuous']:.1f}%)\n")
                        self.results_text.insert(tk.END, f"      Torque (peak): {result['torque_peak_available']:.2f} Nm ")
                        self.results_text.insert(tk.END, f"(+{result['torque_margin_peak']:.1f}%)\n")
                        self.results_text.insert(tk.END, f"      Power: {motor.rated_power:.0f} W, ")
                        self.results_text.insert(tk.END, f"Weight: {motor.weight:.3f} kg, ")
                        self.results_text.insert(tk.END, f"Price: ${motor.price:.0f}\n\n")

                self.results_text.insert(tk.END, "\n")

            self.results_text.insert(tk.END, "="*80 + "\n")
            self.results_text.insert(tk.END, "ANALYSIS COMPLETED\n")
            self.results_text.insert(tk.END, "="*80 + "\n")

            self.status_var.set(f"Analysis completed for {self.robot.dof} joints")

        except Exception as e:
            messagebox.showerror("Error", f"Calculation error: {e}")
            import traceback
            traceback.print_exc()

    def export_report(self):
        """Export report to file"""
        if not self.results_text.get(1.0, tk.END).strip():
            messagebox.showwarning("Warning", "No results to export")
            return

        try:
            filename = f"motor_selection_report_{self.robot.name if self.robot else 'robot'}.txt"
            with open(filename, 'w', encoding='utf-8') as f:
                f.write(self.results_text.get(1.0, tk.END))

            messagebox.showinfo("Success", f"Report exported to {filename}")
            self.status_var.set(f"Report exported: {filename}")

        except Exception as e:
            messagebox.showerror("Error", f"Export failed: {e}")

    def clear_results(self):
        """Clear results"""
        self.results_text.delete(1.0, tk.END)
        self.status_var.set("Results cleared")

    def show_motor_placement_info(self):
        """Show information about motor placement and torque calculation"""
        info_window = tk.Toplevel(self.root)
        info_window.title("Motor Placement Information")
        info_window.geometry("700x500")

        # Create scrolled text widget
        text_frame = ttk.Frame(info_window)
        text_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        text_widget = tk.Text(text_frame, wrap=tk.WORD, font=('Courier', 10))
        scrollbar = ttk.Scrollbar(text_frame, command=text_widget.yview)
        text_widget.config(yscrollcommand=scrollbar.set)

        text_widget.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Motor placement explanation
        info_text = """
MOTOR PLACEMENT & TORQUE CALCULATION EXPLANATION
=================================================

Physical Motor Placement in Serial Manipulator:
-----------------------------------------------

Motor i:
  • LOCATION: Mounted at Joint (i-1) [or Link i-1]
  • CONTROLS: Joint i rotation
  • BEARS LOAD: From Joint i to End-Effector

Example for 6-DOF Robot (e.g., UR5):
------------------------------------

┌────────────────────────────────────────┐
│  Base (Ground)                         │
│    ↓                                   │
│  Motor 1 @ Base → controls J1          │
│    ↓                                   │
│  J1 (Joint 1)                          │
│    ↓                                   │
│  Motor 2 @ J1 → controls J2            │
│    ↓                                   │
│  J2 (Joint 2)                          │
│    ↓                                   │
│  Motor 3 @ J2 → controls J3            │
│    ↓                                   │
│  ... and so on ...                     │
└────────────────────────────────────────┘

Motor Index vs Joint Index:
---------------------------

┌─────────┬──────────────┬──────────┬─────────────┐
│ Motor # │ Location     │ Controls │ Bears Load  │
├─────────┼──────────────┼──────────┼─────────────┤
│ Motor 1 │ @ Base       │ J1       │ J1 → EE     │
│ Motor 2 │ @ J1         │ J2       │ J2 → EE     │
│ Motor 3 │ @ J2         │ J3       │ J3 → EE     │
│ Motor 4 │ @ J3         │ J4       │ J4 → EE     │
│ Motor 5 │ @ J4         │ J5       │ J5 → EE     │
│ Motor 6 │ @ J5         │ J6       │ J6 → EE     │
└─────────┴──────────────┴──────────┴─────────────┘

Torque Calculation Logic:
-------------------------

When calculating torque for Motor i:

1. Motor i is physically mounted at Joint (i-1)
2. Motor i controls Joint i rotation
3. Motor i must support the weight of:
   - All links from Joint i to End-Effector
   - The payload at End-Effector

Therefore, the code sums masses from Joint i onward:

    for j in range(i, num_joints):
        total_mass += link_mass[j]

This is CORRECT because Motor i bears the load
from its controlled joint (i) to the end!

Important Note:
--------------

"Motor 1 controls J1" means:
  ✓ Motor 1 is at the BASE
  ✓ It rotates Joint 1 (first joint)
  ✓ It bears load of the ENTIRE robot arm

"Motor 2 controls J2" means:
  ✓ Motor 2 is at J1 (not at base!)
  ✓ It rotates Joint 2 (second joint)
  ✓ It bears load from J2 to end

This is standard in robot design and is why
base motors are typically the largest!

"""

        text_widget.insert(1.0, info_text)
        text_widget.config(state=tk.DISABLED)

        # Close button
        ttk.Button(info_window, text="Close",
                  command=info_window.destroy).pack(pady=10)

    # ========================================================================
    # KINEMATICS AND VISUALIZATION METHODS
    # ========================================================================

    def initialize_kinematics_solvers(self):
        """Initialize FK, IK, and visualization solvers for current robot"""
        if self.robot is None:
            return

        try:
            self.fk_solver = ForwardKinematics(self.robot)
            self.ik_solver = InverseKinematics(self.robot, self.fk_solver)
            self.visualizer = RobotVisualizer(self.robot, self.fk_solver)
            print(f"Initialized kinematics solvers for {self.robot.name}")
        except Exception as e:
            print(f"Error initializing solvers: {e}")

    def create_fk_joint_inputs(self):
        """Create joint angle input fields for FK tab"""
        if self.robot is None:
            return

        # Clear existing inputs
        for widget in self.fk_joint_frame_container.winfo_children():
            widget.destroy()

        self.fk_joint_entries = []

        # Create grid of joint inputs
        for i in range(self.robot.dof):
            row = i // 3
            col = (i % 3) * 2

            ttk.Label(self.fk_joint_frame_container, text=f"J{i+1}:").grid(
                row=row, column=col, padx=5, pady=3, sticky=tk.W)

            var = tk.DoubleVar(value=0.0)
            entry = ttk.Entry(self.fk_joint_frame_container, textvariable=var, width=12)
            entry.grid(row=row, column=col+1, padx=5, pady=3)

            self.fk_joint_entries.append(var)

    def visualize_robot(self):
        """Visualize the robot in home configuration or current FK joint values"""
        if self.robot is None:
            messagebox.showwarning("Warning", "Please load or create a robot first")
            return

        # Update robot DH params if in manual mode
        if self.mode_var.get() == "manual":
            self.update_robot_from_manual_inputs()
            # Reinitialize solvers with updated DH
            self.initialize_kinematics_solvers()

        try:
            # Get joint values (use FK tab values if available, otherwise zeros)
            if hasattr(self, 'fk_joint_entries') and len(self.fk_joint_entries) == self.robot.dof:
                joint_values = [var.get() for var in self.fk_joint_entries]
            else:
                joint_values = [0.0] * self.robot.dof

            # Clear the plot
            self.ax.clear()

            # Plot robot
            show_frames = self.show_frames_var.get()
            self.visualizer.plot_robot(joint_values, ax=self.ax, show_frames=show_frames)

            # Redraw canvas
            self.canvas.draw()

            self.status_var.set(f"Visualized {self.robot.name} at joints: {[f'{j:.1f}' for j in joint_values]}")

        except Exception as e:
            messagebox.showerror("Error", f"Visualization error: {e}")
            import traceback
            traceback.print_exc()

    def clear_plot(self):
        """Clear the visualization plot"""
        if self.ax is not None:
            self.ax.clear()
            self.ax.set_xlabel('X (m)')
            self.ax.set_ylabel('Y (m)')
            self.ax.set_zlabel('Z (m)')
            self.ax.set_title('Robot Visualization')
            self.ax.grid(True, alpha=0.3)
            self.canvas.draw()
            self.status_var.set("Plot cleared")

    def update_fk_visualization(self, joint_values):
        """Update FK tab visualization"""
        if self.robot is None or self.visualizer is None:
            return

        try:
            # Clear previous plot
            self.fk_ax.clear()

            # Plot robot using visualizer
            self.visualizer.plot_robot(joint_values, ax=self.fk_ax, show_frames=True, show_labels=True)

            # Redraw canvas
            self.fk_canvas.draw()

        except Exception as e:
            print(f"FK visualization error: {e}")

    def update_ik_visualization(self, joint_values, target_pos=None):
        """Update IK tab visualization"""
        if self.robot is None or self.visualizer is None:
            return

        try:
            # Clear previous plot
            self.ik_ax.clear()

            # Plot robot using visualizer
            self.visualizer.plot_robot(joint_values, ax=self.ik_ax, show_frames=True, show_labels=True)

            # If target position is provided, plot it as a red marker
            if target_pos is not None:
                self.ik_ax.scatter(target_pos[0], target_pos[1], target_pos[2],
                                  color='red', s=200, marker='X',
                                  edgecolors='black', linewidth=2,
                                  label='Target', zorder=10)
                self.ik_ax.legend()

            # Redraw canvas
            self.ik_canvas.draw()

        except Exception as e:
            print(f"IK visualization error: {e}")

    def calculate_fk(self):
        """Calculate Forward Kinematics"""
        if self.robot is None or self.fk_solver is None:
            messagebox.showwarning("Warning", "Please load or create a robot first")
            return

        # Update robot DH params if in manual mode
        if self.mode_var.get() == "manual":
            self.update_robot_from_manual_inputs()
            # Reinitialize solvers
            self.initialize_kinematics_solvers()

        try:
            # Get joint values from entries
            joint_values = [var.get() for var in self.fk_joint_entries]

            # Compute FK
            T = self.fk_solver.compute(joint_values)
            position, orientation_rpy = self.fk_solver.get_end_effector_pose(joint_values, orientation_type='rpy')

            # Display results
            self.fk_results_text.delete(1.0, tk.END)
            self.fk_results_text.insert(tk.END, "=" * 50 + "\n")
            self.fk_results_text.insert(tk.END, "FORWARD KINEMATICS RESULTS\n")
            self.fk_results_text.insert(tk.END, "=" * 50 + "\n\n")

            self.fk_results_text.insert(tk.END, f"Joint Values (deg):\n")
            for i, val in enumerate(joint_values):
                self.fk_results_text.insert(tk.END, f"  J{i+1}: {val:.2f}°\n")

            self.fk_results_text.insert(tk.END, f"\nEnd-Effector Position (m):\n")
            self.fk_results_text.insert(tk.END, f"  X: {position[0]:.4f}\n")
            self.fk_results_text.insert(tk.END, f"  Y: {position[1]:.4f}\n")
            self.fk_results_text.insert(tk.END, f"  Z: {position[2]:.4f}\n")

            self.fk_results_text.insert(tk.END, f"\nEnd-Effector Orientation (RPY, deg):\n")
            self.fk_results_text.insert(tk.END, f"  Roll:  {np.rad2deg(orientation_rpy[0]):.2f}°\n")
            self.fk_results_text.insert(tk.END, f"  Pitch: {np.rad2deg(orientation_rpy[1]):.2f}°\n")
            self.fk_results_text.insert(tk.END, f"  Yaw:   {np.rad2deg(orientation_rpy[2]):.2f}°\n")

            self.fk_results_text.insert(tk.END, f"\nTransformation Matrix:\n")
            for row in T:
                self.fk_results_text.insert(tk.END, "  ")
                for val in row:
                    self.fk_results_text.insert(tk.END, f"{val:8.4f} ")
                self.fk_results_text.insert(tk.END, "\n")

            # Update FK tab visualization
            self.update_fk_visualization(joint_values)

            # Also update main visualization tab
            self.visualize_robot()

            self.status_var.set(f"FK calculated: Position=({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})")

        except Exception as e:
            messagebox.showerror("Error", f"FK calculation error: {e}")
            import traceback
            traceback.print_exc()

    def toggle_orientation_inputs(self):
        """Enable/disable orientation input fields based on checkbox"""
        if self.ik_use_orientation_var.get():
            # Enable orientation inputs
            self.ik_roll_entry.config(state='normal')
            self.ik_pitch_entry.config(state='normal')
            self.ik_yaw_entry.config(state='normal')
        else:
            # Disable orientation inputs
            self.ik_roll_entry.config(state='disabled')
            self.ik_pitch_entry.config(state='disabled')
            self.ik_yaw_entry.config(state='disabled')

    def calculate_ik(self):
        """Calculate Inverse Kinematics"""
        if self.robot is None or self.ik_solver is None:
            messagebox.showwarning("Warning", "Please load or create a robot first")
            return

        # Update robot DH params if in manual mode
        if self.mode_var.get() == "manual":
            self.update_robot_from_manual_inputs()
            # Reinitialize solvers
            self.initialize_kinematics_solvers()

        try:
            # Get target position
            target_pos = np.array([
                self.ik_x_var.get(),
                self.ik_y_var.get(),
                self.ik_z_var.get()
            ])

            # Get target orientation (if enabled)
            target_orientation = None
            if self.ik_use_orientation_var.get():
                # Convert RPY from degrees to radians
                roll = np.deg2rad(self.ik_roll_var.get())
                pitch = np.deg2rad(self.ik_pitch_var.get())
                yaw = np.deg2rad(self.ik_yaw_var.get())
                target_orientation = np.array([roll, pitch, yaw])

            # Get IK options
            method = self.ik_method_var.get()
            num_attempts = self.ik_attempts_var.get()

            # Clear results
            self.ik_results_text.delete(1.0, tk.END)
            self.ik_results_text.insert(tk.END, "=" * 50 + "\n")
            self.ik_results_text.insert(tk.END, "INVERSE KINEMATICS RESULTS\n")
            self.ik_results_text.insert(tk.END, "=" * 50 + "\n\n")

            self.ik_results_text.insert(tk.END, f"Target Position (m):\n")
            self.ik_results_text.insert(tk.END, f"  X: {target_pos[0]:.4f}\n")
            self.ik_results_text.insert(tk.END, f"  Y: {target_pos[1]:.4f}\n")
            self.ik_results_text.insert(tk.END, f"  Z: {target_pos[2]:.4f}\n\n")

            if target_orientation is not None:
                self.ik_results_text.insert(tk.END, f"Target Orientation (deg):\n")
                self.ik_results_text.insert(tk.END, f"  Roll:  {self.ik_roll_var.get():.2f}°\n")
                self.ik_results_text.insert(tk.END, f"  Pitch: {self.ik_pitch_var.get():.2f}°\n")
                self.ik_results_text.insert(tk.END, f"  Yaw:   {self.ik_yaw_var.get():.2f}°\n\n")
            else:
                self.ik_results_text.insert(tk.END, "Target Orientation: Not specified (position only)\n\n")

            self.ik_results_text.insert(tk.END, f"Method: {method}\n")
            self.ik_results_text.insert(tk.END, f"Attempts: {num_attempts}\n\n")

            # Solve IK with optional orientation constraint
            solutions = self.ik_solver.solve_multiple(
                target_pos,
                target_orientation=target_orientation,
                num_attempts=num_attempts,
                method=method
            )

            if not solutions:
                self.ik_results_text.insert(tk.END, "❌ NO SOLUTION FOUND\n\n")
                self.ik_results_text.insert(tk.END, "Possible reasons:\n")
                self.ik_results_text.insert(tk.END, "  - Target is outside workspace\n")
                self.ik_results_text.insert(tk.END, "  - Target is unreachable\n")
                self.ik_results_text.insert(tk.END, "  - Increase max attempts\n")
            else:
                self.ik_results_text.insert(tk.END, f"✓ Found {len(solutions)} solution(s)\n\n")

                for i, sol in enumerate(solutions[:3], 1):  # Show top 3
                    self.ik_results_text.insert(tk.END, f"--- Solution {i} ---\n")
                    self.ik_results_text.insert(tk.END, f"Status: {'SUCCESS' if sol.success else 'FAILED'}\n")
                    self.ik_results_text.insert(tk.END, f"Error: {sol.error:.6f} m\n")
                    self.ik_results_text.insert(tk.END, f"Iterations: {sol.iterations}\n")
                    self.ik_results_text.insert(tk.END, f"Joint Values (deg):\n")

                    for j, val in enumerate(sol.joint_values):
                        self.ik_results_text.insert(tk.END, f"  J{j+1}: {val:.2f}°\n")

                    # Verify with FK
                    fk_pos = self.fk_solver.get_position(sol.joint_values)
                    self.ik_results_text.insert(tk.END, f"Verification (FK):\n")
                    self.ik_results_text.insert(tk.END, f"  Position: ({fk_pos[0]:.4f}, {fk_pos[1]:.4f}, {fk_pos[2]:.4f})\n")
                    self.ik_results_text.insert(tk.END, f"  Distance from target: {np.linalg.norm(fk_pos - target_pos):.6f} m\n")

                    # If orientation constraint was used, verify orientation too
                    if target_orientation is not None:
                        fk_pos_full, fk_orient = self.fk_solver.get_end_effector_pose(sol.joint_values, orientation_type='rpy')
                        self.ik_results_text.insert(tk.END, f"  Orientation: ({np.rad2deg(fk_orient[0]):.2f}°, {np.rad2deg(fk_orient[1]):.2f}°, {np.rad2deg(fk_orient[2]):.2f}°)\n")
                        orient_error = np.linalg.norm(fk_orient - target_orientation)
                        self.ik_results_text.insert(tk.END, f"  Orientation error: {orient_error:.6f} rad\n")

                    self.ik_results_text.insert(tk.END, "\n")

                # Update FK tab with best solution
                best_solution = solutions[0]
                for i, var in enumerate(self.fk_joint_entries):
                    var.set(best_solution.joint_values[i])

                # Update IK tab visualization with best solution
                self.update_ik_visualization(best_solution.joint_values, target_pos=target_pos)

                # Update main visualization tab
                self.visualize_robot()

                self.status_var.set(f"IK solved: Found {len(solutions)} solution(s), error={solutions[0].error:.6f}m")

        except Exception as e:
            messagebox.showerror("Error", f"IK calculation error: {e}")
            import traceback
            traceback.print_exc()

    # ========================================================================
    # ROBOT CONTROL METHODS
    # ========================================================================

    def create_joint_control_sliders(self):
        """Create joint control sliders dynamically based on DOF
        Creates two columns: Motor Angle (M1-M6) and Joint Angle (J1-J6)
        Motor i controls Joint i
        """
        if self.robot is None:
            return

        # Clear existing sliders
        for widget in self.joint_control_frame.winfo_children():
            widget.destroy()

        self.joint_sliders = []
        self.motor_sliders = []

        # Get joint limits from config or use defaults
        joint_limits = [(-180, 180)] * self.robot.dof

        # Create header row
        header_frame = ttk.Frame(self.joint_control_frame)
        header_frame.pack(fill=tk.X, padx=5, pady=(5, 10))

        ttk.Label(header_frame, text="MOTOR ANGLE",
                 font=('TkDefaultFont', 9, 'bold')).pack(side=tk.LEFT, padx=(5, 100))
        ttk.Label(header_frame, text="JOINT ANGLE (Read-Only)",
                 font=('TkDefaultFont', 9, 'bold')).pack(side=tk.LEFT, padx=(50, 5))

        # Create separator
        ttk.Separator(self.joint_control_frame, orient='horizontal').pack(fill=tk.X, padx=5, pady=5)

        for i in range(self.robot.dof):
            row_frame = ttk.Frame(self.joint_control_frame)
            row_frame.pack(fill=tk.X, padx=5, pady=3)

            # ===== LEFT SIDE: Motor Angle Controls =====
            motor_frame = ttk.Frame(row_frame)
            motor_frame.pack(side=tk.LEFT, fill=tk.X, expand=True)

            motor_location = "Base" if i == 0 else f"J{i}"
            ttk.Label(motor_frame, text=f"M{i+1} @{motor_location}:",
                     width=10).pack(side=tk.LEFT, padx=5)

            # Motor slider
            motor_var = tk.DoubleVar(value=0.0)
            motor_slider = ttk.Scale(motor_frame, from_=joint_limits[i][0], to=joint_limits[i][1],
                                    variable=motor_var, orient=tk.HORIZONTAL,
                                    command=lambda _v, idx=i: self.on_motor_slider_change(idx))
            motor_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

            # Motor value display
            motor_value_label = ttk.Label(motor_frame, text="0.0°", width=8)
            motor_value_label.pack(side=tk.LEFT, padx=5)

            # Motor control buttons
            ttk.Button(motor_frame, text="-", width=3,
                      command=lambda idx=i: self.move_motor(idx, -1)).pack(side=tk.LEFT, padx=2)
            ttk.Button(motor_frame, text="+", width=3,
                      command=lambda idx=i: self.move_motor(idx, 1)).pack(side=tk.LEFT, padx=2)

            self.motor_sliders.append({'var': motor_var, 'label': motor_value_label})

            # ===== SEPARATOR =====
            ttk.Separator(row_frame, orient='vertical').pack(side=tk.LEFT, fill=tk.Y, padx=10)

            # ===== RIGHT SIDE: Joint Angle Display (Read-Only) =====
            joint_frame = ttk.Frame(row_frame)
            joint_frame.pack(side=tk.LEFT, fill=tk.X, expand=True)

            ttk.Label(joint_frame, text=f"J{i+1}:", width=5).pack(side=tk.LEFT, padx=5)

            # Joint slider (disabled/read-only visual feedback)
            joint_var = tk.DoubleVar(value=0.0)
            joint_slider = ttk.Scale(joint_frame, from_=joint_limits[i][0], to=joint_limits[i][1],
                                    variable=joint_var, orient=tk.HORIZONTAL,
                                    state='disabled')  # Read-only
            joint_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

            # Joint value display
            joint_value_label = ttk.Label(joint_frame, text="0.0°", width=8,
                                         foreground='gray')
            joint_value_label.pack(side=tk.LEFT, padx=5)

            self.joint_sliders.append({'var': joint_var, 'label': joint_value_label})

    def update_ee_position_display(self):
        """Update end-effector position display"""
        if self.robot is None or self.fk_solver is None:
            return

        try:
            # Get current joint values
            joint_values = [slider['var'].get() for slider in self.joint_sliders]

            # Compute FK
            pos = self.fk_solver.get_position(joint_values)
            self.current_ee_position = pos

            # Update display
            self.control_x_label.config(text=f"X: {pos[0]:.3f} m")
            self.control_y_label.config(text=f"Y: {pos[1]:.3f} m")
            self.control_z_label.config(text=f"Z: {pos[2]:.3f} m")

            # Update visualization
            self.visualize_robot()

        except Exception as e:
            print(f"Error updating EE position: {e}")

    def on_joint_slider_change(self, joint_index):
        """Handle joint slider change"""
        if joint_index < len(self.joint_sliders):
            value = self.joint_sliders[joint_index]['var'].get()
            self.joint_sliders[joint_index]['label'].config(text=f"{value:.1f}°")

            # Update FK joint entries
            if hasattr(self, 'fk_joint_entries') and joint_index < len(self.fk_joint_entries):
                self.fk_joint_entries[joint_index].set(value)

            # Update EE position display
            self.update_ee_position_display()

    def move_joint(self, joint_index, direction):
        """Move a specific joint by step size"""
        if self.robot is None or joint_index >= len(self.joint_sliders):
            return

        step = self.joint_step_var.get() * direction
        current = self.joint_sliders[joint_index]['var'].get()
        new_value = current + step

        # Clamp to limits
        new_value = max(-180, min(180, new_value))

        self.joint_sliders[joint_index]['var'].set(new_value)

    def on_motor_slider_change(self, motor_index):
        """Handle motor slider change
        Motor i controls Joint i (same index)
        """
        if motor_index < len(self.motor_sliders):
            # Get motor angle
            motor_angle = self.motor_sliders[motor_index]['var'].get()

            # Update motor value display
            self.motor_sliders[motor_index]['label'].config(text=f"{motor_angle:.1f}°")

            # Motor i controls Joint i
            if motor_index < len(self.joint_sliders):
                # Update joint slider value
                self.joint_sliders[motor_index]['var'].set(motor_angle)
                self.joint_sliders[motor_index]['label'].config(text=f"{motor_angle:.1f}°")

                # Update FK joint entries
                if hasattr(self, 'fk_joint_entries') and motor_index < len(self.fk_joint_entries):
                    self.fk_joint_entries[motor_index].set(motor_angle)

            # Update EE position display and visualization
            self.update_ee_position_display()

    def move_motor(self, motor_index, direction):
        """Move a specific motor by step size
        Motor i controls Joint i
        """
        if self.robot is None or motor_index >= len(self.motor_sliders):
            return

        step = self.joint_step_var.get() * direction
        current = self.motor_sliders[motor_index]['var'].get()
        new_value = current + step

        # Clamp to limits
        new_value = max(-180, min(180, new_value))

        self.motor_sliders[motor_index]['var'].set(new_value)
        # The on_motor_slider_change will be triggered automatically by the slider variable change

    def move_ee_cartesian(self, axis, direction):
        """Move end-effector in Cartesian space using IK"""
        if self.robot is None or self.ik_solver is None:
            messagebox.showwarning("Warning", "Please load a robot first")
            return

        try:
            # Update robot DH if in manual mode
            if self.mode_var.get() == "manual":
                self.update_robot_from_manual_inputs()
                self.initialize_kinematics_solvers()

            # Get current EE position
            current_joints = [slider['var'].get() for slider in self.joint_sliders]
            current_pos = self.fk_solver.get_position(current_joints)

            # Calculate target position
            step = self.step_size_var.get() * direction
            target_pos = current_pos.copy()

            if axis == 'x':
                target_pos[0] += step
            elif axis == 'y':
                target_pos[1] += step
            elif axis == 'z':
                target_pos[2] += step

            # Solve IK for target position
            solutions = self.ik_solver.solve_multiple(
                target_pos,
                target_orientation=None,
                num_attempts=5,
                method="numerical"
            )

            if solutions and solutions[0].success:
                # Update joint sliders with solution
                best_solution = solutions[0]
                for i, value in enumerate(best_solution.joint_values):
                    if i < len(self.joint_sliders):
                        self.joint_sliders[i]['var'].set(value)
                        self.on_joint_slider_change(i)

                # Update FK entries
                if hasattr(self, 'fk_joint_entries'):
                    for i, value in enumerate(best_solution.joint_values):
                        if i < len(self.fk_joint_entries):
                            self.fk_joint_entries[i].set(value)

                # Log success
                self.control_status_text.insert(tk.END,
                    f"Moved {axis.upper()}{'+' if direction > 0 else '-'} by {abs(step):.3f}m → " +
                    f"Position: ({target_pos[0]:.3f}, {target_pos[1]:.3f}, {target_pos[2]:.3f})\n")
                self.control_status_text.see(tk.END)

                self.status_var.set(f"EE moved to ({target_pos[0]:.3f}, {target_pos[1]:.3f}, {target_pos[2]:.3f})")

            else:
                self.control_status_text.insert(tk.END,
                    f"❌ Failed to reach target position: ({target_pos[0]:.3f}, {target_pos[1]:.3f}, {target_pos[2]:.3f})\n")
                self.control_status_text.see(tk.END)
                messagebox.showwarning("Warning", "Target position is unreachable")

        except Exception as e:
            messagebox.showerror("Error", f"Cartesian control error: {e}")
            import traceback
            traceback.print_exc()

    def reset_to_home(self):
        """Reset robot to home position (all joints at 0)"""
        if self.robot is None:
            return

        for i, slider in enumerate(self.joint_sliders):
            slider['var'].set(0.0)
            self.on_joint_slider_change(i)

        # Update FK entries
        if hasattr(self, 'fk_joint_entries'):
            for entry in self.fk_joint_entries:
                entry.set(0.0)

        self.control_status_text.insert(tk.END, "✓ Reset to home position (all joints = 0°)\n")
        self.control_status_text.see(tk.END)
        self.status_var.set("Robot reset to home position")


def main():
    root = tk.Tk()
    app = AdvancedMotorSelectionGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
