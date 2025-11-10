"""
DH Parameters from Image Tool

This tool allows you to extract DH parameters from a robot image by:
1. Loading an image of the robot
2. Marking joint positions and coordinate axes
3. Automatically calculating DH parameters
4. Exporting the DH table

Author: Robot Analysis Tool
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
from PIL import Image, ImageTk, ImageDraw
import numpy as np
import json
from typing import List, Tuple, Optional
import math


class Joint:
    """Represents a robot joint with position and coordinate frame"""

    def __init__(self, position: Tuple[float, float], index: int):
        self.position = position  # (x, y) in image coordinates
        self.index = index  # Joint number (0 = Base, 1 = J1, ...)
        self.z_axis = None  # Direction of Z-axis (rotation axis)
        self.x_axis = None  # Direction of X-axis

    def set_z_axis(self, direction: Tuple[float, float]):
        """Set Z-axis direction (rotation axis)"""
        # Normalize
        length = math.sqrt(direction[0]**2 + direction[1]**2)
        if length > 0:
            self.z_axis = (direction[0]/length, direction[1]/length)

    def set_x_axis(self, direction: Tuple[float, float]):
        """Set X-axis direction (link direction)"""
        # Normalize
        length = math.sqrt(direction[0]**2 + direction[1]**2)
        if length > 0:
            self.x_axis = (direction[0]/length, direction[1]/length)


class DHFromImageTool:
    """GUI tool for extracting DH parameters from robot images"""

    def __init__(self, root):
        self.root = root
        self.root.title("DH Parameters from Image - Robot Analysis Tool")
        self.root.geometry("1400x800")

        # Data
        self.image = None
        self.image_path = None
        self.photo = None
        self.canvas_image = None
        self.joints = []  # List of Joint objects
        self.current_mode = "mark_joint"  # "mark_joint", "mark_z_axis", "mark_x_axis"
        self.selected_joint_idx = None
        self.temp_line_start = None

        # Drawing objects
        self.canvas_objects = []

        # Scale factor (pixels to meters)
        self.scale_factor = 0.001  # 1 pixel = 1 mm by default

        self.create_ui()

    def create_ui(self):
        """Create the user interface"""

        # Main container
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Left panel: Image canvas
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 10))

        # Title
        ttk.Label(left_frame, text="Robot Image Annotation",
                 font=('Arial', 12, 'bold')).pack(pady=5)

        # Canvas with scrollbars
        canvas_frame = ttk.Frame(left_frame)
        canvas_frame.pack(fill=tk.BOTH, expand=True)

        # Scrollbars
        v_scroll = ttk.Scrollbar(canvas_frame, orient=tk.VERTICAL)
        v_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        h_scroll = ttk.Scrollbar(canvas_frame, orient=tk.HORIZONTAL)
        h_scroll.pack(side=tk.BOTTOM, fill=tk.X)

        # Canvas
        self.canvas = tk.Canvas(canvas_frame, bg='white',
                               xscrollcommand=h_scroll.set,
                               yscrollcommand=v_scroll.set)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        v_scroll.config(command=self.canvas.yview)
        h_scroll.config(command=self.canvas.xview)

        # Bind mouse events
        self.canvas.bind("<Button-1>", self.on_canvas_click)
        self.canvas.bind("<Motion>", self.on_canvas_motion)

        # Right panel: Controls and results
        right_frame = ttk.Frame(main_frame, width=400)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH)
        right_frame.pack_propagate(False)

        # Controls section
        controls_frame = ttk.LabelFrame(right_frame, text="Controls", padding=10)
        controls_frame.pack(fill=tk.X, padx=5, pady=5)

        # Load image button
        ttk.Button(controls_frame, text="📁 Load Robot Image",
                  command=self.load_image).pack(fill=tk.X, pady=3)

        # Scale factor
        scale_frame = ttk.Frame(controls_frame)
        scale_frame.pack(fill=tk.X, pady=5)

        ttk.Label(scale_frame, text="Scale (m/pixel):").pack(side=tk.LEFT)
        self.scale_var = tk.DoubleVar(value=0.001)
        ttk.Entry(scale_frame, textvariable=self.scale_var, width=12).pack(side=tk.LEFT, padx=5)
        ttk.Button(scale_frame, text="Set", command=self.update_scale).pack(side=tk.LEFT)

        ttk.Separator(controls_frame, orient='horizontal').pack(fill=tk.X, pady=10)

        # Mode selection
        ttk.Label(controls_frame, text="Current Mode:",
                 font=('Arial', 9, 'bold')).pack(anchor='w')

        self.mode_var = tk.StringVar(value="mark_joint")

        ttk.Radiobutton(controls_frame, text="1. Mark Joint Positions",
                       variable=self.mode_var, value="mark_joint",
                       command=self.change_mode).pack(anchor='w', pady=2)

        ttk.Radiobutton(controls_frame, text="2. Mark Z-Axis (Rotation Axis)",
                       variable=self.mode_var, value="mark_z_axis",
                       command=self.change_mode).pack(anchor='w', pady=2)

        ttk.Radiobutton(controls_frame, text="3. Mark X-Axis (Link Direction)",
                       variable=self.mode_var, value="mark_x_axis",
                       command=self.change_mode).pack(anchor='w', pady=2)

        # Instructions
        inst_frame = ttk.LabelFrame(right_frame, text="Instructions", padding=10)
        inst_frame.pack(fill=tk.X, padx=5, pady=5)

        instructions = """
1. Load robot image
2. Mark joint positions (Base, J1, J2, ...)
3. For each joint, mark Z-axis direction
4. For each joint, mark X-axis direction
5. Calculate DH parameters
6. Export results
        """
        ttk.Label(inst_frame, text=instructions, justify=tk.LEFT,
                 font=('Arial', 8)).pack(anchor='w')

        # Joint list
        joints_frame = ttk.LabelFrame(right_frame, text="Joints", padding=10)
        joints_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.joints_text = scrolledtext.ScrolledText(joints_frame, height=10,
                                                     font=('Courier', 9), wrap=tk.WORD)
        self.joints_text.pack(fill=tk.BOTH, expand=True)

        # Action buttons
        actions_frame = ttk.Frame(right_frame)
        actions_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Button(actions_frame, text="🔄 Clear All",
                  command=self.clear_all).pack(side=tk.LEFT, padx=2)

        ttk.Button(actions_frame, text="⬅ Undo Last",
                  command=self.undo_last).pack(side=tk.LEFT, padx=2)

        ttk.Button(actions_frame, text="📊 Calculate DH",
                  command=self.calculate_dh).pack(side=tk.LEFT, padx=2)

        ttk.Button(actions_frame, text="💾 Export",
                  command=self.export_dh).pack(side=tk.LEFT, padx=2)

        # DH Results
        dh_frame = ttk.LabelFrame(right_frame, text="DH Parameters", padding=10)
        dh_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.dh_text = scrolledtext.ScrolledText(dh_frame, height=10,
                                                 font=('Courier', 8), wrap=tk.NONE)
        self.dh_text.pack(fill=tk.BOTH, expand=True)

        # Status bar
        self.status_var = tk.StringVar(value="Load an image to start")
        status_bar = ttk.Label(self.root, textvariable=self.status_var,
                              relief=tk.SUNKEN, anchor=tk.W)
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)

    def load_image(self):
        """Load robot image"""
        file_path = filedialog.askopenfilename(
            title="Select Robot Image",
            filetypes=[
                ("Image files", "*.png *.jpg *.jpeg *.bmp *.gif"),
                ("All files", "*.*")
            ]
        )

        if not file_path:
            return

        try:
            self.image = Image.open(file_path)
            self.image_path = file_path

            # Resize if too large
            max_size = (1200, 800)
            self.image.thumbnail(max_size, Image.Resampling.LANCZOS)

            # Display on canvas
            self.photo = ImageTk.PhotoImage(self.image)
            self.canvas.delete("all")
            self.canvas_image = self.canvas.create_image(0, 0, anchor=tk.NW, image=self.photo)

            # Update canvas scroll region
            self.canvas.config(scrollregion=self.canvas.bbox(tk.ALL))

            # Clear previous data
            self.joints = []
            self.canvas_objects = []
            self.update_joints_display()

            self.status_var.set(f"Loaded: {file_path}")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to load image: {e}")

    def update_scale(self):
        """Update scale factor"""
        self.scale_factor = self.scale_var.get()
        self.status_var.set(f"Scale updated: {self.scale_factor} m/pixel")
        self.redraw_annotations()

    def change_mode(self):
        """Change annotation mode"""
        self.current_mode = self.mode_var.get()
        self.selected_joint_idx = None
        self.temp_line_start = None

        mode_names = {
            "mark_joint": "Marking Joint Positions",
            "mark_z_axis": "Marking Z-Axes (Rotation)",
            "mark_x_axis": "Marking X-Axes (Links)"
        }

        self.status_var.set(f"Mode: {mode_names.get(self.current_mode, 'Unknown')}")

    def on_canvas_click(self, event):
        """Handle canvas click"""
        if self.image is None:
            messagebox.showwarning("Warning", "Please load an image first")
            return

        x = self.canvas.canvasx(event.x)
        y = self.canvas.canvasy(event.y)

        if self.current_mode == "mark_joint":
            self.add_joint(x, y)

        elif self.current_mode == "mark_z_axis":
            if self.temp_line_start is None:
                # First click - select joint and start line
                self.selected_joint_idx = self.find_nearest_joint(x, y)
                if self.selected_joint_idx is not None:
                    self.temp_line_start = (x, y)
                    self.status_var.set(f"Click to set Z-axis direction for Joint {self.selected_joint_idx}")
            else:
                # Second click - finish line
                if self.selected_joint_idx is not None:
                    joint = self.joints[self.selected_joint_idx]
                    dx = x - joint.position[0]
                    dy = y - joint.position[1]
                    joint.set_z_axis((dx, dy))
                    self.redraw_annotations()
                    self.update_joints_display()

                self.temp_line_start = None
                self.selected_joint_idx = None

        elif self.current_mode == "mark_x_axis":
            if self.temp_line_start is None:
                # First click - select joint and start line
                self.selected_joint_idx = self.find_nearest_joint(x, y)
                if self.selected_joint_idx is not None:
                    self.temp_line_start = (x, y)
                    self.status_var.set(f"Click to set X-axis direction for Joint {self.selected_joint_idx}")
            else:
                # Second click - finish line
                if self.selected_joint_idx is not None:
                    joint = self.joints[self.selected_joint_idx]
                    dx = x - joint.position[0]
                    dy = y - joint.position[1]
                    joint.set_x_axis((dx, dy))
                    self.redraw_annotations()
                    self.update_joints_display()

                self.temp_line_start = None
                self.selected_joint_idx = None

    def on_canvas_motion(self, event):
        """Handle mouse motion (for drawing temp lines)"""
        if self.temp_line_start is not None and self.selected_joint_idx is not None:
            x = self.canvas.canvasx(event.x)
            y = self.canvas.canvasy(event.y)

            # Redraw with temp line
            self.redraw_annotations(temp_line_end=(x, y))

    def add_joint(self, x, y):
        """Add a new joint at position"""
        joint_idx = len(self.joints)
        joint = Joint((x, y), joint_idx)
        self.joints.append(joint)

        self.redraw_annotations()
        self.update_joints_display()

        label = "Base" if joint_idx == 0 else f"J{joint_idx}"
        self.status_var.set(f"Added {label} at ({x:.0f}, {y:.0f})")

    def find_nearest_joint(self, x, y, threshold=50):
        """Find nearest joint to click position"""
        min_dist = float('inf')
        nearest_idx = None

        for idx, joint in enumerate(self.joints):
            dx = joint.position[0] - x
            dy = joint.position[1] - y
            dist = math.sqrt(dx**2 + dy**2)

            if dist < min_dist and dist < threshold:
                min_dist = dist
                nearest_idx = idx

        return nearest_idx

    def redraw_annotations(self, temp_line_end=None):
        """Redraw all annotations on canvas"""
        # Remove old drawings
        for obj in self.canvas_objects:
            self.canvas.delete(obj)
        self.canvas_objects = []

        if self.image is None:
            return

        # Draw joints
        for joint in self.joints:
            x, y = joint.position

            # Draw joint circle
            r = 8
            circle = self.canvas.create_oval(x-r, y-r, x+r, y+r,
                                            fill='red', outline='black', width=2)
            self.canvas_objects.append(circle)

            # Draw label
            label = "Base" if joint.index == 0 else f"J{joint.index}"
            text = self.canvas.create_text(x, y-15, text=label,
                                          font=('Arial', 10, 'bold'),
                                          fill='red')
            self.canvas_objects.append(text)

            # Draw Z-axis (blue arrow)
            if joint.z_axis is not None:
                arrow_len = 60
                x2 = x + joint.z_axis[0] * arrow_len
                y2 = y + joint.z_axis[1] * arrow_len
                z_line = self.canvas.create_line(x, y, x2, y2,
                                                fill='blue', width=3,
                                                arrow=tk.LAST, arrowshape=(10, 12, 5))
                self.canvas_objects.append(z_line)

                z_label = self.canvas.create_text(x2, y2-10, text="Z",
                                                 font=('Arial', 9, 'bold'),
                                                 fill='blue')
                self.canvas_objects.append(z_label)

            # Draw X-axis (green arrow)
            if joint.x_axis is not None:
                arrow_len = 60
                x2 = x + joint.x_axis[0] * arrow_len
                y2 = y + joint.x_axis[1] * arrow_len
                x_line = self.canvas.create_line(x, y, x2, y2,
                                                fill='green', width=3,
                                                arrow=tk.LAST, arrowshape=(10, 12, 5))
                self.canvas_objects.append(x_line)

                x_label = self.canvas.create_text(x2, y2-10, text="X",
                                                 font=('Arial', 9, 'bold'),
                                                 fill='green')
                self.canvas_objects.append(x_label)

        # Draw temporary line
        if temp_line_end is not None and self.selected_joint_idx is not None:
            joint = self.joints[self.selected_joint_idx]
            x1, y1 = joint.position
            x2, y2 = temp_line_end

            color = 'blue' if self.current_mode == "mark_z_axis" else 'green'
            temp_line = self.canvas.create_line(x1, y1, x2, y2,
                                               fill=color, width=2, dash=(5, 5))
            self.canvas_objects.append(temp_line)

    def update_joints_display(self):
        """Update joints list display"""
        self.joints_text.delete(1.0, tk.END)

        if not self.joints:
            self.joints_text.insert(tk.END, "No joints marked yet.\n")
            return

        self.joints_text.insert(tk.END, "Marked Joints:\n")
        self.joints_text.insert(tk.END, "=" * 40 + "\n")

        for joint in self.joints:
            label = "Base" if joint.index == 0 else f"J{joint.index}"
            x, y = joint.position

            self.joints_text.insert(tk.END, f"\n{label}:\n")
            self.joints_text.insert(tk.END, f"  Position: ({x:.1f}, {y:.1f})\n")

            if joint.z_axis:
                self.joints_text.insert(tk.END, f"  Z-axis: ({joint.z_axis[0]:.3f}, {joint.z_axis[1]:.3f})\n")
            else:
                self.joints_text.insert(tk.END, f"  Z-axis: Not set\n")

            if joint.x_axis:
                self.joints_text.insert(tk.END, f"  X-axis: ({joint.x_axis[0]:.3f}, {joint.x_axis[1]:.3f})\n")
            else:
                self.joints_text.insert(tk.END, f"  X-axis: Not set\n")

    def clear_all(self):
        """Clear all annotations"""
        if messagebox.askyesno("Confirm", "Clear all annotations?"):
            self.joints = []
            self.canvas_objects = []
            self.redraw_annotations()
            self.update_joints_display()
            self.dh_text.delete(1.0, tk.END)
            self.status_var.set("Cleared all annotations")

    def undo_last(self):
        """Undo last joint"""
        if self.joints:
            removed = self.joints.pop()
            self.redraw_annotations()
            self.update_joints_display()
            label = "Base" if removed.index == 0 else f"J{removed.index}"
            self.status_var.set(f"Removed {label}")
        else:
            self.status_var.set("Nothing to undo")

    def calculate_dh(self):
        """Calculate DH parameters from marked joints"""
        if len(self.joints) < 2:
            messagebox.showwarning("Warning", "Need at least 2 joints (Base + J1)")
            return

        # Check if all joints have axes defined
        for joint in self.joints:
            if joint.z_axis is None or joint.x_axis is None:
                messagebox.showwarning("Warning",
                    f"Joint {joint.index} missing axis definition.\n"
                    "Please mark Z and X axes for all joints.")
                return

        try:
            dh_params = self.compute_dh_parameters()
            self.display_dh_parameters(dh_params)
            self.status_var.set("DH parameters calculated successfully")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to calculate DH: {e}")
            import traceback
            traceback.print_exc()

    def compute_dh_parameters(self):
        """Compute DH parameters from joint data"""
        dh_params = []

        # For each joint (skip Base, start from J1)
        for i in range(1, len(self.joints)):
            joint_prev = self.joints[i-1]
            joint_curr = self.joints[i]

            # Calculate link length 'a' (distance along X-axis)
            dx = joint_curr.position[0] - joint_prev.position[0]
            dy = joint_curr.position[1] - joint_prev.position[1]

            # Project onto previous X-axis
            if joint_prev.x_axis:
                a_pixels = dx * joint_prev.x_axis[0] + dy * joint_prev.x_axis[1]
                a = abs(a_pixels) * self.scale_factor
            else:
                a = math.sqrt(dx**2 + dy**2) * self.scale_factor

            # Calculate link offset 'd' (distance along Z-axis)
            # For 2D image, we estimate this based on perpendicular distance
            if joint_prev.z_axis:
                d_pixels = dx * joint_prev.z_axis[0] + dy * joint_prev.z_axis[1]
                d = abs(d_pixels) * self.scale_factor
            else:
                d = 0.0

            # Calculate link twist 'alpha' (angle between Z-axes)
            if joint_prev.z_axis and joint_curr.z_axis:
                # Dot product for angle
                dot = joint_prev.z_axis[0] * joint_curr.z_axis[0] + \
                      joint_prev.z_axis[1] * joint_curr.z_axis[1]
                alpha_rad = math.acos(np.clip(dot, -1.0, 1.0))
                alpha = math.degrees(alpha_rad)
            else:
                alpha = 0.0

            # Joint angle 'theta' - default 0 (variable for revolute)
            theta = 0.0

            dh_params.append({
                'joint': i,
                'theta': theta,
                'd': d,
                'a': a,
                'alpha': alpha,
                'type': 'revolute'
            })

        return dh_params

    def display_dh_parameters(self, dh_params):
        """Display DH parameters in text widget"""
        self.dh_text.delete(1.0, tk.END)

        self.dh_text.insert(tk.END, "=" * 60 + "\n")
        self.dh_text.insert(tk.END, "DH PARAMETERS (Modified DH Convention)\n")
        self.dh_text.insert(tk.END, "=" * 60 + "\n\n")

        self.dh_text.insert(tk.END, f"{'Joint':<8}{'theta':<12}{'d (m)':<12}{'a (m)':<12}{'alpha':<12}\n")
        self.dh_text.insert(tk.END, "-" * 60 + "\n")

        for param in dh_params:
            self.dh_text.insert(tk.END,
                f"J{param['joint']:<7}"
                f"{param['theta']:<12.2f}"
                f"{param['d']:<12.4f}"
                f"{param['a']:<12.4f}"
                f"{param['alpha']:<12.2f}\n")

        self.dh_text.insert(tk.END, "\n" + "=" * 60 + "\n")
        self.dh_text.insert(tk.END, "Note: These are estimated values from 2D image.\n")
        self.dh_text.insert(tk.END, "Please verify and adjust based on actual robot specs.\n")

    def export_dh(self):
        """Export DH parameters to JSON file"""
        if len(self.joints) < 2:
            messagebox.showwarning("Warning", "Calculate DH parameters first")
            return

        file_path = filedialog.asksaveasfilename(
            title="Export DH Parameters",
            defaultextension=".json",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")]
        )

        if not file_path:
            return

        try:
            dh_params = self.compute_dh_parameters()

            export_data = {
                "robot_name": "Custom Robot from Image",
                "image_source": self.image_path,
                "scale_factor": self.scale_factor,
                "convention": "modified",
                "dof": len(dh_params),
                "dh_parameters": dh_params,
                "joints": [
                    {
                        "index": j.index,
                        "position": j.position,
                        "z_axis": j.z_axis,
                        "x_axis": j.x_axis
                    }
                    for j in self.joints
                ]
            }

            with open(file_path, 'w') as f:
                json.dump(export_data, f, indent=2)

            messagebox.showinfo("Success", f"DH parameters exported to:\n{file_path}")
            self.status_var.set(f"Exported to: {file_path}")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to export: {e}")


def main():
    root = tk.Tk()
    app = DHFromImageTool(root)
    root.mainloop()


if __name__ == "__main__":
    main()
