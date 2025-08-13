import tkinter as tk
from tkinter import filedialog, simpledialog, messagebox
from wrappUp_library import XArmController
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d import Axes3D
import math
import tkinter.simpledialog as sd
import tkinter.messagebox as mb
from matplotlib.lines import Line2D
import time
import numpy as np


class ArmGUI:
    """GUI with 3D visualization."""
    def __init__(self, controller: XArmController):
        self.ctrl = controller
        self.root = tk.Tk()
        self.root.title("xArm6 Control Panel")

        # Status Bar
        self.status_var = tk.StringVar(value="Ready")
        tk.Label(self.root, textvariable=self.status_var, bd=1, relief=tk.SUNKEN, anchor='w').grid(row=5, column=0, columnspan=6, sticky="ew")
        
        # joint angles label Display
        header = tk.Frame(self.root)
        header.grid(row=0, column=0, columnspan=6, sticky="ew")
        self.joint_label = tk.Label(self.root, text="Current joint angles: J1=0.0, J2=0.0, J3=0.0, J4=0.0, J5=0.0, J6=0.0", font=("Arial", 10))
        self.joint_label.grid(row=0, column=0, columnspan=6, padx=2, sticky="w")
        # Pose label Display        
        self.pos_label = tk.Label(self.root, text="Current Position: N/A", font=("Arial", 10))
        self.pos_label.grid(row=1, column=0, columnspan=6, padx=2, sticky="w")
        # status label Display
        self.status_label = tk.Label(self.root, text="Current Status: Just initialized", font=("Arial",10))
        self.status_label.grid(row=2, column=0, columnspan=6, padx=2, sticky="w")  
        
        # Visualization Frame
        vis_frame = tk.Frame(self.root)
        vis_frame.grid(row=1, column=6, rowspan=4, padx=5, pady=5)
        
        # Create Matplotlib figure with 3D and joint subplots
        self.fig = plt.Figure(figsize=(6, 4))
        self.ax3d = self.fig.add_subplot(121, projection='3d')
        #self.ax_joints = self.fig.add_subplot(122)
        
        # Embed in Tkinter
        self.canvas = FigureCanvasTkAgg(self.fig, master=vis_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Jog, controls, menus
        self._create_jog_frame()
        self._create_basic_controls()
        #self._create_menu()

        self.update_position_display()

    def _create_jog_frame(self):
        frame = tk.LabelFrame(self.root, text="Jog Controls")
        frame.grid(row=2, column=0, columnspan=6, padx=5, pady=5)
        self.lin_step = 10
        self.ang_step = 5
        tk.Button(frame, text="X+", command=lambda: self.jog(dx=self.lin_step)).grid(row=0, column=1)
        tk.Button(frame, text="X-", command=lambda: self.jog(dx=-self.lin_step)).grid(row=0, column=0)
        tk.Button(frame, text="Y+", command=lambda: self.jog(dy=self.lin_step)).grid(row=1, column=1)
        tk.Button(frame, text="Y-", command=lambda: self.jog(dy=-self.lin_step)).grid(row=1, column=0)
        tk.Button(frame, text="Z+", command=lambda: self.jog(dz=self.lin_step)).grid(row=2, column=1)
        tk.Button(frame, text="Z-", command=lambda: self.jog(dz=-self.lin_step)).grid(row=2, column=0)
        tk.Button(frame, text="Roll+", command=lambda: self.jog(droll=self.ang_step)).grid(row=0, column=2)
        tk.Button(frame, text="Roll-", command=lambda: self.jog(droll=-self.ang_step)).grid(row=0, column=3)
        tk.Button(frame, text="Pitch+", command=lambda: self.jog(dpitch=self.ang_step)).grid(row=1, column=2)
        tk.Button(frame, text="Pitch-", command=lambda: self.jog(dpitch=-self.ang_step)).grid(row=1, column=3)
        tk.Button(frame, text="Yaw+", command=lambda: self.jog(dyaw=self.ang_step)).grid(row=2, column=2)
        tk.Button(frame, text="Yaw-", command=lambda: self.jog(dyaw=-self.ang_step)).grid(row=2, column=3)

    def _create_basic_controls(self):
        tk.Button(self.root, text="Go Home", command=self.go_home).grid(row=6, column=0, sticky="ew")
        tk.Button(self.root, text="Relax Joints", command=self.relax_joints).grid(row=6, column=1, sticky="ew")
        tk.Button(self.root, text="Laser ON", command=lambda: self.toggle_laser(True)).grid(row=6, column=2, sticky="ew")
        tk.Button(self.root, text="Laser OFF", command=lambda: self.toggle_laser(False)).grid(row=6, column=3, sticky="ew")
        tk.Button(self.root, text="STOP", fg="red", command=self.emergency_stop).grid(row=7, column=0, columnspan=2, sticky="ew")
        tk.Button(self.root, text="Refresh Pos", command=self.update_position_display).grid(row=7, column=2, sticky="ew")
        tk.Button(self.root, text="Exit",fg="red", command=self.exit).grid(row=7, column=3, sticky="ew")

        tk.Button(self.root, text="Load & Execute Path", command=self.load_and_execute_path).grid(row=8, column=0, sticky="ew")
        tk.Button(self.root, text="Set Home Point",  command=self.set_home_point).grid(row=8, column=2, sticky="ew")
        tk.Button(self.root, text="Set Cone Center", command=self.set_cone_center).grid(row=8, column=3, sticky="ew")
        tk.Button(self.root, text="Point Laser", command=self._on_point_laser).grid(row=6, column=4, sticky="ew")
        tk.Button(self.root, text="Move to Pose",     command=self._on_move_to_pose).grid(row=6, column=5, sticky="ew")

        tk.Button(self.root, text="Set Joint Angles", command=self.set_joint_angles).grid(row=7,column=5,sticky="ew")
        tk.Button(self.root, text="Clean Errors & Warnings", command=self.clean_errors).grid(row=8,column=5,sticky="ew")
        tk.Button(self.root, text="Circle Move", command=self.circle_move_action).grid(row=7, column=4, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Health", fg="purple", command=self.health_conditions_action).grid(row=8, column=1, padx=5, pady=5, sticky="ew")

        tk.Button(self.root, text="Enable Motors", command=self.enable_motors).grid(row=8,column=6,sticky="ew")
        tk.Button(self.root, text="Reset", command=self.reset).grid(row=10,column=6,sticky="ew")

        tk.Button(self.root, text="Tool → Cylinder", command=self.set_tool_cylinder).grid(row=9, column=0, sticky="ew")
        tk.Button(self.root, text="Tool → Cuboid",command=self.set_tool_cuboid).grid(row=9, column=1, sticky="ew")
        
        #tk.Button(self.root, text="Set Tool Offset", command=self.set_tool_offset_action).grid(row=10, column=0, padx=5, pady=5, sticky="ew")
        #tk.Button(self.root, text="Move Tool To",    command=self.move_tool_to_action).grid(row=10, column=1, padx=5, pady=5, sticky="ew")
        #tk.Button(self.root, text="Point Tool At",   command=self.point_tool_at_action).grid(row=10, column=2, padx=5, pady=5, sticky="ew")
        #tk.Button(self.root, text="Get Tool Pose", command=self.get_tool_pose_action).grid(row=10, column=3, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Manual Mode", command=self.enable_manual_mode).grid(row=10, column=4, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="set safe lvl", command=self.set_safe_level).grid(row=10, column=5, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="set collision sensitivity lvl", command=self._on_collision_sensitivity_changed).grid(row=10, column=6, padx=5, pady=5, sticky="ew")

        tk.Button(self.root, text="Set TCP Offset", command=self._on_set_tcp_offset).grid(row=11, column=0, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Reset TCP Offset", command=self._on_reset_tcp_offset).grid(row=11, column=1, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Save Config", command=self._on_save_configuration).grid(row=11, column=2, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Restore Defaults", command=self._on_restore_defaults).grid(row=11, column=3, padx=5, pady=5, sticky="ew")
        tk.Button(self.root, text="Set Speeds", command=self._on_set_speeds).grid(row=11, column=4, padx=5, pady=5, sticky="ew")

        #collision check
        tk.Button(self.root, text="On/Off Collision Detection", command=self._on_toggle_self_collision).grid(row=11, column=5, padx=5, pady=5, sticky="ew")

    
    def jog(self, dx=0, dy=0, dz=0, droll=0, dpitch=0, dyaw=0):
        code = self.ctrl.move_relative(dx, dy, dz, droll, dpitch, dyaw)
        self._update_status(f"Jog Δ({dx},{dy},{dz},{droll},{dpitch},{dyaw})")
        self.update_position_display()
        if code != 0:
            self._update_status(f"Jog error code {code}")

    def clean_errors(self):
        self.ctrl.clean_errors()
        self.update_position_display()

    def enable_motors(self):
        self.ctrl.enable_motors()
        self.update_position_display()

    def enable_manual_mode(self):
        self.ctrl.enable_manual_mode()
        self.update_position_display()

    def _on_toggle_self_collision(self):

        if self.ctrl.collision_status == True:
            self.ctrl.collision_status = False
        else:
            self.ctrl.collision_status = True

        on_off = self.ctrl.collision_status

        code = self.ctrl.set_self_collision_detection(on_off)
        if code == 0:
            state = "enabled" if on_off else "disabled"
            self.status_var.set(f"Self-collision detection {state}.")
        else:
            self.status_var.set(f"Error toggling self-collision: code {code}")

        self.update_position_display()
            # Optionally revert checkbox if desired:
            # self.self_collision_var.set(not on_off)

    def _on_collision_sensitivity_changed(self):
        level = simpledialog.askinteger("Set collision sensivity Level","Enter level (0–5):",minvalue=0,maxvalue=5)
        code = self.ctrl.set_collision_sensitivity(level)
        if code == 0:
            self.status_var.set(f"Collision sensitivity set to {level}")
        else:
            self.status_var.set(f"Error setting collision sensitivity: {code}")
        self.update_position_display()
        

    def set_safe_level(self):
        # Prompt the user for an integer between 0 and 5
        level = simpledialog.askinteger("Set Safe Level","Enter safe level (0–5):",minvalue=0,maxvalue=5)
        if level is None:
            return  # User cancelled

        # Call controller and handle errors
        code = self.ctrl.set_safe_level(level)
        if code != 0:
            messagebox.showerror("Error",f"Failed to set safe level to {level} (code {code}).")
        else:
            messagebox.showinfo("Success",f"Safe level set to {level}.")

        self.update_position_display()

    def go_home(self):
        self.ctrl.go_home_point()
        self._update_status("Returned to home")
        self.update_position_display()

    def relax_joints(self):
        self._update_status("Joints relaxed")
        self.update_position_display()
        self.ctrl.relax_joints()

    def _on_set_speeds(self):
        """
        Pop up a dialog to set default Cartesian speed/acceleration and joint speed/acceleration.
        """
        # Read current values (use .get with fallback)
        params = self.ctrl.variable_parameters
        current_cart_speed = params.get("default_speed", 0.0)
        current_cart_acc   = params.get("default_acc", 0.0)
        current_joint_speed = params.get("def_joint_speed", 0.0)
        current_joint_acc   = params.get("def_joint_acc", 0.0)

        dlg = tk.Toplevel(self.root)
        dlg.title("Set Speeds & Accelerations")
        dlg.grab_set()  # modal

        # Layout: two rows, two columns, or labels and entries in grid
        # Row 0: Default Speed, Default Acc
        tk.Label(dlg, text="Default Speed (mm/s):").grid(row=0, column=0, padx=5, pady=5, sticky="e")
        ent_cart_speed = tk.Entry(dlg, width=10)
        ent_cart_speed.insert(0, str(current_cart_speed))
        ent_cart_speed.grid(row=0, column=1, padx=5, pady=5)

        tk.Label(dlg, text="Default Accel (mm/s²):").grid(row=0, column=2, padx=5, pady=5, sticky="e")
        ent_cart_acc = tk.Entry(dlg, width=10)
        ent_cart_acc.insert(0, str(current_cart_acc))
        ent_cart_acc.grid(row=0, column=3, padx=5, pady=5)

        # Row 1: Joint Speed, Joint Acc
        tk.Label(dlg, text="Joint Speed (deg/s):").grid(row=1, column=0, padx=5, pady=5, sticky="e")
        ent_joint_speed = tk.Entry(dlg, width=10)
        ent_joint_speed.insert(0, str(current_joint_speed))
        ent_joint_speed.grid(row=1, column=1, padx=5, pady=5)

        tk.Label(dlg, text="Joint Accel (deg/s²):").grid(row=1, column=2, padx=5, pady=5, sticky="e")
        ent_joint_acc = tk.Entry(dlg, width=10)
        ent_joint_acc.insert(0, str(current_joint_acc))
        ent_joint_acc.grid(row=1, column=3, padx=5, pady=5)

        # OK / Cancel handlers
        def on_ok():
            try:
                new_cart_speed = float(ent_cart_speed.get())
                new_cart_acc   = float(ent_cart_acc.get())
                new_joint_speed = float(ent_joint_speed.get())
                new_joint_acc   = float(ent_joint_acc.get())
                # Validate non-negative
                if new_cart_speed < 0 or new_cart_acc < 0 or new_joint_speed < 0 or new_joint_acc < 0:
                    raise ValueError("Values must be non-negative")
            except ValueError as e:
                mb.showerror("Invalid Input", f"Please enter non-negative numeric values.\n{e}")
                return
            # All good: close dialog then update controller
            dlg.destroy()
            # Call controller method
            self.ctrl.set_speeds(
                default_speed=new_cart_speed,
                default_acc=new_cart_acc,
                def_joint_speed=new_joint_speed,
                def_joint_acc=new_joint_acc
            )
            # Update status bar
            self.status_var.set(
                f"Speeds set: cart {new_cart_speed} mm/s, acc {new_cart_acc} | joint {new_joint_speed} deg/s, acc {new_joint_acc}"
            )

        def on_cancel():
            dlg.destroy()

        btn_frame = tk.Frame(dlg)
        btn_frame.grid(row=2, column=0, columnspan=4, pady=(10,5))
        tk.Button(btn_frame, text="OK", width=8, command=on_ok).pack(side="left", padx=5)
        tk.Button(btn_frame, text="Cancel", width=8, command=on_cancel).pack(side="left", padx=5)

        # Center and wait
        dlg.transient(self.root)
        dlg.wait_window(dlg)
        
    def set_tool_cylinder(self):
        # Create modal dialog
        dlg = tk.Toplevel(self.root)
        dlg.title("Cylinder Model")
        dlg.grab_set()  # make it modal

        # Labels and entries
        tk.Label(dlg, text="Radius (mm):").grid(row=0, column=0, padx=5, pady=5, sticky="e")
        ent_radius = tk.Entry(dlg, width=10)
        ent_radius.insert(0, "0.0")
        ent_radius.grid(row=0, column=1, padx=5, pady=5)

        tk.Label(dlg, text="Height (mm):").grid(row=1, column=0, padx=5, pady=5, sticky="e")
        ent_height = tk.Entry(dlg, width=10)
        ent_height.insert(0, "0.0")
        ent_height.grid(row=1, column=1, padx=5, pady=5)

        # OK / Cancel handlers
        def on_ok():
            try:
                radius = float(ent_radius.get())
                height = float(ent_height.get())
                #if radius < 0 or height < 0:
                #    raise ValueError
            except ValueError:
                mb.showerror("Invalid Input", "Please enter non‐negative numbers for radius and height.")
                return
            dlg.destroy()
            code = self.ctrl.set_tool_model_cylinder(radius=radius, height=height)
            if code == 0:
                self.status_var.set(f"Cylinder model set ({radius}×{height} mm)")
            else:
                mb.showerror("Error", f"Failed to set cylinder model (code {code})")
                self.status_var.set(f"Error setting cylinder model: {code}")

        def on_cancel():
            dlg.destroy()

        # Buttons
        btn_frame = tk.Frame(dlg)
        btn_frame.grid(row=2, column=0, columnspan=2, pady=(10,5))
        tk.Button(btn_frame, text="OK", width=8, command=on_ok).pack(side="left", padx=5)
        tk.Button(btn_frame, text="Cancel", width=8, command=on_cancel).pack(side="left", padx=5)

        # Center and wait
        dlg.transient(self.root)
        dlg.wait_window(dlg)

    def set_tool_cuboid(self):
        # Create modal dialog
        dlg = tk.Toplevel(self.root)
        dlg.title("Cuboid Model")
        dlg.grab_set()  # make it modal

        # Labels and entries
        tk.Label(dlg, text="X length (mm):").grid(row=0, column=0, padx=5, pady=5, sticky="e")
        ent_x = tk.Entry(dlg, width=10)
        ent_x.insert(0, "0.0")
        ent_x.grid(row=0, column=1, padx=5, pady=5)

        tk.Label(dlg, text="Y length (mm):").grid(row=1, column=0, padx=5, pady=5, sticky="e")
        ent_y = tk.Entry(dlg, width=10)
        ent_y.insert(0, "0.0")
        ent_y.grid(row=1, column=1, padx=5, pady=5)

        tk.Label(dlg, text="Z length (mm):").grid(row=2, column=0, padx=5, pady=5, sticky="e")
        ent_z = tk.Entry(dlg, width=10)
        ent_z.insert(0, "0.0")
        ent_z.grid(row=2, column=1, padx=5, pady=5)

        # OK / Cancel handlers
        def on_ok():
            try:
                x = float(ent_x.get())
                y = float(ent_y.get())
                z = float(ent_z.get())
                #if x < 0 or y < 0 or z < 0:
                #    raise ValueError
            except ValueError:
                mb.showerror("Invalid Input", "Please enter non‐negative numbers for X, Y, and Z.")
                #return
            dlg.destroy()
            code = self.ctrl.set_tool_model_cuboid(x=x, y=y, z=z)
            if code == 0:
                self.status_var.set(f"Cuboid model set ({x}×{y}×{z} mm)")
            else:
                mb.showerror("Error", f"Failed to set cuboid model (code {code})")
                self.status_var.set(f"Error setting cuboid model: {code}")

        def on_cancel():
            dlg.destroy()

        # Buttons
        btn_frame = tk.Frame(dlg)
        btn_frame.grid(row=3, column=0, columnspan=2, pady=(10,5))
        tk.Button(btn_frame, text="OK", width=8, command=on_ok).pack(side="left", padx=5)
        tk.Button(btn_frame, text="Cancel", width=8, command=on_cancel).pack(side="left", padx=5)

        # Center and wait
        dlg.transient(self.root)
        dlg.wait_window(dlg)
    

    def _on_set_tcp_offset(self):
        # Create modal dialog
        dlg = tk.Toplevel(self.root)
        dlg.title("Set TCP Offset")
        dlg.grab_set()  # make it modal

        labels = ["X (mm)", "Y (mm)", "Z (mm)", "Roll (°)", "Pitch (°)", "Yaw (°)"]
        entries = []

        # Create labels and entries in a single row
        for col, lbl in enumerate(labels):
            tk.Label(dlg, text=lbl).grid(row=0, column=col, padx=5, pady=5)
            ent = tk.Entry(dlg, width=8)
            ent.insert(0, "0.0")
            ent.grid(row=1, column=col, padx=5, pady=5)
            entries.append(ent)

        # Handler for OK
        def on_ok():
            try:
                offsets = [float(ent.get()) for ent in entries]
            except ValueError:
                mb.showerror("Invalid Input", "Please enter numeric values for all fields.")
                return
            dlg.destroy()
            code = self.ctrl.set_tcp_offset(offsets, is_radian=False, wait=True)
            if code == 0:
                self.status_var.set(f"TCP Offset set: {offsets}")
            else:
                mb.showerror("Error", f"Failed to set TCP offset (code {code})")
                self.status_var.set(f"Error setting TCP offset: {code}")

        # Handler for Cancel
        def on_cancel():
            dlg.destroy()

        # OK / Cancel buttons
        btn_frame = tk.Frame(dlg)
        btn_frame.grid(row=2, column=0, columnspan=6, pady=(10,5))
        tk.Button(btn_frame, text="OK", width=8, command=on_ok).pack(side="left", padx=5)
        tk.Button(btn_frame, text="Cancel", width=8, command=on_cancel).pack(side="left", padx=5)

        # Center the dialog over the main window
        dlg.transient(self.root)
        dlg.wait_window(dlg)

    def _on_reset_tcp_offset(self):
        # Reset to zero
        code = self.ctrl.reset_tcp_offset(is_radian=False, wait=True)
        if code == 0:
            self.status_var.set("TCP Offset reset to zero")
        else:
            mb.showerror("Error", f"Failed to reset TCP offset (code {code})")
            self.status_var.set(f"Error resetting TCP offset: {code}")

    def _on_save_configuration(self):
        code = self.ctrl.save_configuration()
        if code == 0:
            self.status_var.set("Configuration saved to flash")
        else:
            mb.showerror("Error", f"Failed to save configuration (code {code})")
            self.status_var.set(f"Error saving configuration: {code}")

    def _on_restore_defaults(self):
        if not mb.askyesno("Restore Defaults", "Are you sure you want to restore factory defaults?"):
            return
        code = self.ctrl.restore_defaults()
        if code == 0:
            self.status_var.set("Factory defaults restored")
        else:
            mb.showerror("Error", f"Failed to restore defaults (code {code})")
            self.status_var.set(f"Error restoring defaults: {code}")


    def reset(self):
        self.ctrl.reset()
        self._update_status("RESET")
        self.update_position_display()

    def toggle_laser(self, on):
        self.ctrl.activate_laser(on)
        self._update_status(f"Laser {'ON' if on else 'OFF'}")
        self.update_position_display()

    def emergency_stop(self):
        self.ctrl.emergency_stop()
        self._update_status("Emergency STOP")
        self.update_position_display()


    def update_position_display(self):
        # 1) Update joint‐angle text
        _, joints = self.ctrl.get_joint_angles()        # returns (status_code, joint_angle_list)
        angles_list = [f"J{i+1}={angle:.1f}" for i, angle in enumerate(joints)]
        joint_text = "Current joint angles: " + ", ".join(angles_list)
        self.joint_label.config(text=joint_text)

        # 2) Then update Cartesian pos as before
        _ , pos = self.ctrl.get_position()
        _ , joints = self.ctrl.get_joint_angles()
        if pos:
            x,y,z,roll,pitch,yaw = pos
            self.pos_label.config(text=f"Current EndEffector Pose: X={x:.1f}, Y={y:.1f}, Z={z:.1f}, R={roll:.1f}, P={pitch:.1f}, Y={yaw:.1f}") # here
            self._update_visualization(pos, joints)
        else:
            self.pos_label.config(text="Current Position: N/A")

        if not self.ctrl.simulate:
            _, safe_level = self.ctrl.get_safe_level()
           # _, status = self.ctrl.get_status()
            _, mode = self.ctrl.get_mode()
            _, state = self.ctrl.get_state()
            collision = self.ctrl.collision_status
            status = "On" if collision else "Off"

            text = f"Safe Level: {safe_level} | Mode: {mode} | State: {state} | \n Collision: {status}"
            self.status_label.config(text=text)

        # 3) Then redraw your 3D/joint plots
        #    … existing _update_visualization(pos, joints) call …

    def _update_visualization(self, pos, joints):
        #unpack
        x_e, y_e, z_e, roll, pitch, yaw = pos
        cx, cy, cz, *_ = self.ctrl.cone_center
        hx, hy, hz, *_ = self.ctrl.home_point

        # Clear previous
        self.ax3d.cla()
        #self.ax_joints.cla()

        # 3D plot
        self.ax3d.scatter([x_e],[y_e],[z_e], color='blue', label='EE')
        self.ax3d.scatter([cx],[cy],[cz], color='red', label='Cone')
        self.ax3d.scatter([hx],[hy],[hz], color='green', label='Home')

        # Z-axis direction with scaling (ZYX convention)
        dx = 50 * (math.cos(math.radians(yaw)) * math.sin(math.radians(pitch)) * math.cos(math.radians(roll)) + math.sin(math.radians(yaw)) * math.sin(math.radians(roll)))
        dy = 50 * (math.sin(math.radians(yaw)) * math.sin(math.radians(pitch)) * math.cos(math.radians(roll)) - math.cos(math.radians(yaw)) * math.sin(math.radians(roll)))
        dz = 50 * math.cos(math.radians(pitch)) * math.cos(math.radians(roll))
        self.ax3d.quiver(x_e, y_e, z_e, dx, dy, dz, color='blue', length=30)

        # Axes labels & limits
        self.ax3d.set_xlim(-900,900)
        self.ax3d.set_ylim(-900,900)
        self.ax3d.set_zlim(0,1000)
        self.ax3d.set_xlabel('X')
        self.ax3d.set_ylabel('Y')
        self.ax3d.set_zlabel('Z')

        if self.ctrl.laser_state:
            # Compute and plot the current tool tip
            _ , tcp_pose = self.ctrl.arm.get_position()  
            T_tcp = self.ctrl.roto_translation_matrix(*tcp_pose)
            T_tool = T_tcp @ self.ctrl.T_tcp_tool

            x_t, y_t, z_t,roll_t, pitch_t, yaw_t = self.ctrl._decompose_transform_matrix(T_tool)

            self.ax3d.scatter([x_t], [y_t], [z_t], color='magenta', s=40, marker='^', label='Tool Tip')

             # 2) Compute the ACTUAL tool +Z direction in world coords
            R_tool    = T_tool[:3, :3]
            actual_z  = R_tool @ np.array([0, 0, 1])      # local Z-axis in world
            actual_len= 30.0
            self.ax3d.quiver(
                x_t, y_t, z_t,
                *(actual_z * actual_len),
                color='magenta', linestyle='-', linewidth=2, label='Actual Z-axis'
            )

            # 3) Compute the IDEAL direction (tip → target)
            tgt       = np.array(self.ctrl.cone_center[:3])
            tip       = np.array([x_t, y_t, z_t])
            vec       = tgt - tip
            dist      = np.linalg.norm(vec)
            if dist > 1e-6:
                ideal_dir = vec / dist
                # dashed line for exact pointing
                self.ax3d.plot(
                    [tip[0], tgt[0]],
                    [tip[1], tgt[1]],
                    [tip[2], tgt[2]],
                    color='magenta', linestyle='--', label='Desired Dir'
                )
                # arrow of same length as actual_z for comparison
                self.ax3d.quiver(
                    x_t, y_t, z_t,
                    *(ideal_dir * actual_len),
                    color='cyan', linestyle='-', linewidth=2, label='Ideal Z-axis'
                )

                # 4) Compute and show the angle error
                dot = np.dot(actual_z, ideal_dir)
                dot = np.clip(dot, -1.0, 1.0)
                angle_err = math.degrees(math.acos(dot))
                self._update_status(f"Tool tip at ({x_t:.1f},{y_t:.1f},{z_t:.1f}); pointing error = {angle_err:.1f}°")


            dxt = 50 * math.cos(math.radians(yaw_t)) * math.cos(math.radians(pitch_t))
            dyt = 50 * math.sin(math.radians(yaw_t)) * math.cos(math.radians(pitch_t))
            dzt = 50 * math.sin(math.radians(pitch_t))
            self.ax3d.quiver(x_t, y_t, z_t, dxt, dyt, dzt, color='magenta', length=30)
            #self.ax3d.quiver(x_t, y_t, z_t, dx_t, dy_t, dz_t, color='magenta', length=30)

        # labels box
        legend_handles = [
            Line2D([0],[0], marker='o', color='none', markerfacecolor='blue',  markersize=8, label='EE-pose'),
            Line2D([0],[0], marker='o', color='none', markerfacecolor='red',   markersize=8, label='Cone-Center'),
            Line2D([0],[0], marker='o', color='none', markerfacecolor='green', markersize=8, label='Home'),
            Line2D([0],[0], marker='^', color='none', markerfacecolor='magenta', markersize=8, label='Tool Tip')
        ]
        self.ax3d.legend(
            handles=legend_handles,
            loc='upper left',       # inside the 3D axes
            bbox_to_anchor=(0.0, 1.50),
            framealpha=0.6,
            title="Legend"
        )

        # Joint bar chart
        # idx = list(range(1, len(joints)+1))
        # self.ax_joints.bar(idx, joints)
        # self.ax_joints.set_xticks(idx)
        # self.ax_joints.set_xlabel('Joint #')
        # self.ax_joints.set_ylabel('Angle (°)')

        # self.fig.subplots_adjust(wspace=0.7, left=0.05, right=0.95)
        self.canvas.draw()

    def load_and_execute_path(self):
        fname = filedialog.askopenfilename(filetypes=[("Text files","*.txt")])
        if not fname: return
        poses = self.ctrl.read_path_file(fname)
        self.last_poses = poses
        cone_point = self.ctrl.cone_center[:3]
        #self.set_home_point()
        
        if self.ctrl.simulate == True:
            for idx, p in enumerate(poses, start=1):
                print(f"[SIM Path] Segment {idx}: home → {p} → point")
                self.ctrl.go_home_point()
                time.sleep(0.3)
                self.update_position_display()
                self.root.update_idletasks()
                self.ctrl.move_to_cartesian(*p)  #TODO WITH the tool instead of the wrist 
                time.sleep(0.3)
                self.update_position_display()
                self.root.update_idletasks()
                self.ctrl.point_laser(cone_point)
                time.sleep(0.3)
                self.update_position_display()
                self.root.update_idletasks()
                self._update_status(f"Executing path now pose {p}")


            print("[SIM Path] Done; returning to home.")
            self.ctrl.go_home_point()
            self.update_position_display()

        else:
            self.ctrl.excecute_path(poses, cone_point)
            self._update_status(f"Executed path {fname}")




    def set_cone_center(self):
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        defaults = [500, 0, 0, 0, 0, 0]
        vals = self._ask_six_values("Set Cone Center", labels, defaults)
        if not vals:
            return
        x, y, z, r, p, yw = vals
        self.ctrl.set_cone_center(x, y, z, r, p, yw)
        self._update_status(f"Cone center set to [{x}, {y}, {z}, {r}, {p}, {yw}]")
        self.update_position_display()

    def set_home_point(self):
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        defaults = [300, 300, 700, 155, 15, 0]
        vals = self._ask_six_values("Set Home Point", labels, defaults)
        if not vals:
            return
        x, y, z, r, p, yw = vals
        self.ctrl.set_home_point(x, y, z, r, p, yw)
        self._update_status(f"Home point set to [{x}, {y}, {z}, {r}, {p}, {yw}]")
        self.update_position_display()

    def _update_status(self, msg):
        self.status_var.set(msg)

    def exit(self):
        self.ctrl.disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


    def _ask_six_values(self, title, labels, defaults):
        """
        Pops up a Toplevel window with six labeled Entry widgets.
        :param title:   window title
        :param labels:  list of six strings for field labels, e.g. ["X","Y","Z","Roll","Pitch","Yaw"]
        :param defaults:list of six default values (floats or strings)
        :returns: tuple of six floats, or None if cancelled/invalid
        """
        result = {}

        dlg = tk.Toplevel(self.root)
        dlg.title(title)
        dlg.transient(self.root)
        dlg.grab_set()

        entries = []
        for i, (lab, dft) in enumerate(zip(labels, defaults)):
            tk.Label(dlg, text=lab).grid(row=i, column=0, padx=4, pady=2, sticky="e")
            ent = tk.Entry(dlg)
            ent.insert(0, str(dft))
            ent.grid(row=i, column=1, padx=4, pady=2)
            entries.append(ent)

        def on_ok():
            try:
                vals = [float(e.get()) for e in entries]
            except ValueError:
                messagebox.showerror("Invalid input", "Please enter six numeric values.")
                return
            result['values'] = vals
            dlg.destroy()

        def on_cancel():
            dlg.destroy()

        btn_frame = tk.Frame(dlg)
        btn_frame.grid(row=6, column=0, columnspan=2, pady=5)
        tk.Button(btn_frame, text="OK",   width=8, command=on_ok).pack(side="left", padx=5)
        tk.Button(btn_frame, text="Cancel", width=8, command=on_cancel).pack(side="left", padx=5)

        self.root.wait_window(dlg)
        return result.get('values')
    

    def _on_point_laser(self):
        """
        Called when the user clicks “Point Laser”:
        Retrieves the current cone center, points the end effector, and updates display.
        """
        # 1) Get the cone apex from the controller
        cone = self.ctrl.cone_center[:3]  # [x_c, y_c, z_c]

        # 2) Optional: ask the user for a yaw angle override
        #    You can skip this and always use roll=0 if you prefer.
        yaw = simpledialog.askfloat("Laser Roll","Enter yaw angle (°) about tool Z-axis:",initialvalue=0.0,parent=self.root)
        if yaw is None:
            self._update_status("Error enter correct Yaw value.")
            return  # user cancelled

        # 3) Call the controller’s point_laser
        #code = self.ctrl.point_laser_at(cone, roll=roll, speed=None, wait=True)  #check todo  check
        code = self.ctrl.point_laser(cone, yaw=yaw, speed=None, wait=True)
        if code != 0:
            messagebox.showerror("Point Laser Failed", f"Error code {code}")
            self._update_status(f"Point laser error {code}")
            return

        # 4) Update GUI displays
        self._update_status("Pointed laser at cone")
        self.update_position_display()


    def _on_move_to_pose(self):
        """
        Prompt the user for X,Y,Z,Roll,Pitch,Yaw, then call move_to_cartesian()
        and update the GUI.
        """
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        # Provide current pose as defaults
        _ , cur = self.ctrl.get_position() or [0,0,0,0,0,0]
        defaults = [f"{v:.1f}" for v in cur]
        vals = self._ask_six_values("Move To Pose", labels, defaults)
        if not vals:
            return  # user cancelled
        x, y, z, roll, pitch, yaw = vals

        # Execute the Cartesian move
        code = self.ctrl.move_to_cartesian(x, y, z, roll, pitch, yaw, speed=None, wait=True)
        if code != 0:
            messagebox.showerror("Move Failed", f"Error code {code}")
            self._update_status(f"Move-to-pose error {code}")
        else:
            self._update_status(f"Moved to [{x:.1f},{y:.1f},{z:.1f},{roll:.1f},{pitch:.1f},{yaw:.1f}]")
            # Refresh the display & plot
            self.update_position_display()


    def set_joint_angles(self):
        """
        Set angles to arm joints to move the robot
        """
        labels   = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
        # You can preset defaults to current joint angles:
        _ , current = self.ctrl.get_joint_angles()
        defaults = current if current else [0]*6

        vals = self._ask_six_values("Set Joint Angles", labels, defaults)
        if not vals:
            print("Set joint angles canceled.")
            return
        
        # nicevalidate against joint_limits
        for i, angle in enumerate(vals, start=1):
            mn, mx = self.ctrl.joint_limits[i-1]
            if angle < mn or angle > mx:
                print(f"    ▶ Joint{i}={angle}° out of limit [{mn},{mx}]. Aborting.")
                return

        print(f"\nMoving to joint angles: {vals}")
        code = self.ctrl.move_joint(vals, speed=None, wait=True)
        self.update_position_display()

        if code == 0:
            print(" Joint move successful.")
        else:
            print(f" Joint move failed (error {code}).")
            

    def circle_move_action(self):
        """
        GUI‐triggered action to perform a circular move.
        Asks the user for two 6-D poses and the arc percentage,
        then calls controller.circle_move().
        """
        # 1) Gather Pose 1
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        # default to current TCP for pose1
        _ , current = self.ctrl.get_position()
        defaults = current if current else [0,0,0,0,0,0]
        p1 = self._ask_six_values("Circle Move – Pose 1 (via-point)", labels, defaults)
        if not p1:
            self._update_status("Circle Move canceled at Pose 1.")
            return

        # 2) Gather Pose 2
        # default to same as pose1
        p2 = self._ask_six_values("Circle Move – Pose 2 (end-point)", labels, p1)
        if not p2:
            self._update_status("Circle Move canceled at Pose 2.")
            return

         # 3) Ask for percent via a simple dialog
        percent = sd.askfloat(
            title="Circle Sweep Percentage",
            prompt="Enter circle sweep % (0–100):",
            initialvalue=50.0,
            minvalue=0.0,
            maxvalue=100.0,
            parent=self.root
        )
        if percent is None:
            # User cancelled the dialog
            self._update_status("Circle Move cancelled (no percentage).")
            return

        # 4) Perform the circular move
        self._update_status(f"Executing circle via {p1}, to {p2}, {percent}% …")
        ret = self.ctrl.circle_move(p1, p2, percent=percent, speed=None, wait=True)
        self.update_position_display()

        # 5) Report result
        if ret == 0:
            self._update_status(f"Circle move succeeded ({percent}%).")
        else:
            self._update_status(f"❌ Circle move failed with code {ret}.")


    def health_conditions_action(self):
        """
        GUI callback: fetch temperatures, voltages, currents and show in a dialog.
        """
        data = self.ctrl.health_conditions()
        temps = data.get("temps")
        volts = data.get("volts")
        amps  = data.get("amps")

        if temps is None and volts is None and amps is None:
            mb.showerror("Health Conditions", "Failed to read any health data.")
            return

        # Build a neat multi‐line string
        lines = ["Servo | Temp (°C) | Volt (V) | Curr (A)"]
        lines.append("-" * 32)
        n = max(len(temps or []), len(volts or []), len(amps or []))
        for i in range(n):
            t = f"{temps[i]:>6.1f}" if temps else "   N/A"
            v = f"{volts[i]:>7.2f}" if volts else "   N/A"
            a = f"{amps[i]:>6.2f}"  if amps  else "   N/A"
            lines.append(f"  {i+1:>2d}  |{t}     |{v}    |{a}")

        mb.showinfo("Health Conditions", "\n".join(lines))
        # Also update status bar if you like:
        self._update_status("Health conditions retrieved.")



    def set_tool_offset_action(self):
        if not self.ctrl.laser_state:
            self._update_status("Point Tool At cancelled, tool not activated.")
            return
        
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        defaults = [0, 0, 100, 0, 0, 0]  # e.g. tip is 100 mm along flange Z
        vals = self._ask_six_values("Set Tool Offset (flange→tip)", labels, defaults)
        if not vals:
            self._update_status("Tool offset cancelled.")
            return
        self.ctrl.set_tool_offset(*vals)
        self._update_status(f"Tool offset set to {vals}")
        self.update_position_display()

    def move_tool_to_action(self):
        if not self.ctrl.laser_state:
            self._update_status("Point Tool At cancelled, tool not activated.")
            return
        labels   = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        defaults = [0, 0, 0, 0, 0, 0]
        vals = self._ask_six_values("Move Tool To (world)", labels, defaults)
        if not vals:
            self._update_status("Move Tool To cancelled.")
            return
        ret = self.ctrl.move_tool_to(*vals)
        if ret == 0:
            self._update_status(f"Tool moved to {vals}")
        else:
            self._update_status(f"Tool move failed (code {ret})")
        self.update_position_display()


    def point_tool_at_action(self):

        if not self.ctrl.laser_state:
            self._update_status("Point Tool At cancelled, tool not activated.")
            return
        try:
            txt = sd.askstring(title="Point Tool At", prompt="Enter target point as X,Y,Z:", initialvalue="0,0,700", parent=self.root)
            point = [float(v) for v in txt.split(",")]
            if len(point) != 3:
                raise ValueError
        except ValueError:
            self._update_status("Invalid target format; use X,Y,Z.")
            return
        ret = self.ctrl.point_laser_at(point)
        if ret == 0:
            self._update_status(f"Tool pointed at {point}")
        else:
            self._update_status(f"Point Tool At failed (code {ret})")

        self.update_position_display()


    def get_tool_pose_action(self):
        """
        GUI callback: fetch the tool‐tip pose (world frame)
        via ctrl.get_tool_pose() and display it.
        """
        try:
            pose = self.ctrl.get_tool_pose()  # [x,y,z,roll,pitch,yaw]
        except Exception as e:
            mb.showerror("Tool Pose Error", f"Failed to get tool pose:\n{e}")
            self._update_status("Error reading tool pose")
            return

        x, y, z, roll, pitch, yaw = pose
        mb.showinfo(
            "Tool Pose",
            f"Tool tip pose (world frame):\n\n"
            f"X     = {x:.1f} mm\n"
            f"Y     = {y:.1f} mm\n"
            f"Z     = {z:.1f} mm\n\n"
            f"Roll  = {roll:.1f}°\n"
            f"Pitch = {pitch:.1f}°\n"
            f"Yaw   = {yaw:.1f}°"
        )
        self._update_status(f"Tool pose: X={x:.1f}, Y={y:.1f}, Z={z:.1f}, "f"R={roll:.1f}, P={pitch:.1f}, Y={yaw:.1f}")
        # Optionally refresh the main display too
        self.update_position_display()