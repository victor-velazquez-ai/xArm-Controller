import time
from xarm.wrapper import XArmAPI
import math
import numpy as np
import random

class DummyArm:
    """A dummy xArm API for simulation mode (mimics XArmAPI interface)."""
    def __init__(self, dof=6):
        self.dof = dof
        # Assume starting at "home" (all joints 0). Define a default pose (x,y,z,roll,pitch,yaw).
        self.position = [0, 0, 0, 0, 0, 0]   # current Cartesian pose (for simplicity).
        self.joint_angles = [0]*dof          # current joint angles (all zeros at home).
        self.is_moving_flag = False
        self.state = 0   # 0 = normal, other values could indicate paused/stopped states.
        print("[SIM] DummyArm initialized (DOF=%d)" % dof)

                # NEW: Path planning configuration
        self.cone_center = [0, 0, 0, 0, 0, 0]
        self.home_point = [0, 0, 0, 0, 0, 0]
        self.variable_parameters = {
            "default_speed": 100,
            "default_acc": 1000,
            "vertical_angle": 25,
            "radious_cone": (300, 500),
            "safety_margin": 20
        }
        self.joint_limits = [
            (-360, 360),   # J1
            (-125, 125),   # J2
            (-60, 200),    # J3
            (-185, 185),   # J4
            (-125, 125),   # J5
            (-360, 360),   # J6
        ]

        print("[SIM] DummyArm initialized (DOF=%d)" % dof)

    def connect(self, *args, **kwargs):
        print("[SIM] Connect called (no action needed for DummyArm).")
        return 0
    
    def disconnect(self):
        print("[SIM] Disconnect called (no action needed for DummyArm).")
        return 0

    def set_cone_center(self, x, y, z, roll, pitch, yaw):
        self.cone_center = [x, y, z, roll, pitch, yaw]
        print(f"[SIM] Cone center set to: {self.cone_center}")

    def set_home_point(self, x, y, z, roll, pitch, yaw):
        if z != self.cone_center[2]:
            print("[SIM] Warning: Home Z must match cone center Z. Adjusting to match.")
            z = self.cone_center[2]
        self.home_point = [x, y, z, roll, pitch, yaw]
        print(f"[SIM] Home point set to: {self.home_point}")

    def go_home_point(self):
        x, y, z, roll, pitch, yaw = self.home_point
        print("[SIM] Moving to home point...")
        self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw,
                          speed=self.variable_parameters["default_speed"],
                          mvacc=self.variable_parameters["default_acc"],
                          wait=True, motion_type=1)
        
    def move_to_cartesian(self, x, y, z, roll, pitch, yaw, speed=None, wait=True):
        """Dummy equivalent of set_position(motion_type=1)."""
        if speed is None:
            speed = self.variable_parameters["default_speed"]
        return self.set_position(
            x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw,
            speed=speed, mvacc=self.variable_parameters["default_acc"],
            wait=wait, motion_type=1
        )

    def move_joint(self, joint_angles, speed=None, wait=True):
        """Dummy equivalent of set_servo_angle for all joints."""
        if speed is None:
            speed = self.variable_parameters["default_speed"]
        return self.set_servo_angle(
            servo_id=8,                # 8 indicates all joints
            angle=joint_angles,
            speed=speed,
            mvacc=self.variable_parameters["default_acc"],
            wait=wait
        )

    def move_relative(self, dx=0, dy=0, dz=0,
                      droll=0, dpitch=0, dyaw=0,
                      speed=None, wait=True):
        """Dummy equivalent of set_position(..., relative=True)."""
        if speed is None:
            speed = self.variable_parameters["default_speed"]
        return self.set_position(
            x=dx, y=dy, z=dz,
            roll=droll, pitch=dpitch, yaw=dyaw,
            speed=speed, mvacc=self.variable_parameters["default_acc"],
            relative=True, wait=wait, motion_type=1
        )

    def get_parameter(self, param_name):
        return self.variable_parameters.get(param_name, f"[SIM] Parameter '{param_name}' not found.")

    def set_parameter(self, param_name, value):
        if param_name in self.variable_parameters:
            self.variable_parameters[param_name] = value
            print(f"[SIM] Updated '{param_name}' to {value}")
        else:
            print(f"[SIM] Parameter '{param_name}' not found. Available: {list(self.variable_parameters.keys())}")
    # The following methods mimic the real arm's API:

    def go_home(self, wait=True):
        """Dummy go to home_point (wrapper around go_home_point)."""
        return self.go_home_point()
    
    def careful_movement(self, desired_pose):
        """
        Perform a low-level movement that secures no kinematic error will be encountered.
        Here we simply call move_to_cartesian on the pose.
        """
        x, y, z, roll, pitch, yaw = desired_pose
        print("[SIM] careful_movement to", desired_pose)
        return self.move_to_cartesian(x, y, z, roll, pitch, yaw, wait=True)


    def get_joint_angles(self):
        """Return current joint angles."""
        return self.get_servo_angle()

    def set_tool_output(self, io_num, value):
        """Dummy equivalent of set_tgpio_digital."""
        return self.set_tgpio_digital(io_num, value, sync=True)

    def activate_laser(self, on=True):
        """Convenience: turn simulated laser on/off."""
        val = 1 if on else 0
        return self.set_tool_output(io_num=0, value=val)
    
    def motion_enable(self, enable=True, servo_id=None):
        print(f"[SIM] Motion {'enabled' if enable else 'disabled'} for all servos.")
        return 0
    
    def set_mode(self, mode):
        print(f"[SIM] Mode set to {mode}.")
        return 0
    
    def set_state(self, state):
        self.state = state
        print(f"[SIM] State set to {state}.")
        return 0
    
    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None,
                     speed=None, mvacc=None, mvtime=None, relative=False, is_radian=None,
                     wait=False, timeout=None, **kwargs):
        # Simulate moving to the given position (update internal position state).
        # If relative, add to current position:
        if relative:
            # Use 0 if any coordinate is None
            x = x or 0; y = y or 0; z = z or 0
            roll = roll or 0; pitch = pitch or 0; yaw = yaw or 0
            # Update relative
            self.position[0] += x
            self.position[1] += y
            self.position[2] += z
            self.position[3] += roll
            self.position[4] += pitch
            self.position[5] += yaw
        else:
            # If absolute, replace only given coordinates (None means keep current)
            if x is not None:    self.position[0] = x
            if y is not None:    self.position[1] = y
            if z is not None:    self.position[2] = z
            if roll is not None: self.position[3] = roll
            if pitch is not None:self.position[4] = pitch
            if yaw is not None:  self.position[5] = yaw
        # For simulation, we won't calculate joint angles via IK; just assume success.
        self.is_moving_flag = True
        print(f"[SIM] Moving to position: {self.position} (speed={speed})")
        # Simulate motion time delay based on speed (if provided)
        if wait:
            time.sleep(0.5)  # simulate some delay
        self.is_moving_flag = False
        return 0  # return code 0 = success
    
    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None,
                        mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, radius=None):
        # Simulate joint angle movement. If servo_id is None or 8, angle should be list for all joints.
        if servo_id is None or servo_id == 8:
            if angle is None:
                return 0
            # angle expected to be a list of length = DOF
            if isinstance(angle, (list, tuple)) and len(angle) >= self.dof:
                target_angles = list(angle)[:self.dof]
            else:
                print("[SIM] Invalid angle list for set_servo_angle.")
                return -1
        else:
            # Move single joint
            idx = servo_id - 1  # servo_id is 1-indexed
            target_angles = self.joint_angles.copy()
            if idx < 0 or idx >= self.dof:
                print(f"[SIM] Invalid servo_id {servo_id}.")
                return -1
            if angle is None:
                return 0
            target_angles[idx] = angle
        # Update joint angles
        if relative:
            # add relative offset to each joint
            self.joint_angles = [cur + tgt for cur, tgt in zip(self.joint_angles, target_angles)]
        else:
            self.joint_angles = target_angles
        self.is_moving_flag = True
        print(f"[SIM] Moving joints to angles: {self.joint_angles} (speed={speed})")
        if wait:
            time.sleep(0.5)
        self.is_moving_flag = False
        return 0
    
    def get_position(self, is_radian=None):
        # Return current Cartesian position (optionally convert radian to deg if needed).
        return self.position.copy()
    
    def get_servo_angle(self, is_radian=None):
        # Return current joint angles (optionally in radians).
        return self.joint_angles.copy()
    
    def get_state(self):
        return self.state
    
    def get_is_moving(self):
        # Return whether a motion is currently in progress.
        return 1 if self.is_moving_flag else 0
    
    def clean_error(self):
        """
        Simulate clearing all errors. Always succeeds.
        """
        print("[SIM] clean_error called – errors cleared.")
        return 0

    def clean_warn(self):
        """
        Simulate clearing all warnings. Always succeeds.
        """
        print("[SIM] clean_warn called – warnings cleared.")
        return 0
    
    def emergency_stop(self):
        # In real robot, stops motion immediately. Here just flag as stopped.
        self.is_moving_flag = False
        print("[SIM] Emergency stop triggered! (Simulation mode)")
        return 0
    
    def set_tgpio_digital(self, ionum, value, delay_sec=None, sync=True):
        # Simulate setting a tool digital output.
        print(f"[SIM] Tool GPIO {ionum} set to {value} (sync={sync})")
        return 0
    
    def read_path_file(self, file_path):
        """
        Reads a path from a .txt file where each line contains a pose in the format: x,y,z,roll,pitch,yaw;
        Returns: A list of pose lists: [[x, y, z, roll, pitch, yaw], ...]
        """
        poses = []
        try:
            with open(file_path, 'r') as f:
                for line in f:
                    line = line.strip().rstrip(';')     # Clean up line
                    if not line:
                        continue                        #skip if empty or just semicolone
                    # Parse numbers
                    parts = line.split(',')             #generate each list
                    if len(parts) != 6:
                        print(f"Warning: Skipping malformed line: {line}")      #skip if pose malformed 
                        continue
                    pose = [float(p.strip()) for p in parts]        #convert to floats
                    poses.append(pose)      
        except FileNotFoundError:
            print(f"Error: File '{file_path}' not found.")
        except Exception as e:
            print(f"Error reading file: {e}")
        return poses


    def point_laser(self, cone_point, roll: float = 0.0, speed: float = None, wait: bool = True):
        """
        Rotate the end effector in place so its Z-axis points at `cone_point`.
        Position (X,Y,Z) stays the same.
        
        """
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        current = self.get_position()  
        x_e, y_e, z_e, _, _, _ = current

        x_c, y_c, z_c = cone_point
        dx, dy, dz = x_c - x_e, y_c - y_e, z_c - z_e

        yaw = math.degrees(math.atan2(dy, dx))

        horiz = math.hypot(dx, dy)
        pitch = math.degrees(math.atan2(dz, horiz))

        pose = [x_e, y_e, z_e, roll, pitch, yaw]
        return self.move_to_cartesian(*pose, speed=speed, wait=wait)



    def excecute_path(self, poses, cone_point, roll=0.0, speed=None, wait=True):
        """
        For each pose: go_home_point → move_to_cartesian → point_laser.
        Finally go home.
        """
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        for idx, p in enumerate(poses, start=1):
            print(f"[SIM Path] Segment {idx}: home → {p} → point")
            self.go_home_point()
            self.move_to_cartesian(*p, speed=speed, wait=wait)
            self.point_laser(cone_point, roll=roll, speed=speed, wait=wait)

        print("[SIM Path] Done; returning to home.")
        self.go_home_point()


    def relax_joints(self, speed=None, wait=True):
        """Sequentially move each joint back to 0°."""
        if speed is None:
            speed = self.variable_parameters["default_speed"]
        angles = self.joint_angles.copy()
        for idx, angle in enumerate(angles, start=1):
            if abs(angle) < 1e-3:
                continue
            print(f"[SIM Relax] J{idx}: {angle:.1f}° → 0°")
            self.set_servo_angle(servo_id=idx, angle=0.0, speed=speed, mvacc=self.variable_parameters["default_acc"], wait=wait)
        print("[SIM Relax] All joints at zero.")


    # Generate proposed waypoint function
    def propose_intermediate(p1, p2, z_lift=50, roll_delta=0, pitch_delta=0, yaw_smooth=True):
        """
        Generate a single intermediate 6-DOF waypoint between p1 and p2, intended to be safer:
        XY at midpoint , Z = max(p1.z, p2.z) + z_lift ,  roll/pitch at midpoint + optional small deltas, yaw halfway between with proper wrapping if yaw_smooth=True

        Returns: A new pose [x, y, z, roll, pitch, yaw].
        """
        # 1) Midpoint in XY
        xm = (p1[0] + p2[0]) / 2.0
        ym = (p1[1] + p2[1]) / 2.0

        # 2) Lifted Z
        zm = max(p1[2], p2[2]) + z_lift

        # 3) Roll & Pitch halfway + deltas
        roll_m  = (p1[3] + p2[3]) / 2.0 + roll_delta
        pitch_m = (p1[4] + p2[4]) / 2.0 + pitch_delta

        # 4) Yaw interpolation (with wrapping)
        y1, y2 = p1[5], p2[5]
        if yaw_smooth:
            # Compute shortest delta
            dy = (y2 - y1 + 180) % 360 - 180
            yaw_m = y1 + dy / 2.0
        else:
            yaw_m = (y1 + y2) / 2.0

        # Normalize yaw to [-180,180)
        yaw_m = ((yaw_m + 180) % 360) - 180

        return [xm, ym, zm, roll_m, pitch_m, yaw_m]
    


    def move_circle(self, pose1, pose2, percent=50.0, speed=None, wait=True):
        """
        Simulate a circular arc from current self.position (p0) through pose1 to pose2,
        sweeping `percent`% of the full circle, broken into small linear segments.
        Updates self.position (and orientation) on each step so your GUI will reflect the motion.
        """
        # Defaults
        if speed is None:
            speed = self.variable_parameters["default_speed"]


        # Extract start (p0), via (p1), end (p2)
        p0 = np.array(self.position[:3])
        p1 = np.array(pose1[:3])
        p2 = np.array(pose2[:3])
        p0_roll, p0_pitch, p0_yaw = self.position[3:6]

        # 1) Compute 2D circle center & radius in the plane of p0,p1,p2
        def circle_center_2d(a, b, c):
            d = 2 * (a[0]*(b[1]-c[1]) + b[0]*(c[1]-a[1]) + c[0]*(a[1]-b[1]))
            ux = ((a[0]**2 + a[1]**2)*(b[1]-c[1])
                  + (b[0]**2 + b[1]**2)*(c[1]-a[1])
                  + (c[0]**2 + c[1]**2)*(a[1]-b[1])) / d
            uy = ((a[0]**2 + a[1]**2)*(c[0]-b[0])
                  + (b[0]**2 + b[1]**2)*(a[0]-c[0])
                  + (c[0]**2 + c[1]**2)*(b[0]-a[0])) / d
            return np.array([ux, uy])

        a2, b2, c2 = p0[:2], p1[:2], p2[:2]
        center2 = circle_center_2d(a2, b2, c2)
        radius = np.linalg.norm(a2 - center2)

        # 2) Angles for arc
        start_ang = math.atan2(a2[1] - center2[1], a2[0] - center2[0])
        total_sweep = 2 * math.pi * (percent / 100.0)

        # 3) Orientation endpoints
        r1, p1_pitch, p1_yaw = pose1[3], pose1[4], pose1[5]
        r2, p2_pitch, p2_yaw = pose2[3], pose2[4], pose2[5]

        # 4) Break into steps
        steps = max(int(36 * (percent/100.0)), 6)
        delay = 0.5 if wait else 0.0  # mimic set_position delay

        for i in range(1, steps+1):
            frac = i / steps
            theta = start_ang + total_sweep * frac

            # new XY on circle
            x = center2[0] + radius * math.cos(theta)
            y = center2[1] + radius * math.sin(theta)
            # linear interp Z between p0.z and p2.z
            z = p0[2] * (1-frac) + p2[2] * frac

            # interpolate orientation (simple linear interp)
            roll = p0_roll * (1-frac) + r2 * frac
            pitch = p0_pitch * (1-frac) + p2_pitch * frac
            # yaw needs shortest‐path interpolation
            dy = ((p2_yaw - p0_yaw + 180) % 360) - 180
            yaw = p0_yaw + dy * frac

            # update internal pose via set_position:
            self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, wait=wait, motion_type=1)
            if delay:
                time.sleep(delay)

        # final ensure exact end-pose
        self.set_position(x=pose2[0], y=pose2[1], z=pose2[2], roll=pose2[3], pitch=pose2[4], yaw=pose2[5],speed=speed, wait=True, motion_type=1)
        print(f"[SIM] move_circle completed to {pose2} ({percent}% sweep).")
        return 0
    
    
    def temperatures(self):
        """Return simulated temperatures for each of the 6 servos (°C)."""
        # e.g. around 40–60°C
        return [round(random.uniform(40, 60), 1) for _ in range(self.dof)]

    def voltages(self):
        """Return simulated voltages for each of the 6 servos (V)."""
        # e.g. around 24V nominal
        return [round(random.uniform(23, 25), 2) for _ in range(self.dof)]

    def currents(self):
        """Return simulated currents for each of the 6 servos (A)."""
        # e.g. around 1–4A
        return [round(random.uniform(1, 4), 2) for _ in range(self.dof)]
    

    def health_conditions(self):
        """
        Query the arm for temperatures, voltages, and currents.
        Returns a dict with three lists keyed by "temps", "volts", "amps".
        """
        # 1) Read from the underlying API
        try:
            temps = self.temperatures()
        except Exception:
            temps = None

        try:
            volts = self.voltages()
        except Exception:
            volts = None

        try:
            amps  = self.currents()
        except Exception:
            amps  = None

        return {
            "temps": temps,
            "volts": volts,
            "amps":  amps
        }
    

    
    def get_inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        """
        Dummy IK: returns the current joint angles as “target” for any Cartesian pose.
        A real IK solver would compute the correct target_joints for [x,y,z,roll,pitch,yaw].
        """
        return 0, self.joint_angles.copy()

    def careful_movement(self, desired_pose, speed=None, mvacc=None, wait=True):
        """
        Joint-by-joint movement to the desired Cartesian pose:
          1) Query dummy IK for target_joint angles
          2) Sequentially move each joint via set_servo_angle
        """
        import time

        # 1) Use default speed/acc if not provided
        if speed is None:
            speed = self.variable_parameters["default_speed"]
        if mvacc is None:
            mvacc = self.variable_parameters["default_acc"]

        # 2) Read current joint angles
        current_joints = self.get_servo_angle()
        if len(current_joints) != self.dof:
            print("[SIM] Error: could not read current joint angles")
            return -1

        # 3) Get “target” joints via dummy IK
        x, y, z, roll, pitch, yaw = desired_pose
        code, target_joints = self.get_inverse_kinematics(x, y, z, roll, pitch, yaw)
        if code != 0:
            print(f"[SIM] IK failed with code {code}")
            return code

        # 4) Move each joint one at a time
        for idx, (cur, tgt) in enumerate(zip(current_joints, target_joints), start=1):
            if abs(tgt - cur) < 1e-3:
                continue
            print(f"[SIM] careful_movement J{idx}: {cur:.1f}° → {tgt:.1f}°")
            ret = self.set_servo_angle(
                servo_id=idx,
                angle=tgt,
                speed=speed,
                mvacc=mvacc,
                wait=wait
            )
            if ret != 0:
                print(f"[SIM] Joint {idx} move failed (code {ret})")
                return ret

            # small delay to simulate sequential motion
            time.sleep(0.1)

        print("[SIM] careful_movement complete.")
        return 0