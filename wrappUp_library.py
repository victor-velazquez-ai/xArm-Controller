"""
Author: Victor Velazquez 
"""

import os
import sys
import time
import math
import numpy as np
sys.path.append(os.path.join(os.path.dirname(__file__), '../../..'))
import scipy.spatial.transform as st  # Ensure this is at the top of comet_dev.py
import json
from xarm.wrapper import XArmAPI
from dummy_arm import DummyArm

class XArmController:
    """High-level controller for xArm6 robot supporting simulation and real modes."""
    def __init__(self, ip: str = None, simulate: bool = False, dof: int = 6):
        """
        Initialize the xArm controller.
        :param ip: IP address of the xArm controller (for real robot). Not used in simulation mode.
        :param simulate: If True, use a simulated arm (no hardware required).
        :param dof: Degrees of freedom of the arm (default 6 for xArm6).
        """
        self.simulate = simulate
        self.dof = dof

        print("Trying to connect to Robot xARM6 with IP: ", ip)
        if simulate:
            print("simulation")
            self.arm = DummyArm(dof=dof)

        else:
            if ip is None:
                raise ValueError("Robot IP must be provided for real robot mode.")
            self.arm = XArmAPI(ip)  # Connect to the robot's controller
        
        if not simulate:
            # Ensure connection (in case do_not_open was used or for clarity):
            try:
                self.arm.connect()  # connect if not already connected;
                self.connected =True
            except AttributeError:
                pass

            if self.arm.warn_code != 0:
                self.arm.clean_warn()
            if self.arm.error_code != 0:
                self.arm.clean_error()

        self.connected = True
        self.arm.motion_enable(enable=True)        # power on servos
        self.arm.set_mode(0)                # set mode to position control mode (0)&#8203;:contentReference[oaicite:8]{index=8}
        self.arm.set_state(state=0)             # set state to 0 (ready) so the arm can move&#8203;:contentReference[oaicite:9]{index=9}

        self.safe_pose = [0,0,0,0,0,0]
        self.laser_state = False            #Stores laser state True if On False if Off
        self.last_error = 0                 # Store last error code or warning
        self.cone_center = [0,0,0,0,0,0]    # [x,y,z,roll,pitch,yaw]
        self.home_point = [0,0,0,0,0,0]
        self.T_tcp_tool = np.eye(4)         # Tool transformation matrix from EE
        self.collision_sensitivity = -1
        self.collision_status = True        
        self.variable_parameters = {
            "ip": ip,
            "vertical_angle": 25,       # in degrees, for example
            "radious_cone": 500,        # in mm, tuple of (min_radius, max_radius)
            "safety_margin": 50,        # in mm, vertical or radial offset to stay clear of singularities
            "default_speed": 500,        # max 1,000
            "default_acc": 15000,           # maximum 50,000
            "def_joint_speed": 100,         #max aproximately 180
            "def_joint_acc": 2000           #1000 or 3k?
            }
        self.joint_limits = [                   #Not used
            (-360, 360),   # J1
            (-125, 125),   # J2
            (-60, 200),    # J3
            (-185, 185),   # J4
            (-125, 125),   # J5
            (-360, 360),   # J6
        ]

        print("XArmController initialized")

    def connect(self):
        """
        Establish a connection to the robotic arm, clear any existing warnings/errors,
        and update the connection status flag.
        """
        try:
            # Attempt to connect the arm (does nothing if already connected)
            self.arm.connect()

            # Clear any active warning codes
            if self.arm.warn_code != 0:
                self.arm.clean_warn()

            # Clear any active error codes
            if self.arm.error_code != 0:
                self.arm.clean_error()

            self.connected = True

        except AttributeError:
            pass

            
    def disconnect(self):
        """Safely disconnect from the robot (disable motors and close connection)."""
        try:
            # self.arm.set_servo_detach()  # (if needed, not all SDK versions require this)
            self.arm.set_state(4)  # set state to 4 (stop) before disconnecting, if supported
        except Exception:
            pass

        self.arm.disconnect()
        print("Disconnected from xArm.")

    def enable_motors(self):
        """
        set mode to enable
        """
        self.arm.clean_error() 
        self.connected = True
        self.arm.motion_enable(enable=True)        # power on servos
        self.arm.set_mode(0)                # set mode to position control mode (0)&#8203;:contentReference[oaicite:8]{index=8}
        self.arm.set_state(state=0)
        print("enable motors")

    def reset(self):
        """
        Reset the robotic arm's motion settings to their default speed and acceleration values.
        """
        # Retrieve default parameters from configuration
        speed = self.variable_parameters.get("default_speed")
        acc = self.variable_parameters.get("default_acc")

        # Invoke the arm's reset with default motion parameters
        self.arm.reset(speed=speed, mvacc=acc)

    def disable_motors(self):
        """
        set mode to disable
        """
        self.arm.motion_enable(enable=False) 
        self.arm.set_state(4)  # 4 might represent stop state in xArm
        print("disable motors")

    def enable_manual_mode(self):
        """
        set mode to enable
        """
        self.arm.set_mode(2)
        self.arm.motion_enable(enable=True)
        print("Manual mode activated, motors off")

    def set_speeds(self, default_speed: float = None, default_acc: float = None, def_joint_speed: float = None,def_joint_acc: float = None) -> None:
        """
        Update the controller’s default speeds and accelerations.

        :param default_speed:    new default Cartesian speed (mm/s or SDK units)
        :param default_acc:      new default Cartesian acceleration (mm/s^2 or SDK units)
        :param def_joint_speed:  new default joint speed (deg/s or SDK units)
        :param def_joint_acc:    new default joint acceleration (deg/s^2 or SDK units)
        """
        # Cartesian speed
        if default_speed is not None:
            try:
                val = float(default_speed)
                if val < 0:
                    raise ValueError
            except Exception:
                print(f"[set_speeds] Invalid default_speed: {default_speed}")
            else:
                self.variable_parameters["default_speed"] = val
                print(f"[set_speeds] default_speed set to {val}")

        # Cartesian acceleration
        if default_acc is not None:
            try:
                val = float(default_acc)
                if val < 0:
                    raise ValueError
            except Exception:
                print(f"[set_speeds] Invalid default_acc: {default_acc}")
            else:
                self.variable_parameters["default_acc"] = val
                print(f"[set_speeds] default_acc set to {val}")

        # Joint speed
        if def_joint_speed is not None:
            try:
                val = float(def_joint_speed)
                if val < 0:
                    raise ValueError
            except Exception:
                print(f"[set_speeds] Invalid def_joint_speed: {def_joint_speed}")
            else:
                self.variable_parameters["def_joint_speed"] = val
                print(f"[set_speeds] def_joint_speed set to {val}")

        # Joint acceleration
        if def_joint_acc is not None:
            try:
                val = float(def_joint_acc)
                if val < 0:
                    raise ValueError
            except Exception:
                print(f"[set_speeds] Invalid def_joint_acc: {def_joint_acc}")
            else:
                # store under a new key; if not present previously, create it
                self.variable_parameters["def_joint_acc"] = val
                print(f"[set_speeds] def_joint_acc set to {val}")

    def set_cone_center(self, x, y, z, roll, pitch, yaw):
        """
        Sets the cone center position and orientation.
        """
        self.cone_center = [x, y, z, roll, pitch, yaw]
        print(f"Cone center set to: {self.cone_center}")

    def set_home_point(self, x, y, z, roll, pitch, yaw):
        """
        Sets the home point position and orientation.
        z must concide with cone center z (to do)
        """
        self.home_point = [x, y, z, roll, pitch, yaw]
        print(f"Home point set to: {self.home_point}")

    def go_home_point(self):
        """
        Move the robotic arm to its predefined home point in Cartesian coordinates.
        If the motion command fails, capture the error and abort further movements.
        """
        # Unpack the stored home coordinates and orientations
        x, y, z, roll, pitch, yaw = self.home_point

        # Command the arm to move to the specified Cartesian position
        code = self.move_to_cartesian(x, y, z, roll, pitch, yaw)

        # Check for motion errors (e.g., singularities, limit violations)
        if code != 0:
            # Store the error code for diagnostics
            self.last_error = code
            # Warn the user and halt any further motions
            print(f"Warning: move_to_cartesian returned error code {code}. Go home aborted.")

        # Return the motion status code (0 if successful)
        return code
        

    def get_parameter(self, param_name):
        """
        Retrieve the value of a parameter from the variable_parameters dictionary.
        """
        return self.variable_parameters.get(param_name, f"Parameter '{param_name}' not found.")

    def set_parameter(self, param_name, value):
        """
        Set or update the value of a parameter in the variable_parameters dictionary.
        """
        if param_name in self.variable_parameters:
            self.variable_parameters[param_name] = value
            print(f"Updated '{param_name}' to {value}")
        else:
            print(f"Parameter '{param_name}' not found. Use one of: {list(self.variable_parameters.keys())}")

    def move_to_cartesian(self, x, y, z, roll, pitch, yaw, speed = None, wait=False):
        """
        Move the robot to the specified Cartesian position and orientation.
        Uses linear move with automatic joint-space fallback if needed.
        :param wait: If True, function blocks until move is complete.
        """
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        # Call the SDK's position command with motion_type=1 for fallback planning&#8203;:contentReference[oaicite:10]{index=10}.
        #if self.laser_state:
        #    code = self.move_tool_to(x,y,z,roll,pitch,yaw)                                  #To check
        #else:
        code = self.arm.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw,
                                     speed=speed, mvacc=self.variable_parameters["default_acc"], 
                                     wait=wait, motion_type=1)
        if code != 0:
            # Handle motion error (e.g., singularity or limits). Log and stop further moves.
            self.last_error = code
            print(f"Warning: set_position returned error code {code}. Motion aborted.")

        return code

    def move_joint(self, joint_angles, speed=None, wait=False):
        """
        Move the robot to the specified joint angles (in degrees by default).
        :param joint_angles: list of target joint positions (length must match DOF, e.g. 6).
        :param speed: (optional) joint speed in °/s (or rad/s if using radians mode).
        :param wait: If True, wait for move to complete.
        """
        if speed is None:
            speed = self.variable_parameters["def_joint_speed"]

        code = self.arm.set_servo_angle(angle=joint_angles, speed=speed, 
                                        wait=wait)
        if code != 0:
            self.last_error = code
            print(f"Warning: set_servo_angle returned error code {code}. Motion aborted.")
        return code

    def move_relative(self, dx=0, dy=0, dz=0, droll=0, dpitch=0, dyaw=0, speed=None, wait=False):
        """
        Move the robot by a relative offset in Cartesian space.
        :param dx,dy,dz: relative translation in mm.
        :param droll,dpitch,dyaw: relative rotation in degrees.
        """
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        code = self.arm.set_position(x=dx, y=dy, z=dz, roll=droll, pitch=dpitch, yaw=dyaw, speed=speed, relative=True, wait=wait, motion_type=1)
        if code != 0:
            self.last_error = code
            print(f"Warning: relative move error code {code}.")
        return code

    def go_home(self, wait=False):
        """Move the robot to its home position (all joints to zero or preset home pose)."""
        # Use the built-in go home method if available:
        try:
            code = self.arm.move_gohome(wait=wait)

        except AttributeError:
            code = self.move_joint([0]*self.dof, wait=wait)     # If not available in some versions, fall back to joint move to [0]*dof:
        if code != 0:
            print(f"Warning: go_home returned error code {code}.")

        return code

    def emergency_stop(self):
        """Trigger an emergency stop – stop all motions immediately."""
        try:
            self.arm.emergency_stop()
        except AttributeError:
            # DummyArm or older SDK: just set state to stopped
            try:
                self.arm.set_state(4)  # 4 might represent stop state in xArm
            except Exception:
                pass
        print("!!! Emergency Stop executed !!!")

    def get_position(self):
        """Get the current Cartesian position [x,y,z,roll,pitch,yaw]."""
        pos = self.arm.get_position(is_radian=False)
        # Ensure the result is a list of 6 values (in case the SDK returns numpy array or tuple)
        return list(pos)

    def get_joint_angles(self):
        """Get current joint angles (in degrees by default)."""
        angles = self.arm.get_servo_angle(is_radian=False)
        #print("angles: ", angles)
        return list(angles)

    def set_tool_output(self, io_num: int, value: int):
        """
        Set a digital output on the tool (end-effector).
        :param io_num: which output (0 or 1 for xArm tool GPIO).
        :param value: 1 to activate (High), 0 to deactivate (Low).
        """
        code = self.arm.set_tgpio_digital(io_num, value, delay_sec=None, sync=True)
        if code != 0:
            print(f"Warning: set_tgpio_digital returned error code {code}.")
        else:
            print(f"Tool I/O {io_num} set to {value}.")
        return code

    # Convenience methods for specific tool actions:
    def activate_laser(self, on: bool = True):
        """Turn the laser ON or OFF using a tool digital output (assuming output 0 controls the laser)."""
        val = 1 if on else 0
        self.laser_state = on
        return self.set_tool_output(io_num=0, value=val)
    
    #Read txt file with the desired path of poses, and retrive it in a list of list, where each list has x,y,z,roll,pitch,yaw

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
                    if len(parts) != 3:
                        print(f"Warning: Skipping malformed line: {line}")      #skip if pose malformed 
                        continue
                    pose = [float(p.strip()) for p in parts]        #convert to floats
                    poses.append(pose)      
        except FileNotFoundError:
            print(f"Error: File '{file_path}' not found.")
        except Exception as e:
            print(f"Error reading file: {e}")
        return poses

    #special function to move without errors from the home safe point to points inside the cone surface. 
    def careful_movement(self, desired_pose: list, speed: float = None, wait: bool  = False) -> int:
        """
        Perform a low‐level, joint‐by‐joint movement to the desired Cartesian pose,
        to minimize risk of kinematic singularities or errors.
        
        :param desired_pose: [x, y, z, roll, pitch, yaw]
        :param speed:        joint‐space speed in °/s (defaults to default_speed)
        :param wait:         whether to wait for each joint move to finish
        :returns:            0 on success, nonzero on IK or motion error
        """
        # 1) Defaults
        if speed is None:
            speed = self.variable_parameters["def_joint_speed"]

        # 2) Read current joint angles
        current_joints = self.arm.get_servo_angle()
        if not current_joints or len(current_joints) < self.arm.dof:
            print("[ERR] Unable to read current joint angles")
            return -1

        # 3) Compute target joint angles via IK
        x, y, z, roll, pitch, yaw = desired_pose
        code, target_joints = self.arm.get_inverse_kinematics(x, y, z, roll, pitch, yaw)
        if code != 0:
            print(f"[ERR] IK failed with code {code}")
            return code

        # 4) Move each joint in sequence
        for idx, (cur_ang, tgt_ang) in enumerate(zip(current_joints, target_joints), start=1):
            # skip if already essentially at target
            if abs(tgt_ang - cur_ang) < 1e-3:
                continue

            print(f"[CARE] Moving Joint {idx}: {cur_ang:.2f}° → {tgt_ang:.2f}°")
            # Lower‐level servo API: move this single joint
            ret = self.arm.set_servo_angle(servo_id=idx,angle=tgt_ang,speed=speed,wait=wait)
            if ret != 0:
                print(f"[ERR] Joint {idx} move failed (code {ret})")
                return ret

        print("[CARE] Joint‐by‐joint motion complete.")
        return 0
    

    def safe_movement(self, target_pose: list[float], speed: float = None, wait: bool  = False, max_retries: int = 2) -> int:
        """
        Safely move from current pose to target_pose [x,y,z,roll,pitch,yaw].
        Strategy:
        1) Plan one or two intermediate waypoints (lifted midpoint).
        2) For each segment: try Cartesian linear; if error, retry joint-space; 
            if still error, tweak roll/pitch slightly and retry.
        3) Validate cone & joint limits before each attempt.
        """
        # 0) Defaults
        if speed is None:
            speed = self.variable_parameters["safe_speed"] = self.variable_parameters.get("safe_speed", 
                                                                                        self.variable_parameters["default_speed"] / 2)
        acc = self.variable_parameters["default_acc"]

        # 1) Gather current and target
        cur = self.arm.get_position()         # [x,y,z,roll,pitch,yaw]
        cx, cy, cz, cr, cp, cyaw = cur
        tx, ty, tz, tr, tp, tyaw = target_pose

        # 2) Build a lifted midpoint to avoid direct singularity
        mid_xy_z   = ((cx + tx)/2, (cy + ty)/2)
        mid_z      = max(cz, tz) + 50       # 50 mm lift
        mid_roll   = (cr + tr)/2
        mid_pitch  = (cp + tp)/2
        # shortest‐path yaw
        dyaw = ((tyaw - cyaw + 180) % 360) - 180
        mid_yaw    = cyaw + dyaw/2
        midpoint   = [mid_xy_z[0], mid_xy_z[1], mid_z, mid_roll, mid_pitch, mid_yaw]

        # 3) Build segments: [cur → midpoint → target]
        segments = [midpoint, target_pose]

        # 4) Loop segments
        #prev_pose = cur
        for seg_idx, seg_pose in enumerate(segments, start=1):
            x, y, z, roll, pitch, yaw = seg_pose

            # 4a) Pre‐check constraints
            self._check_cone_constraints(x, y, z)
            self._check_joint_limits(x, y, z, roll, pitch, yaw)

            # 4b) Try Cartesian linear first, with retries
            for attempt in range(max_retries + 1):
                mtype = 1 if attempt == 0 else 2   # first Cartesian, then joint‐space
                ret = self.arm.set_position(
                    x=x, y=y, z=z,
                    roll=roll, pitch=pitch, yaw=yaw,
                    speed=speed, mvacc=acc,
                    wait=wait,
                    motion_type=mtype
                )
                if ret == 0:
                    break  # success
                # On error: if joint‐space also failed and still attempts remain, tweak orientation
                if mtype == 2 and attempt < max_retries:
                    # small perturbation to pitch to escape singularity
                    pitch += (1 if attempt % 2 == 0 else -1) * 0.5
                    print(f"[CARE] Retrying segment{seg_idx} with slight pitch tweak → {pitch:.2f}")
                else:
                    print(f"[CARE] Segment{seg_idx} failed (mtype={mtype}, code={ret})")
            else:
                # all attempts exhausted
                return ret

            #prev_pose = seg_pose

        print("[CARE] careful_movement complete.")
        return 0

    def relax_joints(self, speed: float = None, wait: bool = False):   #todo check collision here 
        """
        Sequentially relax each joint back to 0° by issuing individual joint moves.
        Joints move in order J1 → J2 → … → Jn, one at a time.
        
        :param speed: joint speed in °/s (defaults to controller default)
        :param wait:  whether to wait for each joint move to complete
        """
        # Use default joint speed if none provided
        if speed is None:
            speed = 45 # deg/s
        self.arm.set_position(760.9, -100, 592, 90, -40, 0.2, is_radian=False, speed=self.variable_parameters["default_speed"], mvacc=self.variable_parameters["default_acc"], wait=False)
        self.arm.move_gohome(speed=speed)


    # Generate proposed waypoint function
    def propose_intermediate(p1, p2, z_lift=50, roll_delta=0, pitch_delta=0, yaw_smooth=True):
        """
        Generate a single intermediate 6-DOF waypoint between p1 and p2, intended to be safer:
        XY at midpoint , Z = max(p1.z, p2.z) + z_lift ,  roll/pitch at midpoint + optional small deltas, yaw halfway between with proper wrapping if yaw_smooth=True

        Args:
            p1, p2     : [x, y, z, roll, pitch, yaw] start/end poses
            z_lift     : mm added on top of the higher Z of p1/p2
            roll_delta : degrees to add to the averaged roll
            pitch_delta: degrees to add to the averaged pitch
            yaw_smooth : if True, chooses the shortest yaw path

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

    def set_self_collision_detection(self, on_off: bool) -> int:
        """
        Enable or disable self-collision detection in the controller.
        :param on_off: True to enable, False to disable.
        :return: API return code (0 on success).
        """
        
        code = self.arm.set_self_collision_detection(on_off)
        if code != 0:
            _, msg = self.arm.get_err_warn_msg()
            print(f"[set_self_collision_detection] Error {code}: {msg}")
        else:
            state = "enabled" if on_off else "disabled"
            print(f"[set_self_collision_detection] Self-collision detection {state}.")
        return code
    

    # Make the end efector point to the center!  calculate the pose orientation, and move joints to do so.
    def point_laser_(self, cone_point, roll: float = 0.0, speed: float = None, wait: bool = False):
        """
        Rotate the end effector in place so its Z-axis points at `cone_point`.
        Position (X,Y,Z) stays the same.
        
        :param cone_point: [x_c, y_c, z_c] target “look-at” point
        :param roll:      desired roll about the tool’s Z-axis (default = 0°)
        :param speed:     optional feedrate in mm/s
        :param wait:      whether to block until motion completes
        """
        # 0) If laser/tool activated
        #if self.laser_state:
        #    print("actually pointing the laser not the end effector")
        #    return self.point_laser_at(cone_point)

        # 1) Read current pose
        _ , current = self.get_position()  
        x_e, y_e, z_e, _, _, _ = current

        # 2) Compute direction vector to cone point
        x_c, y_c, z_c = cone_point
        dx, dy, dz = x_c - x_e, y_c - y_e, z_c - z_e

        # 3) Yaw  = angle in XY plane
        yaw = math.degrees(math.atan2(dy, dx))

        # 4) Pitch = angle above horizontal
        horiz = math.hypot(dx, dy)
        pitch = math.degrees(math.atan2(dz, horiz))

        # 5) Call your existing Cartesian move (linear + fallback)
        pose = [x_e, y_e, z_e, roll, pitch, yaw]

        return self.move_to_cartesian(*pose, speed=speed, wait=wait)
    

    def point_laser(self, cone_point, yaw: float = 0.0, speed: float = None, wait: bool = False):
        """
        Rotate the end effector in place so its Z-axis points at `cone_point`.
        Position (X,Y,Z) stays the same.
        
        :param cone_point: [x_c, y_c, z_c] target “look-at” point
        :param yaw:       desired yaw about the tool’s Z-axis (degrees, default = 0°)
        :param speed:     optional feedrate in mm/s
        :param wait:      whether to block until motion completes
        """
        # 1) Read current EE pose
        _, current = self.get_position()
        x_e, y_e, z_e, _, _, _ = current

        # 2) World‐frame direction to target
        x_c, y_c, z_c = cone_point
        dx, dy, dz = x_c - x_e, y_c - y_e, z_c - z_e
        length = math.sqrt(dx*dx + dy*dy + dz*dz)
        if length < 1e-8:
            raise ValueError("Cone point coincides with EE; cannot compute orientation.")

        # 3) Normalize
        dx /= length
        dy /= length
        dz /= length

        # 4) “Undo” the supplied yaw: rotate (dx,dy) by –yaw around Z
        success = False
        for yaw in range(0, 360, 1):
            yaw_rad = math.radians(yaw)
            cos_y = math.cos(yaw_rad); sin_y = math.sin(yaw_rad)
            vx =  cos_y*dx + sin_y*dy
            vy = -sin_y*dx + cos_y*dy
            vz = dz
            vy_clamped = max(-1.0, min(1.0, vy))
            phi = -math.asin(vy_clamped)
            cos_phi = math.cos(phi)
            if abs(cos_phi) < 1e-6:
                theta = 0.0
            else:
                theta = math.atan2(vx, vz)
            roll = math.degrees(phi)
            pitch = math.degrees(theta)

            # Test IK
            code_ik, _ = self.arm.get_inverse_kinematics([x_e, y_e, z_e, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
            if code_ik == 0:
                # Found a solution
                code_set = self.arm.set_position(x_e, y_e, z_e, roll, pitch, yaw, is_radian=False, speed=self.variable_parameters["default_speed"], mvacc=self.variable_parameters["default_acc"], wait=False)
                
                if code_set == 0:
                    print(f"Pointed successfully with yaw={yaw}, roll={roll:.1f}, pitch={pitch:.1f}")
                    success = True
                else:
                    _, msg = self.arm.get_err_warn_msg()
                    print(f"set_position failed for yaw={yaw}: {msg}")
                break
            else:
                # IK failed for this yaw; try next
                continue

        return code_set

    def get_orientation_2_points(self, desired_p, objective_2_point, yaw = 0.0):
        """
        get desired final position and orientation, s.t it alraedy points to objective
        :param desired_p: [x_e, y_e, z_e] 
        :param objective_2_point:       [x_c, y_c, z_c] 
        :param yaw: desired yaw about the tool’s Z-axis (degrees, default = 0°)
        return: final pose with desired orientation
        """
        # 1) get next position
        x_e, y_e, z_e = desired_p

        # 2) World‐frame direction to target
        x_c, y_c, z_c = objective_2_point
        dx, dy, dz = x_c - x_e, y_c - y_e, z_c - z_e
        length = math.sqrt(dx*dx + dy*dy + dz*dz)
        if length < 1e-8:
            raise ValueError("Cone point coincides with EE; cannot compute orientation.")

        # 3) Normalize
        dx /= length
        dy /= length
        dz /= length

        success = False
        for yaw in range(0, 360, 1):
            yaw_rad = math.radians(yaw)
            cos_y = math.cos(yaw_rad); sin_y = math.sin(yaw_rad)
            vx =  cos_y*dx + sin_y*dy
            vy = -sin_y*dx + cos_y*dy
            vz = dz
            vy_clamped = max(-1.0, min(1.0, vy))
            phi = -math.asin(vy_clamped)
            cos_phi = math.cos(phi)
            if abs(cos_phi) < 1e-6:
                theta = 0.0
            else:
                theta = math.atan2(vx, vz)
            roll = math.degrees(phi)
            pitch = math.degrees(theta)

            # Test IK
            code_ik, _ = self.arm.get_inverse_kinematics([x_e, y_e, z_e, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
            if code_ik == 0:
                # 7) Build the pose: [X, Y, Z, roll, pitch, yaw]
                #print(f"Pointed successfully with yaw={yaw}, roll={roll:.1f}, pitch={pitch:.1f}")
                pose = [x_e, y_e, z_e, roll, pitch, yaw]
                break
            else:
                print("No orientation could satisfy requirements")
                # IK failed for this yaw; try next
                continue

        return pose



    def excecute_path(self, poses: list, cone_point: list, yaw: float = 0.0, speed: float = None, wait: bool = False):
        """
        Execute a sequence of Cartesian waypoints, resetting to home_point before each leg,
        and at each waypoint orient the end-effector to point at cone_point.
        
        :param poses:      [[x,y,z,roll,pitch,yaw], …]  – Cartesian target poses
        :param cone_point: [x_c,y_c,z_c]                – the look-at target
        :param yaw:       float                         – desired yaw about tool Z
        :param speed:      float                        – feedrate in mm/s
        :param wait:       bool                         – block until each move completes
        """
        # 1) Preflight checks
        if not hasattr(self, 'home_point'):
            raise RuntimeError("home_point not set. Call set_home_point(...) first.")
        
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        # 2) Loop through each target pose
        for idx, p in enumerate(poses, start=1):
            time.sleep(1)
            x, y, z = p

            # Go back to home_point
            #print(f"[Path] Segment {idx}: returning to home point …")
            #self.go_home_point()
            #self.relax_joints() 

            print(f"[Path] Segment {idx}: moving to pose {p}")

            x, y, z, r, pch, yv = self.get_orientation_2_points(p,cone_point,yaw=yaw)

            self.move_to_cartesian(x, y, z, r, pch, yv, speed=speed, wait=wait)

            print(f"[Path] Segment {idx}: pointing at cone {cone_point}")
   
        #self.go_home_point()


        # 3) Final return home
        print("[Path] All segments done. Returning to home point.")
        self.relax_joints()    #to do


    def circle_move(self, pose1: list, pose2: list, percent: float = 50.0, speed: float = None, wait: bool = False):
        """
        High-level wrapper around arm.move_circle: Moves from current pose passing through pose 1 to pose 2
        :param pose1:  [x,y,z,roll,pitch,yaw] first via-point
        :param pose2:  [x,y,z,roll,pitch,yaw] second via-point
        :param percent: % of 360° circle to sweep (default=50)
        :param speed:  mm/s (defaults to self.default_speed)
        :param wait:   block until motion completes
        :return:       SDK return code (0=success)
        """
        # Use controller defaults if none provided
        if speed is None:
            speed = self.variable_parameters["default_speed"]

        # Delegate to the underlying SDK call
        return self.arm.move_circle(pose1=pose1, pose2=pose2, percent=percent, speed=speed, wait=wait)
    
    def clean_errors(self) -> bool:
        """
        Clear all errors and warnings on the robot.
        Calls the low-level API methods clean_error() and clean_warn().
        
        :return: True if both calls succeeded (return code 0), False otherwise.
        """
        # Clear any active errors
        err_code = self.arm.clean_error()
        if err_code != 0:
            print(f"⚠️ clean_error() returned code {err_code}")
        
        # Clear any active warnings
        warn_code = self.arm.clean_warn()
        if warn_code != 0:
            print(f"⚠️ clean_warn() returned code {warn_code}")
        
        success = (err_code == 0 and warn_code == 0)
        if success:
            print("✅ All errors and warnings cleared.")
        else:
            print("❌ Some clean calls failed; check robot status.")
        return success


    # (Additional tool methods like controlling a gripper could be added similarly.)

    def health_conditions(self):
        """
        Query the arm for temperatures, voltages, and currents.
        Returns a dict with three lists keyed by "temps", "volts", "amps".
        """
        # 1) Read from the underlying API
        try:
            temps = self.arm.temperatures
        except Exception:
            temps = None

        try:
            volts = self.arm.voltages
        except Exception:
            volts = None

        try:
            amps  = self.arm.currents
        except Exception:
            amps  = None

        try:
            _, safe_level = self.arm.get_safe_level()
        except Exception:
            safe_level = None

        return {
            "temps": temps,
            "volts": volts,
            "amps":  amps
        }
    
    def get_safe_level(self):
        """
        level: integer [0..5]. Higher numbers = stricter safety.
        """
        return self.arm.get_safe_level()
    
    def get_state(self):
        """
        1: in motion 2: sleeping 3: suspended 4: stopping
        """
        return self.arm.get_state()
    

    def get_mode(self):
        """return :
        0: position control mode
        1: servo motion mode
        2: joint teaching mode
        3: cartesian teaching mode (invalid)
        4: joint velocity control mode
        5: cartesian velocity control mode
        6: joint online trajectory planning mode 
        7: cartesian online trajectory planning mode 
        """
        return self.arm.get_reduced_mode()
    
    
    def set_safe_level(self, level: int):
        """
        Change the robot’s safe level.
        :param level: integer [0..6]. Higher numbers = stricter safety.
        :return: code  (0 == success; nonzero == API error)
        """
        # First, verify the arm is ready (mode=0, state=0). If not, re-enable it.
        _, m = self.arm.get_reduced_mode()
        _, s = self.arm.get_state()
        if m != 0 or s != 0:
            # Clear any shot‐through E-Stop or collision
            self.arm.clean_error()
            self.arm.set_mode(0)
            self.arm.set_state(0)

        code = self.arm.set_safe_level(level=level)
        if code != 0:
            # Print a helpful message
            _, msg = self.arm.get_err_warn_msg()
            print(f"[set_safe_level] Failed to set level to {level}. API error {code}: {msg}")

        else:
            print("Safe level set correctly")

        return code

    def set_collision_sensitivity(self, value: int, wait: bool = True) -> int:
        """
        Set the collision sensitivity level (0–5). 0 disables collision detection.
        :param value: integer 0 to 5
        :param wait: whether to wait for completion (usually True)
        :return: API return code (0 = success)
        """
        code = self.arm.set_collision_sensitivity(value, wait=wait)
        if code != 0:
            _, msg = self.arm.get_err_warn_msg()
            print(f"[set_collision_sensitivity] Error {code}: {msg}")
        else:
            if value == 0:
                print("[set_collision_sensitivity] Collision detection disabled (level 0).")
                self.collision_sensitivity = value
            else:
                print(f"[set_collision_sensitivity] Collision sensitivity set to level {value}.")
        return code


    ###Helper and extra functions

    def _check_cone_constraints(self, x: float, y: float, z: float):
        """
        Enforce the robot must stay within the vertical cone plus safety margin.
        Raises ValueError on violation.
        """
        # Cone center:
        cx, cy, cz, *_ = self.cone_center
        # Horizontal distance from cone axis:
        dx = x - cx
        dy = y - cy
        r = math.hypot(dx, dy)

        # Extract parameters
        min_r, max_r = self.variable_parameters["radious_cone"]
        s = self.variable_parameters["safety_margin"]
        ang_lim = self.variable_parameters["vertical_angle"]

        # Check radius
        if r < (min_r + s) or r > (max_r - s):
            raise ValueError(f"Radius {r:.1f} mm outside safe [{min_r+s}, {max_r-s}]")

        # Check angle from vertical
        dz = z - cz
        dist3 = math.hypot(r, dz)
        if dist3 == 0:
            return  # at tip of cone → OK
        angle_from_vertical = math.degrees(math.acos(dz / dist3))
        if abs(angle_from_vertical) > ang_lim:
            raise ValueError(f"Angle {angle_from_vertical:.1f}° ≥ limit {ang_lim}°")
        

    def _check_joint_limits(self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float):
        """
        Ask the SDK for the IK solution, then verify each joint
        is within its specified [min, max] limits. Raises ValueError on violation.
        """
        # 1) Query IK
        code, joints = self.arm.get_inverse_kinematics(x, y, z, roll, pitch, yaw)
        if code != 0:
            raise ValueError(f"IK solver failed with code {code}")

        # 2) Check each joint limit
        for i, angle in enumerate(joints):
            mn, mx = self.joint_limits[i]
            if angle < mn or angle > mx:
                raise ValueError(f"Joint {i+1} angle {angle:.1f}° outside [{mn}°, {mx}°]")


    def set_tool_model_cylinder(self, radius: float, height: float) -> int:
        """
        Tell the arm to treat the end-effector as a cylinder for self-collision checks.

        :param radius: cylinder radius in mm
        :param height: cylinder height in mm
        :return: API return code (0 = success)
        """
        # tool_type 21 = cylinder
        return self.arm.set_collision_tool_model(21, radius=radius, height=height)

    def set_tool_model_cuboid(self, x: float, y: float, z: float) -> int:
        """
        Tell the arm to treat the end-effector as a cuboid for self-collision checks.

        :param x: length along the tool’s X-axis in mm
        :param y: length along the tool’s Y-axis in mm
        :param z: length along the tool’s Z-axis in mm
        :return: API return code (0 = success)
        """
        # tool_type 22 = cuboid
        return self.arm.set_collision_tool_model(22, x=x, y=y, z=z)

    def set_tcp_offset(self, offset, is_radian: bool = False, wait: bool = True):
        """
        Wrapper for setting the TCP offset.
        
        :param offset:     [x, y, z, roll, pitch, yaw]
                           translations in mm, rotations in ° (by default)
        :param is_radian:  if True, roll/pitch/yaw are in radians
        :param wait:       whether to wait for the arm to finish previous commands
        :return:           SDK return code (0 == success)
        """
        code = self.arm.set_tcp_offset(offset, is_radian=is_radian, wait=wait)
        if code != 0:
            # grab and print the controller’s error message
            _, msg = self.arm.get_err_warn_msg()
            print(f"[set_tcp_offset] Error {code}: {msg}")
        else:
            print(f"[set_tcp_offset] Applied offset {offset} (radians={is_radian})")
        return code
    
    def reset_tcp_offset(self, is_radian: bool = False, wait: bool = True):
        """
        Reset TCP offset back to zero (no tool transform).
        """
        zero_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        return self.set_tcp_offset(zero_offset, is_radian=is_radian, wait=wait)
    

    def save_configuration(self):
        """
        Persist current settings (including TCP offset) in robot’s flash.
        Call this after set_tcp_offset if you want the offset to survive a reboot.
        """
        code = self.arm.save_conf()  # SDK method to write current settings to flash
        if code != 0:
            _, msg = self.arm.get_err_warn_msg()
            print(f"[save_configuration] Error {code}: {msg}")
        else:
            print("[save_configuration] Configuration saved to flash.")
        return code

    def restore_defaults(self):
        """
        Restore factory defaults (erases custom TCP offset and other saved settings).
        """
        code = self.arm.clean_conf()  # SDK method to clear saved config
        if code != 0:
            _, msg = self.arm.get_err_warn_msg()
            print(f"[restore_defaults] Error {code}: {msg}")
        else:
            print("[restore_defaults] Restored factory defaults.")
        return code
    
        
    def generate_cone_path(self, radius: float, azimuth_angles: list[float], circle_angles: list[float], center: tuple[float,float,float]=(0.0, 0.0, 0.0)):
        """
        Generate a path on a right circular cone surface.
        
        :param radius: Slant length from cone apex to TCP (mm)
        :param azimuth_angles: Polar angles θ from the cone axis (deg).
                            θ=0 points straight along +Z from apex.
        :param circle_angles: Azimuth angles φ around Z (deg), CCW from +X.
        :param center: (cx,cy,cz) coordinates of the cone apex in robot frame.
        :returns: list of [x, y, z] points in robot frame.
        """
        if len(azimuth_angles) != len(circle_angles):
            raise ValueError("azimuth_angles and circle_angles must have the same length")
        
        cx, cy, cz = center
        path = []
        for θ_deg, φ_deg in zip(azimuth_angles, circle_angles):
            # Convert to radians
            θ = math.radians(θ_deg)
            φ = math.radians(φ_deg)
            
            # Compute point in APC coordinate system:
            #   offset from apex in local cone frame

            r_xy  = radius * math.cos(θ)    # projection onto XY
            z_rel = radius * math.sin(θ)    # height above apex
            
            # Now rotate that XY vector by φ around Z:
            x_rel = r_xy * math.cos(φ)
            y_rel = r_xy * math.sin(φ)
            
            # Translate back into robot coordinates:
            x = cx + x_rel
            y = cy + y_rel
            z = cz + z_rel
            
            path.append([x, y, z])
        
        return path

    def read_path_json(self, json_path: str):
        """
        Read a path.json and extract the 'asimuth_angle' and 'circle_angle' value lists.

        :param json_path: path to the .json file
        :returns: (azimuth_angles, circle_angles)
        :raises:
        - FileNotFoundError if the file doesn’t exist
        - KeyError if the expected keys aren’t in the JSON
        - ValueError if the two lists differ in length
        """
        with open(json_path, 'r') as f:
            cfg = json.load(f)

        try:
            az = cfg['asimuth_angle']['value']
            cir = cfg['circle_angle']['value']
        except KeyError as e:
            raise KeyError(f"Missing expected key in JSON: {e}")

        if not isinstance(az, list) or not isinstance(cir, list):
            raise ValueError("Both asimuth_angle.value and circle_angle.value must be lists")

        if len(az) != len(cir):
            raise ValueError(f"Length mismatch: {len(az)} azimuth vs {len(cir)} circle angles")

        return az, cir
    

    ###################################
    # todo implement set_position_aa

    ## Aproximation of circle with n number of steps looking to a same point
    def move_circle_looking_at(self,
                               p0: list,
                               p1: list,
                               p2: list,
                               cone_point: list,
                               percent: float = 100.0,
                               steps: int = 36,
                               roll: float = 0.0,
                               speed: float = None,
                               wait: bool  = False):
        """
        Approximate a circular arc from p0->p1->p2 while continuously re-orientingso the tool Z-axis points at cone_point.
        :param p0, p1, p2: [x,y,z] defining the arc plane and endpoints.
        :param cone_point: [x_c,y_c,z_c] to look at.
        :param percent:    % of full circle to traverse (0–100).
        :param steps:      number of small linear segments to break the arc into. 36 or 72 nice try.
        :param roll:       fixed roll angle about Z-axis (tool twist).
        :param speed:      mm/s feedrate for each segment.
        :param wait:       block until each small move completes.
        """
        # 1) Compute circle center (2D) and radius, as before
        p0_2, p1_2, p2_2 = np.array(p0[:2]), np.array(p1[:2]), np.array(p2[:2])
        z0 = p0[2]
        def circle_center(a, b, c):
            d = 2*(a[0]*(b[1]-c[1]) + b[0]*(c[1]-a[1]) + c[0]*(a[1]-b[1]))
            ux = ((a[0]**2+a[1]**2)*(b[1]-c[1]) +
                  (b[0]**2+b[1]**2)*(c[1]-a[1]) +
                  (c[0]**2+c[1]**2)*(a[1]-b[1]))/d
            uy = ((a[0]**2+a[1]**2)*(c[0]-b[0]) +
                  (b[0]**2+b[1]**2)*(a[0]-c[0]) +
                  (c[0]**2+c[1]**2)*(b[0]-a[0]))/d
            return np.array([ux, uy])
        center = circle_center(p0_2, p1_2, p2_2)
        radius = np.linalg.norm(p0_2 - center)

        # 2) Starting angle
        start_ang = math.atan2(p0_2[1]-center[1], p0_2[0]-center[0])
        sweep = 2*math.pi*(percent/100.0)

        # 3) Generate intermediate points along the arc
        for i in range(1, steps+1):
            theta = start_ang + sweep * (i/steps)
            x = center[0] + radius * math.cos(theta)
            y = center[1] + radius * math.sin(theta)
            z = z0  # same plane
            # 4) Compute RPY to look at cone_point
            dx, dy, dz = cone_point[0]-x, cone_point[1]-y, cone_point[2]-z
            yaw   = math.degrees(math.atan2(dy, dx))
            horiz = math.hypot(dx, dy)
            pitch= math.degrees(math.atan2(dz, horiz))
            # 5) Move in a small linear segment
            self.move_to_cartesian(x, y, z, roll, pitch, yaw,
                                   speed=speed, wait=wait)
        # Done!  Optionally return to start orientation or home here.
