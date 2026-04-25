#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from pymodbus.client import ModbusSerialClient as ModbusClient
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
import struct
import time
import os
import sys
import threading
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

REG_ACTUAL_VELOCITY = 0x0010      # 40017 (Motor RPM)
REG_ENCODER_POS = 0x000A          # 40011..40012 (Encoder counts)
ENCODER_COUNTS_PER_REV = 10000
POLL_PERIOD_S = 0.2
GEAR_RATIO = 15.0
WHEEL_CIRCUMFERENCE_M = 0.50265
TRACK_WIDTH_M = 0.905

class RotationCounter:
    """Keeps track of rotations using encoder counts, handles wrap-around."""
    def __init__(self):
        self.last_encoder = None
        self.accum_counts = 0
        self.fwd_rot = 0
        self.rev_rot = 0

    def reset(self):
        self.last_encoder = None
        self.accum_counts = 0
        self.fwd_rot = 0
        self.rev_rot = 0

    def update_and_get(self, encoder_value):
        if encoder_value is None:
            return self.fwd_rot, self.rev_rot
        if self.last_encoder is None:
            self.last_encoder = encoder_value
            return self.fwd_rot, self.rev_rot
        delta = int(encoder_value) - int(self.last_encoder)
        self.last_encoder = encoder_value
        if delta > 0x7FFFFFFF:
            delta -= 0x100000000
        elif delta < -0x80000000:
            delta += 0x100000000
        self.accum_counts += delta
        while self.accum_counts >= ENCODER_COUNTS_PER_REV:
            self.accum_counts -= ENCODER_COUNTS_PER_REV
            self.fwd_rot += 1
        while self.accum_counts <= -ENCODER_COUNTS_PER_REV:
            self.accum_counts += ENCODER_COUNTS_PER_REV
            self.rev_rot += 1
        return self.fwd_rot, self.rev_rot

class JoystickMotorControl(Node):
    def __init__(self, mode="manual", automation_path=None):
        super().__init__('joystick_motor_control')

        # --- Serial Port Setup ---
        port = '/dev/ttyUSB1'
        if not os.path.exists(port):
            self.get_logger().warning(f"{port} not found. Trying /dev/ttyUSB1")
            port = '/dev/ttyUSB1'

        self.client = ModbusClient(port=port, baudrate=115200, timeout=1,
                                   parity='N', stopbits=1, bytesize=8)
        if not self.client.connect():
            self.get_logger().error(f'Failed to connect to Modbus device on {port}. Continuing without motor control.')
            self.client = None
        else:
            self.get_logger().info(f'Connected to Modbus device on {port}.')
        self.motor_1_address = 1
        self.motor_2_address = 2
        self.command_register = 40125
        self.jog_velocity_high_register = 40343
        self.jog_velocity_low_register = 40344
        self.jog_acceleration = 0
        self.jog_deceleration = 0
        self.auto_speed = 750  # rpm

        # Obstacle detection configuration
        # obstacle_method: 1 => stop & verify & resume; 2 => detour (existing)
        self.obstacle_method = 2  # default
        # verify_duration: continuous no-obstacle time required to confirm clearance (seconds)
        self.verify_duration = 2.5  # chosen in the 2-3s range you requested
        self.detour_wait_time = 5.0  # existing wait before detour
        self.latest_obstacle_time = 0.0
        self.obstacle_detected = False
        self.clear_confirm_start = None
        self.clear_confirmation_in_progress = False
        self.detour_running = False
        self.obstacle_lock = threading.Lock()  # protect obstacle-related flags
        # motion state
        self.motion_mode = 'none'  # 'forward', 'backward', 'turn', 'none'
        self.motion_paused = False  # pause flag for automation steps / waits
        self.last_manual_velocity = 0

        # other state
        lidar_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.scan_subscriber = self.create_subscription(LaserScan, '/scan', self.lidar_callback, lidar_qos)
        self.prev_buttons = []
        self.rot_counter_1 = RotationCounter()
        self.rot_counter_2 = RotationCounter()
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.last_wheel_rot1 = 0.0
        self.last_wheel_rot2 = 0.0
        self.pose_lock = threading.Lock()
        self.simulate_when_no_client = False

        if self.client:
            try:
                self.configure_jog_acc_dec(self.motor_1_address)
                self.configure_jog_acc_dec(self.motor_2_address)
            except Exception as e:
                self.get_logger().warning(f"Failed to configure jog acc/dec: {e}")

        self.joy_subscriber = self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        self.feedback_pub = self.create_publisher(String, 'encoder_feedback', 10)
        self.encoder_thread = threading.Thread(target=self.encoder_feedback_loop, daemon=True)
        self.encoder_thread.start()
        self.mode = mode
        self.automation_path = automation_path if automation_path else []
        if self.mode == "automation":
            threading.Thread(target=self.run_automation_path, daemon=True).start()

    # --- New Delay Execution Method ---
    def execute_delay(self, duration):
        """
        Stops the robot and pauses the automation thread for 'duration' seconds.
        This function handles the 'Time Delay' action from the GUI.
        """
        if duration is None or duration <= 0:
            self.get_logger().warn("Delay action called with invalid or zero duration.")
            return

        self._stop_motion(preserve_mode=False) 
        
        self.get_logger().info(f"⏸️ Executing time delay for {duration:.1f} seconds...")
        
        # Use time.sleep() to block the automation thread
        start_time = time.time()
        while rclpy.ok() and (time.time() - start_time < duration):
            # Check for immediate obstacle during delay
            if self._is_obstacle_still_present() and self.obstacle_method == 1:
                # If an obstacle is detected, Method 1 will take over and pause motion_paused
                # We stop sleeping and rely on the main obstacle logic to handle it.
                self.get_logger().warn("Obstacle detected during delay! Aborting sleep.")
                self.obstacle_detected = True
                self.motion_paused = True
                break
            time.sleep(0.05) # Small sleep to allow checking rclpy.ok() and obstacle status

        self.get_logger().info("▶️ Delay finished. Proceeding with path execution.")


    def lidar_callback(self, msg):
        """LIDAR obstacle detection with front-zone check and robust verification for clearance."""
        distance_threshold = 1.0  # metres
        obstacle_found = False

        # check front sector (150-210 degrees as before)
        for i, r in enumerate(msg.ranges):
            angle_deg = math.degrees(msg.angle_min + i * msg.angle_increment)
            if 150 <= angle_deg <= 210 and msg.range_min < r < distance_threshold:
                obstacle_found = True
                break

        # Update timestamp if obstacle seen (used in some logic/debugging)
        now = time.time()
        if obstacle_found:
            with self.obstacle_lock:
                self.latest_obstacle_time = now

            # Immediate action on detection: stop right away and start verification or detour
            if self.obstacle_method == 1:
                # STOP-AND-VERIFY method
                self._lidar_method1(obstacle_found=True)
            elif self.obstacle_method == 2:
                # detour method (unchanged behavior)
                self._lidar_method2(obstacle_found=True)
            return

        # If we reach here: no obstacle detected in this scan
        # If Method 2 (detour) we don't need to run verification here (detour logic handles waiting)
        if self.obstacle_method == 2:
            # If detour running we still feed the timestamp clearing logic (so wait logic can detect clearing)
            with self.obstacle_lock:
                # leave latest_obstacle_time as-is (it will only change on detection). This is fine.
                pass
            # If we are not detouring and previously obstacle_detected True (shouldn't happen here), handle resume:
            with self.obstacle_lock:
                if self.obstacle_detected and not self.detour_running:
                    # Begin verification for method 2 as well (rare case)
                    self._start_clear_verification_if_needed()
            return

        # For Method 1 (stop & resume): we do a consecutive-clear verification before resuming
        with self.obstacle_lock:
            if self.obstacle_detected:
                # Start or continue verification window
                if not self.clear_confirmation_in_progress:
                    self.clear_confirmation_in_progress = True
                    self.clear_confirm_start = now
                    self.get_logger().info(f"Obstacle no longer seen — starting {self.verify_duration:.1f}s verification window.")
                else:
                    elapsed = now - self.clear_confirm_start
                    # If any scan contains obstacle_found True this would have aborted earlier.
                    if elapsed >= self.verify_duration:
                        # Verified clearance: resume motion
                        self.get_logger().info(f"Obstacle verified clear after {elapsed:.2f}s — resuming motion.")
                        self.obstacle_detected = False
                        self.clear_confirmation_in_progress = False
                        self.clear_confirm_start = None
                        self.motion_paused = False
                        # Resume (safe) motion now
                        self._resume_motion_if_needed()
                    else:
                        # still verifying
                        pass
            else:
                # No currently-detected obstacle and no verification in progress
                self.clear_confirmation_in_progress = False
                self.clear_confirm_start = None


    def _start_clear_verification_if_needed(self):
        """Helper to initiate verification if we are in a detection state but not verifying yet."""
        now = time.time()
        if not self.clear_confirmation_in_progress:
            self.clear_confirmation_in_progress = True
            self.clear_confirm_start = now
            self.get_logger().info(f"Started clearance verification for {self.verify_duration:.1f}s.")


    def _lidar_method1(self, obstacle_found):
        """
        Stop-and-verify method:
        - immediate stop on first detection
        - require continuous no-obstacle scans for verify_duration before resuming
        """
        with self.obstacle_lock:
            if obstacle_found and not self.obstacle_detected:
                self.get_logger().warn("Obstacle detected! Immediate stop (Method 1).")
                # Immediate stop and preserve the motion_mode so we can resume later
                self._stop_motion(preserve_mode=True)
                self.obstacle_detected = True
                self.motion_paused = True
                # start verification only after obstacle cleared (handled in lidar_callback)
                self.clear_confirmation_in_progress = False
                self.clear_confirm_start = None
            # If called with obstacle_found == False while obstacle_detected True, lidar_callback will handle verification logic.
            # No blocking waits here — verification is handled across scans (non-blocking)


    def _lidar_method2(self, obstacle_found):
        """Obstacle handling: Stop immediately, then wait detour_wait_time, then detour if still present."""
        if obstacle_found and not self.obstacle_detected and not self.detour_running:
            self.get_logger().warn("🚧 Obstacle detected — entering Method 2 sequence (Stop, Wait, Detour).")
            # immediate stop but preserve motion mode for potential resumption if detour aborted
            self._stop_motion(preserve_mode=True)
            with self.obstacle_lock:
                self.obstacle_detected = True
                self.motion_paused = True
            threading.Thread(target=self._detour_sequence_thread, daemon=True).start()

    def _detour_sequence_thread(self):
        self.detour_running = True
        self.get_logger().info("Detour sequence thread started.")
        try:
            wait_time = self.detour_wait_time
            self.get_logger().info(f"Waiting {wait_time} seconds before detour...")
            start = time.time()
            while time.time() - start < wait_time and rclpy.ok():
                # If obstacle clears during the initial wait, abort detour and resume
                if not self._is_obstacle_still_present():
                    self.get_logger().info("Obstacle cleared during wait — aborting detour.")
                    with self.obstacle_lock:
                        self.obstacle_detected = False
                        self.motion_paused = False
                    self.detour_running = False
                    self._resume_motion_if_needed()
                    return
                time.sleep(0.05)
            # If we get here still obstacle_detected -> perform detour
            with self.obstacle_lock:
                still_present = self.obstacle_detected
            if still_present:
                self.get_logger().info("Obstacle still present after wait — performing detour.")
                self.motion_paused = False
                try:
                    self.perform_detour()
                except Exception as e:
                    self.get_logger().error(f"Detour failed: {e}")
        finally:
            # Ensure we clear flags and try to resume
            with self.obstacle_lock:
                self.obstacle_detected = False
                self.motion_paused = False
            self.detour_running = False
            self.get_logger().info("Detour sequence finished. Attempting to resume original path.")
            self._resume_motion_if_needed()


    def perform_detour(self):
        """Execute detour sequence using pre-trained maneuvers only (same as before)."""
        self.get_logger().info("Starting detour sequence using trained maneuvers...")
        self.get_logger().info("Step 1: Right turn")
        self.perform_perfect_turn(left=False)
        time.sleep(0.2)
        self.get_logger().info("Step 2: Forward 1.0 m")
        self.move_forward_distance(1.0)
        time.sleep(0.2)
        self.get_logger().info("Step 3: Left turn")
        self.perform_perfect_turn(left=True)
        time.sleep(0.2)
        self.get_logger().info("Step 4: Forward 2.0 m")
        self.move_forward_distance(2.0)
        time.sleep(0.2)
        self.get_logger().info("Step 5: Left turn")
        self.perform_perfect_turn(left=True)
        time.sleep(0.2)
        self.get_logger().info("Step 6: Forward 1.0 m")
        self.move_forward_distance(1.0)
        time.sleep(0.2)
        self.get_logger().info("Step 7: Right turn to realign")
        self.perform_perfect_turn(left=False)
        time.sleep(0.2)
        self.get_logger().info("✅ Detour sequence completed successfully.")
        # Ensure the motors are stopped at the very end of the detour sequence
        self._stop_motion(preserve_mode=False)

    def _is_obstacle_still_present(self):
        """Return True if LIDAR still sees an obstacle ahead recently (within ~1s)."""
        # We rely on lidar_callback to update latest_obstacle_time when it sees obstacle
        return (time.time() - self.latest_obstacle_time) < 1.0

    def _resume_motion_if_needed(self):
        """Resume previous motion only after safe verification (used by both manual and automation)."""
        # If motion_mode is 'none' don't resume
        if self.motion_mode == 'none':
            self.get_logger().info("Motion mode is 'none', not resuming motion.")
            return

        # Manual resumes should respect last_manual_velocity
        if self.mode == "manual":
            vel = self.last_manual_velocity if self.last_manual_velocity != 0 else (self.auto_speed if self.motion_mode == 'forward' else -self.auto_speed)
            if self.motion_mode == 'forward' and vel < 0:
                vel = self.auto_speed
            elif self.motion_mode == 'backward' and vel > 0:
                vel = -self.auto_speed
            self.set_jog_velocity(self.motor_1_address, vel)
            self.set_jog_velocity(self.motor_2_address, vel)
            self.start_jog(self.motor_1_address)
            self.start_jog(self.motor_2_address)
            self.get_logger().info(f"Resuming manual motion ({self.motion_mode}) after obstacle cleared.")
            return

        # Automation resume behavior
        if self.mode == "automation":
            if self.motion_mode == 'forward':
                self.set_jog_velocity(self.motor_1_address, self.auto_speed)
                self.set_jog_velocity(self.motor_2_address, self.auto_speed)
                self.start_jog(self.motor_1_address)
                self.start_jog(self.motor_2_address)
                self.get_logger().info("Resuming forward motion (Automation) after obstacle cleared.")
            elif self.motion_mode == 'backward':
                self.set_jog_velocity(self.motor_1_address, -self.auto_speed)
                self.set_jog_velocity(self.motor_2_address, -self.auto_speed)
                self.start_jog(self.motor_1_address)
                self.start_jog(self.motor_2_address)
                self.get_logger().info("Resuming backward motion (Automation) after obstacle cleared.")

    def joy_callback(self, msg):
        if self.mode != "manual":
            return
        if not self.prev_buttons:
            self.prev_buttons = [0] * len(msg.buttons)
        def btn(i): return msg.buttons[i] if i < len(msg.buttons) else 0
        def prev_btn(i): return self.prev_buttons[i] if i < len(self.prev_buttons) else 0
        ignore_buttons = []
        # If an obstacle is currently detected, block start-forward/back buttons to prevent accidental resume
        if self.obstacle_detected:
            if self.motion_mode in ('forward', 'backward', 'none'):
                ignore_buttons = [10, 11]

        if btn(0) and not prev_btn(0):
            self.perform_u_turn(left=False, duration_sec=83)
            # Second loop (LEFT U-turn)
            self.perform_u_turn(left=True, duration_sec=83)
            self._stop_motion()
            return

        # --- joystick mapping (existing) ---
        if btn(2) and not prev_btn(2):
            self.enable_motor(self.motor_1_address)
            self.enable_motor(self.motor_2_address)
            self.get_logger().info("Motors enabled")
        if btn(3) and not prev_btn(3):
            self._stop_motion()
            self.get_logger().info("Stop button pressed")
        if btn(9) and not prev_btn(9) and 10 not in ignore_buttons:
            self.motion_mode = 'forward'
            self.last_manual_velocity = self.auto_speed
            self.set_jog_velocity(self.motor_1_address, self.last_manual_velocity)
            self.set_jog_velocity(self.motor_2_address, self.last_manual_velocity)
            self.start_jog(self.motor_1_address)
            self.start_jog(self.motor_2_address)
            self.get_logger().info("Forward motion started")
        if btn(10) and not prev_btn(10) and 11 not in ignore_buttons:
            self.motion_mode = 'backward'
            self.last_manual_velocity = -self.auto_speed
            self.set_jog_velocity(self.motor_1_address, self.last_manual_velocity)
            self.set_jog_velocity(self.motor_2_address, self.last_manual_velocity)
            self.start_jog(self.motor_1_address)
            self.start_jog(self.motor_2_address)
            self.get_logger().info("Backward motion started")
        if btn(4) and not prev_btn(4):
            self.set_jog_velocity(self.motor_1_address, self.auto_speed)
            self.set_jog_velocity(self.motor_2_address, -self.auto_speed)
            self.start_jog(self.motor_1_address)
            self.start_jog(self.motor_2_address)
            self.get_logger().info("Left spin started")
        if btn(5) and not prev_btn(5):
            self.set_jog_velocity(self.motor_1_address, -self.auto_speed)
            self.set_jog_velocity(self.motor_2_address, self.auto_speed)
            self.start_jog(self.motor_1_address)
            self.start_jog(self.motor_2_address)
            self.get_logger().info("Right spin started")
        if btn(6) and not prev_btn(6):
            self.perform_perfect_turn(left=True)
        if btn(7) and not prev_btn(7):
            self.perform_perfect_turn(left=False)

        # --- NEW: U-turn buttons mapping ---
        # I mapped LT to button index 8 and RT to 9 (common unused indices).
        # If your controller uses different indices for LT/RT, change these constants.
        # --- U-TURN BUTTON HANDLING ---

        LT_BTN = 2   # Left Trigger button for U-turn Left
        RT_BTN = 1   # Right Trigger button for U-turn Right

        # U-turn Left
        if btn(LT_BTN) and not prev_btn(LT_BTN):
            self.get_logger().info("U-turn Left triggered")
            threading.Thread(
                target=self.perform_u_turn,
                args=(True, 60),           # <-- Set U-turn duration here
                daemon=True
            ).start()

        # U-turn Right
        if btn(RT_BTN) and not prev_btn(RT_BTN):
            self.get_logger().info("U-turn Right triggered")
            threading.Thread(
                target=self.perform_u_turn,
                args=(False, 60),          # <-- Set U-turn duration here
                daemon=True
            ).start()

        # --- Axis Button Index for Shape-8 ---
        SHAPE8_AXIS_BTN = 2        # Axis button 2 as per your screenshot

        # Duration (modify anytime)
        shape8_duration = 77.4     # seconds for each U-turn

        # Shape-8 Action Trigger
        if btn(SHAPE8_AXIS_BTN) and not prev_btn(SHAPE8_AXIS_BTN):
            self.get_logger().info("Shape-8 action triggered")
            threading.Thread(
                target=self.perform_shape8,
                args=(shape8_duration,),
                daemon=True
            ).start()

        # Save button states
        self.prev_buttons = list(msg.buttons)

    def _wait_for_motion_resume(self):
        while self.motion_paused and (not self.detour_running) and rclpy.ok():
            time.sleep(0.05)

    def move_forward_distance(self, distance_m):
        if not self.client:
            self.get_logger().warning("No Modbus client: move_forward skipped")
            return
        target_rot = distance_m / WHEEL_CIRCUMFERENCE_M
        self.rot_counter_1.reset()
        self.rot_counter_2.reset()
        self.motion_mode = 'forward' # Set motion mode for resume logic
        # Set velocity and start jog
        self.set_jog_velocity(self.motor_1_address, self.auto_speed)
        self.set_jog_velocity(self.motor_2_address, self.auto_speed)
        self.start_jog(self.motor_1_address)
        self.start_jog(self.motor_2_address)
        start = time.time()
        max_time = max(10.0, distance_m / 0.05)  # timeout to avoid infinite loop
        while rclpy.ok():
            self._wait_for_motion_resume()
            # This is primarily for when motion_paused is cleared by _detour_sequence_thread/Method1
            if self.motion_mode == 'forward' and self.client and not self.obstacle_detected:
                 self.set_jog_velocity(self.motor_1_address, self.auto_speed)
                 self.set_jog_velocity(self.motor_2_address, self.auto_speed)
                 self.start_jog(self.motor_1_address)
                 self.start_jog(self.motor_2_address)
            elif self.motion_mode == 'forward' and self.obstacle_detected:
                 # Ensure motors are stopped while waiting for obstacle to clear
                 self._stop_motion(preserve_mode=True)
            enc1 = self.read_encoder(self.motor_1_address)
            enc2 = self.read_encoder(self.motor_2_address)
            fwd1, _ = self.rot_counter_1.update_and_get(enc1)
            fwd2, _ = self.rot_counter_2.update_and_get(enc2)
            avg_rot = ((fwd1 / GEAR_RATIO) + (fwd2 / GEAR_RATIO)) / 2.0
            if avg_rot >= target_rot:
                break
            if time.time() - start > max_time:
                self.get_logger().warn(f"Forward move timeout after {max_time:.1f}s; stopping.")
                break
            time.sleep(0.05)
        if not self.detour_running:
            self._stop_motion(preserve_mode=False) 
        self.get_logger().info(f"Forward {distance_m:.2f} m complete")

    def move_backward_distance(self, distance_m):
        if not self.client:
            self.get_logger().warning("No Modbus client: move_backward skipped")
            return
        target_rot = distance_m / WHEEL_CIRCUMFERENCE_M
        self.rot_counter_1.reset()
        self.rot_counter_2.reset()
        self.motion_mode = 'backward' # Set motion mode for resume logic
        self.set_jog_velocity(self.motor_1_address, -self.auto_speed)
        self.set_jog_velocity(self.motor_2_address, -self.auto_speed)
        self.start_jog(self.motor_1_address)
        self.start_jog(self.motor_2_address)
        start = time.time()
        max_time = max(10.0, distance_m / 0.05)
        while rclpy.ok():
            self._wait_for_motion_resume()       
            if self.motion_mode == 'backward' and self.client and not self.obstacle_detected:
                 self.set_jog_velocity(self.motor_1_address, -self.auto_speed)
                 self.set_jog_velocity(self.motor_2_address, -self.auto_speed)
                 self.start_jog(self.motor_1_address)
                 self.start_jog(self.motor_2_address)
            elif self.motion_mode == 'backward' and self.obstacle_detected:
                 self._stop_motion(preserve_mode=True)
            enc1 = self.read_encoder(self.motor_1_address)
            enc2 = self.read_encoder(self.motor_2_address)
            _, rev1 = self.rot_counter_1.update_and_get(enc1)
            _, rev2 = self.rot_counter_2.update_and_get(enc2)
            avg_rot = ((rev1 / GEAR_RATIO) + (rev2 / GEAR_RATIO)) / 2.0
            if avg_rot >= target_rot:
                break
            if time.time() - start > max_time:
                self.get_logger().warn(f"Backward move timeout after {max_time:.1f}s; stopping.")
                break
            time.sleep(0.05)
        if not self.detour_running:
            self._stop_motion(preserve_mode=False) 
        self.get_logger().info(f"Backward {distance_m:.2f} m complete")

    def perform_perfect_turn(self, left=True):
        if not self.client:
            self.get_logger().warning("No Modbus client: perform_perfect_turn skipped")
            return
        target_rot = 0.9 # Target wheel rotations for 90 degree turn
        self.rot_counter_1.reset()
        self.rot_counter_2.reset()
        vel1 = self.auto_speed if left else -self.auto_speed
        vel2 = -self.auto_speed if left else self.auto_speed
        self.motion_mode = 'turn'
        self.set_jog_velocity(self.motor_1_address, vel1)
        self.set_jog_velocity(self.motor_2_address, vel2)
        self.start_jog(self.motor_1_address)
        self.start_jog(self.motor_2_address)
        start = time.time()
        max_time = 5.0  # timeout to prevent infinite spins
        while rclpy.ok():
            self._wait_for_motion_resume()
            if self.motion_mode == 'turn' and self.client and not self.obstacle_detected:
                 self.set_jog_velocity(self.motor_1_address, vel1)
                 self.set_jog_velocity(self.motor_2_address, vel2)
                 self.start_jog(self.motor_1_address)
                 self.start_jog(self.motor_2_address)
            elif self.motion_mode == 'turn' and self.obstacle_detected:
                 self._stop_motion(preserve_mode=True)
            enc1 = self.read_encoder(self.motor_1_address)
            enc2 = self.read_encoder(self.motor_2_address)
            fwd1, rev1 = self.rot_counter_1.update_and_get(enc1)
            fwd2, rev2 = self.rot_counter_2.update_and_get(enc2)

            # Use absolute counts for both wheels (fwd+rev yields positive cumulative rotations)
            rot1 = abs((fwd1 + rev1) / GEAR_RATIO)
            rot2 = abs((fwd2 + rev2) / GEAR_RATIO)

            if rot1 >= target_rot and rot2 >= target_rot:
                break

            if time.time() - start > max_time:
                self.get_logger().warn(f"Turn timeout after {max_time:.1f}s; stopping turn.")
                break

            time.sleep(0.05)
            
        # CRITICAL Change: Only stop motion if we are NOT running a detour.
        if not self.detour_running:
            self._stop_motion(preserve_mode=False) 
            
        self.get_logger().info(f"{'Left' if left else 'Right'} turn complete")

    # ------------------ NEW: U-turn helper ------------------
    def perform_u_turn(self, left=True, duration_sec=80):
        if not self.client:
            self.get_logger().warning("No Modbus client: perform_u_turn skipped")
            return

        half_speed = int(self.auto_speed / 1.4)
        full_speed = int(self.auto_speed)

        if left:
            v1 = half_speed
            v2 = full_speed
        else:
            v1 = full_speed
            v2 = half_speed

        self.motion_mode = "u_turn"

        # Start once (do NOT continuously restart jog inside loop)
        self.set_jog_velocity(self.motor_1_address, v1)
        self.set_jog_velocity(self.motor_2_address, v2)
        self.start_jog(self.motor_1_address)
        self.start_jog(self.motor_2_address)

        self.get_logger().info(
            f"U-turn {'left' if left else 'right'} started — duration={duration_sec}s"
        )

        start_t = time.time()

        while rclpy.ok():
            elapsed = time.time() - start_t

            if elapsed >= duration_sec:
                break

            # Obstacle stop logic
            if self.obstacle_detected:
                self._stop_motion(preserve_mode=True)

                while self.obstacle_detected and rclpy.ok():
                    time.sleep(0.05)

                # Resume after obstacle clears
                self.set_jog_velocity(self.motor_1_address, v1)
                self.set_jog_velocity(self.motor_2_address, v2)
                self.start_jog(self.motor_1_address)
                self.start_jog(self.motor_2_address)

            time.sleep(0.05)

        # After duration, ALWAYS stop motors
        self._stop_motion(preserve_mode=False)

        self.get_logger().info(
            f"U-turn {'left' if left else 'right'} completed (ran {duration_sec:.2f}s)"
        )

    # ------------------ END NEW: U-turn helper ------------------

    def perform_shape8(self, duration_sec):
        """
        Shape-8 sequence:
        1. U-turn Right for duration_sec
        2. Immediately U-turn Left for duration_sec
        """
        if not self.client:
            self.get_logger().warning("No Modbus client: shape8 skipped")
            return

        self.get_logger().info(f"Shape-8 started | Duration per turn = {duration_sec}s")

        # FIRST LOOP – Right direction
        self.perform_u_turn(left=False, duration_sec=duration_sec)

        # SECOND LOOP – Left direction
        self.perform_u_turn(left=True, duration_sec=duration_sec)

        self.get_logger().info("Shape-8 action completed successfully")

        def run_automation_path(self):
            self.automation_running = True    # Start of automation
            self.get_logger().info(f"Starting automation path with {len(self.automation_path)} steps.")
            
            # Iterate over the path
            for action, value in self.automation_path:
                if not rclpy.ok():
                    break

                # Wait for obstacle to clear before starting a new step if Method 1 is active
                self._wait_for_motion_resume()

                if action == "forward":
                    self.move_forward_distance(value)
                elif action == "backward":
                    self.move_backward_distance(value)
                elif action == "left_turn":
                    self.perform_perfect_turn(left=True)
                elif action == "right_turn":
                    self.perform_perfect_turn(left=False)
                elif action == "delay":
                    # ✨ NEW: Handle the Time Delay action
                    self.execute_delay(value)
                
                # Add a small delay between high-level actions (excluding the explicit 'delay' action)
                if action != "delay":
                    time.sleep(0.5) 
                
            self.get_logger().info("Automation sequence complete")
            self.automation_running = False   # End of automation
            self.motion_mode = 'none' # Ensure final state is stopped


    # ------------------ Motion Helpers ------------------
    def _stop_motion(self, preserve_mode: bool = False):
        """Stops the motors. preserves motion_mode if preserve_mode is True."""
        self.set_jog_velocity(self.motor_1_address, 0)
        self.set_jog_velocity(self.motor_2_address, 0)
        self.stop_jog(self.motor_1_address)
        self.stop_jog(self.motor_2_address)
        
        if not preserve_mode and not self.detour_running:
            self.motion_mode = 'none'

    # ------------------ Modbus Helpers ------------------
    def enable_motor(self, addr):
        self._write_register(self.command_register, 159, addr)

    def start_jog(self, addr):
        self._write_register(self.command_register, 150, addr)

    def stop_jog(self, addr):
        self._write_register(self.command_register, 216, addr)

    def set_jog_velocity(self, addr, velocity):
        if not self.client:
            return
        try:
            packed = struct.pack('>i', int(velocity))
            high, low = struct.unpack('>HH', packed)
            self.client.write_registers(self.jog_velocity_high_register - 40001, [high, low], slave=addr)
            time.sleep(0.02)
        except Exception as e:
            self.get_logger().warning(f"set_jog_velocity error: {e}")

    def configure_jog_acc_dec(self, addr):
        if not self.client:
            return
        try:
            packed_acc = struct.pack('>i', self.jog_acceleration)
            acc_high, acc_low = struct.unpack('>HH', packed_acc)
            self.client.write_registers(40339 - 40001, [acc_high, acc_low], slave=addr)
            packed_dec = struct.pack('>i', self.jog_deceleration)
            dec_high, dec_low = struct.unpack('>HH', packed_dec)
            self.client.write_registers(40341 - 40001, [dec_high, dec_low], slave=addr)
            self.client.write_register(40126 - 40001, 1, slave=addr)
            self.client.write_register(40125 - 40001, 125, slave=addr)
        except Exception as e:
            self.get_logger().warning(f"configure_jog_acc_dec error: {e}")

    def _write_register(self, register, value, addr):
        if not self.client:
            return False
        try:
            resp = self.client.write_register(register - 40001, value, slave=addr)
            return not (hasattr(resp, "isError") and resp.isError())
        except Exception as e:
            self.get_logger().warning(f"_write_register error: {e}")
            return False
    def read_rpm(self, addr):
        if not self.client:
            return 0.0
        try:
            res = self.client.read_holding_registers(REG_ACTUAL_VELOCITY, 1, slave=addr)
            if res and not res.isError() and len(res.registers) == 1:
                return res.registers[0] / 4.0
        except Exception as e:
            self.get_logger().warning(f"RPM read error {addr}: {e}")
        return 0.0

    def read_encoder(self, addr):
        if not self.client:
            return None
        try:
            res = self.client.read_holding_registers(REG_ENCODER_POS, 2, slave=addr)
            if res and not res.isError() and len(res.registers) == 2:
                high, low = res.registers
                val = ((high & 0xFFFF) << 16) | (low & 0xFFFF)
                if val & 0x80000000:
                    val = val - 0x100000000
                return val
        except Exception as e:
            self.get_logger().warning(f"Encoder read error {addr}: {e}")
        return None

    def encoder_feedback_loop(self):
        try:
            enc1 = self.read_encoder(self.motor_1_address)
            enc2 = self.read_encoder(self.motor_2_address)
            self.rot_counter_1.update_and_get(enc1)
            self.rot_counter_2.update_and_get(enc2)
            self.last_wheel_rot1 = (self.rot_counter_1.fwd_rot - self.rot_counter_1.rev_rot) / GEAR_RATIO
            self.last_wheel_rot2 = (self.rot_counter_2.fwd_rot - self.rot_counter_2.rev_rot) / GEAR_RATIO
        except Exception:
            self.last_wheel_rot1 = 0.0
            self.last_wheel_rot2 = 0.0

        if not self.client and self.simulate_when_no_client:
            while rclpy.ok():
                with self.pose_lock:
                    self.current_x += 0.02
                time.sleep(POLL_PERIOD_S)
            return
        
        while rclpy.ok():
            try:
                rpm1 = self.read_rpm(self.motor_1_address)
                enc1 = self.read_encoder(self.motor_1_address)
                
                rpm2 = self.read_rpm(self.motor_2_address)
                enc2 = self.read_encoder(self.motor_2_address)
                
                self.rot_counter_1.update_and_get(enc1)
                self.rot_counter_2.update_and_get(enc2)

                wheel_rot1 = (self.rot_counter_1.fwd_rot - self.rot_counter_1.rev_rot) / GEAR_RATIO
                wheel_rot2 = (self.rot_counter_2.fwd_rot - self.rot_counter_2.rev_rot) / GEAR_RATIO
                
                delta_rot1 = wheel_rot1 - self.last_wheel_rot1
                delta_rot2 = wheel_rot2 - self.last_wheel_rot2
                self.last_wheel_rot1 = wheel_rot1
                self.last_wheel_rot2 = wheel_rot2

                delta_dist1 = delta_rot1 * WHEEL_CIRCUMFERENCE_M
                delta_dist2 = delta_rot2 * WHEEL_CIRCUMFERENCE_M
                delta_s = (delta_dist1 + delta_dist2) / 2.0
                delta_yaw = (delta_dist2 - delta_dist1) / TRACK_WIDTH_M
                with self.pose_lock:
                    self.current_yaw += delta_yaw
                    self.current_yaw = (self.current_yaw + math.pi) % (2 * math.pi) - math.pi
                    self.current_x += delta_s * math.cos(self.current_yaw)
                    self.current_y += delta_s * math.sin(self.current_yaw)
                dist1_total = wheel_rot1 * WHEEL_CIRCUMFERENCE_M
                dist2_total = wheel_rot2 * WHEEL_CIRCUMFERENCE_M
                feedback = (
                    f"M1: {rpm1:.1f} rpm | Rot={wheel_rot1:.2f} | Dist={dist1_total:.2f} m | "
                    f"M2: {rpm2:.1f} rpm | Rot={wheel_rot2:.2f} | Dist={dist2_total:.2f} m | "
                    f"Pose: X={self.current_x:.2f}, Y={self.current_y:.2f}, Yaw={math.degrees(self.current_yaw):.1f}°"
                )

                sys.stdout.write("\r" + feedback + " " * 10)
                sys.stdout.flush()
                try:
                    self.feedback_pub.publish(String(data=feedback))
                except Exception:
                    pass

            except Exception as e:
                self.get_logger().warning(f"Feedback loop error: {e}")
            time.sleep(POLL_PERIOD_S)

    def get_robot_pose(self):
        with self.pose_lock:
            return (self.current_x, self.current_y, self.current_yaw)

    def start_automation(self, path):
        normalized = []
        for action, value in path:
            a = action.lower().replace(" ", "_")
            # Note: GUI sends 'Delay', we convert to 'delay'
            if a == 'time_delay':
                a = 'delay' 
            normalized.append((a, value if value else 0.0))
        self.automation_path = normalized
        threading.Thread(target=self.run_automation_path, daemon=True).start()

    def close_connection(self):
        if self.client:
            try:
                self.client.close()
                self.get_logger().info('Modbus connection closed')
            except Exception:
                pass

def main(args=None):
    rclpy.init(args=args)
    print("\nChoose mode:\n1. Manual (joystick)\n2. Automation (path input)")
    choice = input("Enter choice (1/2): ").strip()

    if choice == "1":
        node = JoystickMotorControl(mode="manual")
    elif choice == "2":
        path = [
            ("forward", 1.5),
            ("delay", 3.0),  # Added example delay
            ("left_turn", 0.0),
            ("forward", 1.5)
        ]
        
        print("\nUsing default automation path for testing: forward 1.5m, DELAY 3.0s, left_turn, forward 1.5m")

        node = JoystickMotorControl(mode="automation", automation_path=path)
    else:
        print("Invalid choice, defaulting to manual mode.")
        node = JoystickMotorControl(mode="manual")

    try:
        rclpy.spin(node)
    finally:
        node.close_connection()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
