#!/usr/bin/env python3
# encoding:utf-8
import math
import threading
import time

import hiwonder.ActionGroupControl
import hiwonder.PID as PID
import hiwonder.ros_robot_controller_sdk as rrc
import rclpy
from ai_msgs.msg import PerceptionTargets
from geometry_msgs.msg import Point32
from hiwonder.Controller import Controller
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


GESTURE_OK = {11}
GESTURE_PALM = {0, 5}
GESTURE_GOOD = {2, 14}
GESTURE_STOP = {3}
GESTURE_THUMB_LEFT = {12}
GESTURE_THUMB_RIGHT = {13}

MIN_PULSE = 0
MAX_PULSE_RIGHT = 900
MAX_PULSE_LEFT = 1000
DEFAULT_PULSE = 500
FILTER_WINDOW_SIZE = 2


class RobotControlNode(Node):
    def __init__(self):
        super().__init__('robot_control_node')

        self.frame_w, self.frame_h = 640, 480
        self.center_x, self.center_y = self.frame_w / 2, self.frame_h / 2
        self.x_dis, self.y_dis = 1500, 1500
        self.target_x, self.target_y, self.current_face_size = 0.0, 0.0, 0.0

        self.state = 'INIT'
        self.last_state = 'INIT'
        self.lost_counter = 0
        self.lock_counter = 0
        self.init_start_time = time.time()
        self.scan_start_time = 0.0

        self.serial_lock = threading.Lock()
        self.action_state_lock = threading.Lock()
        self.is_action_running = False
        self.is_shutting_down = False

        self.board = rrc.Board(device="/dev/ttyS1", baudrate=1000000)
        self.board.enable_reception()
        self.ctl = Controller(self.board)

        self.x_pid = PID.PID(P=0.2, I=0.00, D=0.001)
        self.y_pid = PID.PID(P=0.2, I=0.00, D=0.001)
        self.x_pid.SetPoint = self.center_x
        self.y_pid.SetPoint = self.center_y

        self.current_gx, self.current_gy, self.current_gz = 0.0, 0.0, 0.0
        self.k_yaw, self.k_pitch = 0.5, 0.5
        self.smoothed_x, self.smoothed_y = 1500.0, 1500.0
        self.mimic_data_lock = threading.Lock()
        self.latest_mimic_msg = None
        self.has_new_mimic_msg = False
        self.start_control = False
        self.gesture_control = False
        self.imitating_control = False
        self.start_num = 0
        self.end_num = 0
        self.left_control_num = 0
        self.right_control_num = 0
        self.last_mimic_process_time = 0.0
        self.angle_history = {
            'right_shoulder': [0, 0],
            'right_elbow': [0, 0],
            'left_shoulder': [0, 0],
            'left_elbow': [0, 0],
        }
        self.angle_index = {
            'right_shoulder': 0,
            'right_elbow': 0,
            'left_shoulder': 0,
            'left_elbow': 0,
        }
        self.angle_filtered = {
            'right_shoulder': 0,
            'right_elbow': 0,
            'left_shoulder': 0,
            'left_elbow': 0,
        }
        self.declare_parameter('mimic_debug', False)
        self.mimic_debug = bool(self.get_parameter('mimic_debug').value)
        self.last_mimic_debug_time = 0.0
        self.mimic_msg_count = 0

        self.target_sub = self.create_subscription(
            Point32,
            'target_info',
            self.target_callback,
            10,
        )
        self.mimic_sub = self.create_subscription(
            PerceptionTargets,
            '/tros_perc_fusion',
            self.mimic_callback,
            10,
        )

        self.init_move()
        self.init_start_time = time.time()

        threading.Thread(target=self.servo_control_loop, daemon=True).start()
        threading.Thread(target=self.imu_read_loop, daemon=True).start()

        self.get_logger().info("Robot control node is ready.")

    def target_callback(self, msg):
        self.target_x, self.target_y, self.current_face_size = msg.x, msg.y, msg.z

    def mimic_callback(self, msg):
        with self.mimic_data_lock:
            self.latest_mimic_msg = msg
            self.has_new_mimic_msg = True
            self.mimic_msg_count += 1

    def _try_mark_action_running(self):
        with self.action_state_lock:
            if self.is_action_running:
                return False
            self.is_action_running = True
            return True

    def _clear_action_running(self):
        with self.action_state_lock:
            self.is_action_running = False

    def _is_safe_action(self, action_name):
        if action_name == 'stand':
            self.get_logger().error(
                "blocked unsafe action 'stand'; use stand_slow only in init/shutdown"
            )
            return False
        return True

    def init_move(self):
        """Hardware soft start. Never use the fast stand action here."""
        self.get_logger().info("INIT: running stand_slow soft start.")
        if not self._try_mark_action_running():
            return False

        try:
            with self.serial_lock:
                hiwonder.ActionGroupControl.runActionGroup('stand_slow')
                time.sleep(2.5)
            self.get_logger().info("INIT: stand_slow complete.")
            return True
        except Exception as e:
            self.get_logger().error(f"soft start failed: {e}")
            return False
        finally:
            self._clear_action_running()

    def execute_action_blocking(self, action_name):
        if not self._is_safe_action(action_name):
            return False

        if not self._try_mark_action_running():
            return False

        try:
            with self.serial_lock:
                hiwonder.ActionGroupControl.runActionGroup(action_name)
                time.sleep(0.1)
            return True
        except Exception as e:
            self.get_logger().error(f"action failed: {e}")
            return False
        finally:
            self._clear_action_running()

    def execute_action_async(self, action_name):
        if not self._is_safe_action(action_name):
            return False

        if not self._try_mark_action_running():
            return False

        def run():
            try:
                with self.serial_lock:
                    hiwonder.ActionGroupControl.runActionGroup(action_name)
                    time.sleep(0.1)
            except Exception as e:
                self.get_logger().error(f"action failed: {e}")
            finally:
                self._clear_action_running()

        threading.Thread(target=run, daemon=True).start()
        return True

    def stop_current_action(self):
        if not self.is_action_running:
            return

        try:
            hiwonder.ActionGroupControl.stopActionGroup()
        except Exception as e:
            self.get_logger().error(f"stop action failed: {e}")

    def _set_bus_servo_pulse_nonblocking(self, servo_id, pulse, use_time):
        if self.is_action_running or self.is_shutting_down:
            return False

        if not self.serial_lock.acquire(blocking=False):
            return False

        try:
            self.ctl.set_bus_servo_pulse(servo_id, int(pulse), int(use_time))
            return True
        except Exception as e:
            self.get_logger().warning(f"bus servo write skipped: {e}")
            return False
        finally:
            self.serial_lock.release()

    def _set_pwm_servo_pulse_nonblocking(self, servo_id, pulse, use_time):
        if self.is_action_running or self.is_shutting_down:
            return False

        if not self.serial_lock.acquire(blocking=False):
            return False

        try:
            self.ctl.set_pwm_servo_pulse(servo_id, int(pulse), int(use_time))
            return True
        except Exception as e:
            self.get_logger().warning(f"pwm write skipped: {e}")
            return False
        finally:
            self.serial_lock.release()

    def imu_read_loop(self):
        while rclpy.ok() and not self.is_shutting_down:
            if not self.is_action_running and self.serial_lock.acquire(blocking=False):
                try:
                    imu_data = self.board.get_imu()
                    if imu_data:
                        self.current_gx, self.current_gy, self.current_gz = imu_data[3:]
                except Exception as e:
                    self.get_logger().warning(f"imu read skipped: {e}")
                finally:
                    self.serial_lock.release()

            time.sleep(0.02)

    def safe_shutdown(self):
        """Stop all live movement and return the body/head to a stable pose."""
        self.is_shutting_down = True
        self.get_logger().info("Shutdown: running stand_slow safe reset.")

        try:
            hiwonder.ActionGroupControl.stopActionGroup()
        except Exception as e:
            self.get_logger().warning(f"stop action skipped during shutdown: {e}")

        with self.action_state_lock:
            self.is_action_running = True

        try:
            with self.serial_lock:
                hiwonder.ActionGroupControl.runActionGroup('stand_slow')
                time.sleep(2.5)
                self.ctl.set_bus_servo_pulse(6, DEFAULT_PULSE, 500)
                self.ctl.set_bus_servo_pulse(7, DEFAULT_PULSE, 500)
                self.ctl.set_bus_servo_pulse(14, DEFAULT_PULSE, 500)
                self.ctl.set_bus_servo_pulse(15, DEFAULT_PULSE, 500)
                self.ctl.set_bus_servo_pulse(18, DEFAULT_PULSE, 500)
                self.ctl.set_pwm_servo_pulse(1, 1500, 500)
                self.ctl.set_pwm_servo_pulse(2, 1500, 500)
                time.sleep(0.5)
        except Exception as e:
            self.get_logger().error(f"safe shutdown failed: {e}")
        finally:
            self._clear_action_running()

    def _update_state(self):
        if self.state == 'INIT':
            if time.time() - self.init_start_time > 2.0:
                self.state = 'HEAD_SCAN'
                self.scan_start_time = time.time()
            return

        if self.current_face_size > 0:
            if self.state != 'TRACKING':
                self.stop_current_action()
                self.state = 'TRACKING'
                self.lock_counter = 0
            self.lost_counter = 0
            return

        if self.state == 'TRACKING':
            self.lost_counter += 1
            if self.lost_counter > 30:
                self.state = 'HEAD_SCAN'
                self.scan_start_time = time.time()
                self.lock_counter = 0

    def _log_state_change(self):
        if self.state != self.last_state:
            self.get_logger().info(f"state -> {self.state}")
            self.last_state = self.state

    def _get_latest_mimic_msg(self):
        with self.mimic_data_lock:
            if not self.has_new_mimic_msg:
                return None
            msg = self.latest_mimic_msg
            self.has_new_mimic_msg = False
            return msg

    def _largest_target_by_roi_type(self, msg, roi_type):
        best_target = None
        best_size = 0.0

        for target in msg.targets:
            for roi in target.rois:
                if roi.type != roi_type:
                    continue
                size = float(roi.rect.width) * float(roi.rect.height)
                if size > best_size:
                    best_target = target
                    best_size = size

        return best_target, best_size

    def _largest_hand_gesture(self, msg):
        hand_target, hand_size = self._largest_target_by_roi_type(msg, 'hand')
        if hand_target is None or hand_size <= 0 or not hand_target.attributes:
            return None
        return int(hand_target.attributes[0].value)

    def _target_points(self, target):
        if not target.points:
            return None
        points = target.points[0].point
        if len(points) < 13:
            return None
        return points

    def _point_xy(self, point):
        return float(point.x), float(point.y)

    def _distance(self, p1, p2):
        return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    def _angle_calculator(self, p1, p2, p3):
        l1 = self._distance(p2, p3)
        l2 = self._distance(p1, p3)
        l3 = self._distance(p1, p2)
        denom = 2.0 * l1 * l3
        if denom <= 1e-6:
            return None

        cos_2 = (l1 * l1 + l3 * l3 - l2 * l2) / denom
        if cos_2 < -1.0 or cos_2 > 1.0:
            return None
        return math.degrees(math.acos(cos_2))

    def _angle_mean_filter(self, name, angle):
        index = self.angle_index[name]
        self.angle_history[name][index % FILTER_WINDOW_SIZE] = int(angle)
        if index >= FILTER_WINDOW_SIZE:
            self.angle_filtered[name] = sum(self.angle_history[name]) / FILTER_WINDOW_SIZE
        else:
            self.angle_filtered[name] = int(angle)
        self.angle_index[name] += 1
        return self.angle_filtered[name]

    def _collision_detection_pulse_r(self, p6, p7):
        if p6 > DEFAULT_PULSE and p7 > DEFAULT_PULSE:
            r1 = 6.0 * math.cos((p7 - DEFAULT_PULSE) * math.pi / 800.0)
            r2 = 12.0 * math.sin(
                (
                    (p6 - DEFAULT_PULSE) * 90.0 / 400.0
                    - (90 - (p7 - DEFAULT_PULSE) * 90.0 / 400.0)
                )
                * math.pi
                / 180.0
            )
            return r2 > r1
        return False

    def _collision_detection_pulse_l(self, p14, p15):
        if p14 < DEFAULT_PULSE and p15 < DEFAULT_PULSE:
            l1 = 6.0 * math.cos((DEFAULT_PULSE - p15) * math.pi / 800.0)
            l2 = 12.0 * math.sin(
                (
                    (DEFAULT_PULSE - p14) * 90.0 / 400.0
                    - (90 - (DEFAULT_PULSE - p15) * 90.0 / 400.0)
                )
                * math.pi
                / 180.0
            )
            return l2 > l1
        return False

    def _process_mimic_message(self):
        now = time.time()
        if now - self.last_mimic_process_time < 0.08:
            return

        msg = self._get_latest_mimic_msg()
        if msg is None:
            self._log_mimic_debug("waiting for /tros_perc_fusion")
            return

        self.last_mimic_process_time = now
        gesture_val = self._largest_hand_gesture(msg)
        body_target, body_size = self._largest_target_by_roi_type(msg, 'body')
        hand_target, hand_size = self._largest_target_by_roi_type(msg, 'hand')

        self._log_mimic_debug(
            "msg "
            f"count={self.mimic_msg_count}, "
            f"gesture={gesture_val}, "
            f"hand_size={hand_size:.0f}, "
            f"body_size={body_size:.0f}, "
            f"start={self.start_control}, "
            f"imitating={self.imitating_control}, "
            f"gesture_mode={self.gesture_control}"
        )

        if gesture_val is None:
            return

        self._update_mimic_mode(gesture_val)
        if not self.start_control:
            return

        if body_target is None or body_size <= 0:
            return

        if self.imitating_control:
            self._imitate_arms(body_target)

        if self.gesture_control:
            self._process_gesture_drive(gesture_val)

    def _log_mimic_debug(self, text):
        if not self.mimic_debug:
            return

        now = time.time()
        if now - self.last_mimic_debug_time < 1.0:
            return

        self.last_mimic_debug_time = now
        self.get_logger().info(f"MIMIC debug: {text}")

    def _update_mimic_mode(self, gesture_val):
        if gesture_val in GESTURE_OK:
            self.start_num += 1
            self.end_num = 0
            if self.start_num > 3 and not self.start_control:
                self.start_control = True
                self.state = 'TRACKING'
                self.stop_current_action()
                self._set_pwm_servo_pulse_nonblocking(1, 1200, 300)
                self._set_pwm_servo_pulse_nonblocking(1, 1500, 300)
                self.get_logger().info("MIMIC: control enabled by OK gesture.")
            return

        if gesture_val in GESTURE_GOOD:
            self.end_num += 1
            self.start_num = 0
            if self.end_num > 10 and self.start_control:
                self.start_control = False
                self.gesture_control = False
                self.imitating_control = False
                self._set_bus_servo_pulse_nonblocking(18, DEFAULT_PULSE, 100)
                self.execute_action_async('bow')
                self.get_logger().info("MIMIC: control disabled by Good gesture.")
            return

        self.start_num = 0
        self.end_num = 0

        if not self.start_control:
            return

        if gesture_val in GESTURE_PALM:
            if not self.imitating_control:
                self.get_logger().info("MIMIC: arm imitation mode.")
            self.imitating_control = True
            self.gesture_control = False
            self._set_bus_servo_pulse_nonblocking(18, DEFAULT_PULSE, 100)
        else:
            if not self.gesture_control:
                self.get_logger().info("MIMIC: gesture drive mode.")
            self.gesture_control = True
            self.imitating_control = False
            self._set_bus_servo_pulse_nonblocking(18, DEFAULT_PULSE, 100)

    def _imitate_arms(self, body_target):
        points = self._target_points(body_target)
        if points is None:
            return

        p5 = self._point_xy(points[5])
        p6 = self._point_xy(points[6])
        p7 = self._point_xy(points[7])
        p8 = self._point_xy(points[8])
        p9 = self._point_xy(points[9])
        p10 = self._point_xy(points[10])
        p11 = self._point_xy(points[11])
        p12 = self._point_xy(points[12])

        self._imitate_right_arm(p6, p8, p10, p12)
        self._imitate_left_arm(p5, p7, p9, p11)

    def _imitate_right_arm(self, shoulder, elbow, wrist, hip):
        shoulder_angle = self._angle_calculator(elbow, shoulder, hip)
        if shoulder_angle is None:
            return

        filtered_shoulder = self._angle_mean_filter('right_shoulder', shoulder_angle)
        p7 = MAX_PULSE_RIGHT - (750.0 / 180.0) * filtered_shoulder
        p7 = max(MIN_PULSE, min(MAX_PULSE_RIGHT, int(p7)))

        elbow_angle = self._angle_calculator(shoulder, elbow, wrist)
        if elbow_angle is None:
            elbow_angle = 180.0

        filtered_elbow = self._angle_mean_filter('right_elbow', elbow_angle)
        dx = elbow[0] - shoulder[0]
        slope = (elbow[1] - shoulder[1]) / dx if abs(dx) > 1e-6 else 0.0
        val_y = slope * (wrist[0] - shoulder[0])
        if val_y > (wrist[1] - shoulder[1]):
            p6 = MIN_PULSE + (500.0 / 120.0) * (filtered_elbow - 60.0)
        else:
            p6 = MAX_PULSE_RIGHT - (300.0 / 120.0) * (filtered_elbow - 60.0)
        p6 = max(MIN_PULSE, min(MAX_PULSE_RIGHT, int(p6)))

        if not self._collision_detection_pulse_r(p6, p7):
            self._set_bus_servo_pulse_nonblocking(7, p7, 0)
            self._set_bus_servo_pulse_nonblocking(6, p6, 0)

    def _imitate_left_arm(self, shoulder, elbow, wrist, hip):
        shoulder_angle = self._angle_calculator(elbow, shoulder, hip)
        if shoulder_angle is None:
            return

        filtered_shoulder = self._angle_mean_filter('left_shoulder', shoulder_angle)
        p15 = 100.0 + (750.0 / 180.0) * filtered_shoulder
        p15 = max(MIN_PULSE, min(MAX_PULSE_LEFT, int(p15)))

        elbow_angle = self._angle_calculator(shoulder, elbow, wrist)
        if elbow_angle is None:
            elbow_angle = 180.0

        filtered_elbow = self._angle_mean_filter('left_elbow', elbow_angle)
        dx = elbow[0] - shoulder[0]
        slope = (elbow[1] - shoulder[1]) / dx if abs(dx) > 1e-6 else 0.0
        val_y = slope * (wrist[0] - shoulder[0])
        if val_y > (wrist[1] - shoulder[1]):
            p14 = MAX_PULSE_RIGHT - (400.0 / 120.0) * (filtered_elbow - 60.0)
        else:
            p14 = MIN_PULSE + (500.0 / 120.0) * (filtered_elbow - 60.0)
        p14 = max(MIN_PULSE, min(MAX_PULSE_LEFT, int(p14)))

        if not self._collision_detection_pulse_l(p14, p15):
            self._set_bus_servo_pulse_nonblocking(15, p15, 0)
            self._set_bus_servo_pulse_nonblocking(14, p14, 0)

    def _process_gesture_drive(self, gesture_val):
        if gesture_val in GESTURE_STOP:
            self.left_control_num = 0
            self.right_control_num = 0
            self._set_bus_servo_pulse_nonblocking(18, MAX_PULSE_RIGHT, 100)
            return

        if gesture_val in GESTURE_THUMB_LEFT:
            self.right_control_num += 1
            self.left_control_num = 0
            if self.right_control_num > 2:
                self.execute_action_async('right_move_10')
                self.right_control_num = 0
            return

        if gesture_val in GESTURE_THUMB_RIGHT:
            self.left_control_num += 1
            self.right_control_num = 0
            if self.left_control_num > 2:
                self.execute_action_async('left_move_10')
                self.left_control_num = 0
            return

        self.left_control_num = 0
        self.right_control_num = 0

    def _track_head_pose_only(self):
        if self.current_face_size <= 0:
            return

        fx = self.target_x if abs(self.target_x - self.center_x) > 25 else self.center_x
        fy = self.target_y if abs(self.target_y - self.center_y) > 25 else self.center_y

        self.x_pid.update(fx)
        self.y_pid.update(fy)

        self.x_dis += max(-30, min(30, int(self.x_pid.output)))
        self.y_dis += max(-30, min(30, int(self.y_pid.output)))

    def _track_target(self):
        fx = self.target_x if abs(self.target_x - self.center_x) > 25 else self.center_x
        fy = self.target_y if abs(self.target_y - self.center_y) > 25 else self.center_y

        self.x_pid.update(fx)
        self.y_pid.update(fy)

        self.x_dis += max(-30, min(30, int(self.x_pid.output)))
        self.y_dis += max(-30, min(30, int(self.y_pid.output)))

        if self.current_face_size > 150:
            if self.execute_action_async('back_fast'):
                self.lock_counter = 0
            return

        if 0 < self.current_face_size < 50:
            if self.execute_action_async('go_forward'):
                self.lock_counter = 0
            return

        is_centered = (
            abs(self.target_x - self.center_x) <= 25
            and abs(self.target_y - self.center_y) <= 25
        )
        if is_centered:
            self.lock_counter += 1
            if self.lock_counter > 60:
                self.get_logger().info("target locked: bow")
                if self.execute_action_async('bow'):
                    self.lock_counter = 0
        else:
            self.lock_counter = 0

    def _head_scan(self):
        elapsed = time.time() - self.scan_start_time
        if elapsed < 4.0:
            self.x_dis = int(1500 + math.sin(elapsed * 1.5) * 500)
            self.y_dis = int(1500 + math.sin(elapsed * 3.0) * 300)
        else:
            self.state = 'BODY_SCAN'
            self.scan_start_time = time.time()

    def _body_scan(self):
        elapsed = time.time() - self.scan_start_time
        if elapsed < 25.0:
            self.x_dis = 1500
            self.y_dis = int(1500 + math.sin(elapsed * 2.0) * 300)
            self.execute_action_async('turn_left')
        else:
            self.state = 'HEAD_SCAN'
            self.scan_start_time = time.time()

    def _publish_servo_pwm(self):
        self.x_dis = max(500, min(2500, self.x_dis))
        self.y_dis = max(1000, min(2000, self.y_dis))

        yaw_comp = int(self.current_gz * self.k_yaw)
        pitch_comp = int(self.current_gy * self.k_pitch)

        tx = max(500, min(2500, self.x_dis + yaw_comp))
        ty = max(1000, min(2000, self.y_dis + pitch_comp))

        self.smoothed_x = self.smoothed_x * 0.5 + tx * 0.5
        self.smoothed_y = self.smoothed_y * 0.5 + ty * 0.5

        if not self.serial_lock.acquire(blocking=False):
            return

        try:
            self.ctl.set_pwm_servo_pulse(1, int(self.smoothed_y), 30)
            self.ctl.set_pwm_servo_pulse(2, int(self.smoothed_x), 30)
        except Exception as e:
            self.get_logger().warning(f"pwm write skipped: {e}")
        finally:
            self.serial_lock.release()

    def servo_control_loop(self):
        use_time = 0.03

        while rclpy.ok() and not self.is_shutting_down:
            self._process_mimic_message()

            if self.start_control:
                self._track_head_pose_only()
                if not self.is_action_running:
                    self._publish_servo_pwm()
                time.sleep(use_time)
                continue

            self._update_state()
            self._log_state_change()

            if self.is_action_running:
                time.sleep(use_time)
                continue

            if self.state == 'TRACKING':
                self._track_target()
            elif self.state == 'HEAD_SCAN':
                self._head_scan()
            elif self.state == 'BODY_SCAN':
                self._body_scan()

            if self.is_action_running:
                time.sleep(use_time)
                continue

            self._publish_servo_pwm()
            time.sleep(use_time)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RobotControlNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if node is not None:
            node.get_logger().info("KeyboardInterrupt: safe reset requested.")
    finally:
        if node is not None:
            node.safe_shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
