#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import math
import cv2
import mediapipe as mp
import numpy as np
import yaml
import os

class GestureControlNode(Node):
    def __init__(self):
        super().__init__('gesture_control_node')
        self.publisher_ = self.create_publisher(JointState, '/gesture/joint_commands', 10)
        self.pub_macro = self.create_publisher(String, '/gesture/macro_feedback', 10)
        
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=2,
            min_detection_confidence=0.8,
            min_tracking_confidence=0.8
        )
        self.mp_draw = mp.solutions.drawing_utils

        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open webcam!")

        self.raw_angles = np.zeros(5)
        self.smoothed_angles = np.zeros(5)
        self.last_published_angles = np.zeros(5)
        
        self.alpha = 0.15 # Stronger EMA
        
        # Max ~10 Hz
        self.timer_period = 0.1 
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        
        # Adaptive Learning & Calibration Config
        self.config_path = os.path.expanduser('~/.ros/adaptive_gesture_config.yaml')
        self.user_speed_preference = 1.0
        self.load_adaptive_config()
        
        self.is_training_mode = False
        self.training_frames = 0
        self.get_logger().info('Premium Spatial Multi-Hand CV Online.')

    def load_adaptive_config(self):
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, 'r') as f:
                    config = yaml.safe_load(f)
                    self.user_speed_preference = config.get('speed_multiplier', 1.0)
            except Exception:
                pass

    def save_adaptive_config(self):
        config = {'speed_multiplier': self.user_speed_preference}
        try:
            with open(self.config_path, 'w') as f:
                yaml.dump(config, f)
        except Exception as e:
            self.get_logger().error(f"Failed saving config: {e}")

    def evaluate_preset(self, landmarks, handedness):
        # Calculate distance of finger tips from wrist
        pw = np.array([landmarks.landmark[0].x, landmarks.landmark[0].y])
        p_index = np.array([landmarks.landmark[8].x, landmarks.landmark[8].y])
        p_middle = np.array([landmarks.landmark[12].x, landmarks.landmark[12].y])
        p_pinky = np.array([landmarks.landmark[20].x, landmarks.landmark[20].y])
        
        d_index = np.linalg.norm(p_index - pw)
        d_middle = np.linalg.norm(p_middle - pw)
        
        if d_index < 0.15 and d_middle < 0.15: # Fist ✊
            return "RESET"
        elif d_index > 0.4 and d_middle > 0.4 and np.linalg.norm(p_pinky - pw) > 0.4: # Open Hand ✋
            return "STOP"
        return "NONE"
        
    def evaluate_left_selector(self, landmarks):
        # Determine which finger is upright to select joint
        # Thumb->Base(0), Index->Shoulder(1), Middle->Elbow(2), Ring->Wrist(3), Pinky->Gripper(4)
        pw = np.array([landmarks.landmark[0].x, landmarks.landmark[0].y])
        joints_selected = []
        
        # Basic heuristic evaluating Y distance from Wrist
        fingers = [
            (0, 4),   # Thumb
            (1, 8),   # Index
            (2, 12),  # Middle
            (3, 16),  # Ring
            (4, 20)   # Pinky
        ]
        
        for joint_idx, tip_idx in fingers:
            p_tip = np.array([landmarks.landmark[tip_idx].x, landmarks.landmark[tip_idx].y])
            dist = np.linalg.norm(p_tip - pw)
            if dist > 0.35: # Extended
                joints_selected.append(joint_idx)
                
        return joints_selected

    def timer_callback(self):
        if not self.cap.isOpened():
            return

        success, img = self.cap.read()
        if not success:
            return

        img = cv2.flip(img, 1)
        img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        results = self.hands.process(img_rgb)

        left_found = False
        right_found = False
        
        preset_action = "NONE"
        right_velocity = 0.0
        active_joints = []
        
        if results.multi_hand_landmarks and results.multi_handedness:
            for hand_landmarks, handedness in zip(results.multi_hand_landmarks, results.multi_handedness):
                self.mp_draw.draw_landmarks(img, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                label = handedness.classification[0].label

                # Left Hand: Joint Selection
                if label == "Left":
                    left_found = True
                    active_joints = self.evaluate_left_selector(hand_landmarks)
                    preset_action = self.evaluate_preset(hand_landmarks, "Left")

                # Right Hand: Motion Control (Velocity)
                elif label == "Right":
                    right_found = True
                    wrist = hand_landmarks.landmark[self.mp_hands.HandLandmark.WRIST]
                    middle_mcp = hand_landmarks.landmark[self.mp_hands.HandLandmark.MIDDLE_FINGER_MCP]
                    
                    dx = middle_mcp.x - wrist.x
                    dy = middle_mcp.y - wrist.y
                    
                    roll_angle = math.atan2(dy, dx) + (math.pi / 2.0)
                    pitch_val = middle_mcp.z - wrist.z
                    
                    if abs(roll_angle) > 0.15:
                        base_velocity = roll_angle * 0.2
                        speed_factor = 1.0 + abs(pitch_val) * 15.0
                        right_velocity = base_velocity * speed_factor * self.user_speed_preference

        key = cv2.waitKey(1) & 0xFF
        if key == ord('t'):
            self.is_training_mode = not self.is_training_mode
            if self.is_training_mode:
                self.user_speed_preference += 0.2 # Adaptive scaling based on User
                self.save_adaptive_config()

        # PRESET ENFORCEMENT & TWO-HAND LOCK
        if preset_action == "STOP" or not (left_found and right_found):
            msg = String()
            msg.data = "MACRO: STOP / HANDS LOST"
            self.pub_macro.publish(msg)
            
            cv2.putText(img, "TRACKING FROZEN", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            cv2.imshow('AR Grade Vision Control', img)
            if key == 27:
                rclpy.shutdown()
            return

        if preset_action == "RESET":
            self.raw_angles = np.zeros(5)
            
        # Apply integration logic ONLY mapped to active joints 
        if right_velocity != 0.0:
            for j_idx in active_joints:
                self.raw_angles[j_idx] += right_velocity
                
                # Clamp manually
                if j_idx == 4:
                    self.raw_angles[j_idx] = max(0.0, min(0.5, self.raw_angles[j_idx]))
                else:
                    self.raw_angles[j_idx] = max(-1.57, min(1.57, self.raw_angles[j_idx]))

        # Filter EMA (Jerk Limiting / Smoothing)
        self.smoothed_angles = (self.alpha * self.raw_angles) + ((1.0 - self.alpha) * self.smoothed_angles)

        # Smooth Jerk Limit Gating
        max_shift = np.max(np.abs(self.smoothed_angles - self.last_published_angles))
        if max_shift > 0.01:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ["joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"]
            msg.position = self.smoothed_angles.tolist()
            self.publisher_.publish(msg)
            self.last_published_angles = np.copy(self.smoothed_angles)
            
            m_msg = String()
            m_msg.data = f"MACRO: Tracking [{len(active_joints)} J] | VEL: {right_velocity:.2f}"
            self.pub_macro.publish(m_msg)

        if self.is_training_mode:
            cv2.putText(img, "TRAINING & ADAPTING", (50, 100), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 255), 2)
            
        cv2.imshow('AR Grade Vision Control', img)
        if key == 27:
            rclpy.shutdown()

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = GestureControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
