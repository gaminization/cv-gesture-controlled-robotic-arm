#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import cv2
import mediapipe as mp
import numpy as np

class GestureControlNode(Node):
    def __init__(self):
        super().__init__('gesture_control_node')
        self.publisher_ = self.create_publisher(JointState, '/gesture/joint_commands', 10)
        
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=2,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7
        )
        self.mp_draw = mp.solutions.drawing_utils

        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open webcam!")

        self.raw_angles = np.zeros(5)
        self.raw_angles[4] = 0.0 # Initialize gripper explicitly to 0
        
        self.smoothed_angles = np.zeros(5)
        self.last_published_angles = np.zeros(5)
        
        self.global_offset = 0.0
        
        self.alpha = 0.2
        self.deadzone_threshold = 0.05 # rad
        
        # Max 10 Hz
        self.timer_period = 0.1 
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.get_logger().info('Gesture Control Stabilized Node started.')

    def map_range(self, x, in_min, in_max, out_min, out_max):
        return max(min((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min, max(out_min, out_max)), min(out_min, out_max))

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
        target = np.copy(self.raw_angles)
        
        if results.multi_hand_landmarks and results.multi_handedness:
            for hand_landmarks, handedness in zip(results.multi_hand_landmarks, results.multi_handedness):
                self.mp_draw.draw_landmarks(img, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                
                label = handedness.classification[0].label

                if label == "Left":
                    left_found = True
                    thumb = hand_landmarks.landmark[self.mp_hands.HandLandmark.THUMB_TIP]
                    index = hand_landmarks.landmark[self.mp_hands.HandLandmark.INDEX_FINGER_TIP]
                    middle = hand_landmarks.landmark[self.mp_hands.HandLandmark.MIDDLE_FINGER_TIP]
                    ring = hand_landmarks.landmark[self.mp_hands.HandLandmark.RING_FINGER_TIP]
                    pinky = hand_landmarks.landmark[self.mp_hands.HandLandmark.PINKY_TIP]

                    target[0] = self.map_range(thumb.y, 0.1, 0.9, -1.57, 1.57)    
                    target[1] = self.map_range(index.y, 0.1, 0.9, -1.57, 1.57)    
                    target[2] = self.map_range(middle.y, 0.1, 0.9, -1.57, 1.57)   
                    target[3] = self.map_range(ring.y, 0.1, 0.9, -1.57, 1.57)     
                    
                    # Gripper Clamp and Map
                    target[4] = self.map_range(pinky.y, 0.3, 0.7, 0.0, 0.5)

                elif label == "Right":
                    right_found = True
                    wrist = hand_landmarks.landmark[self.mp_hands.HandLandmark.WRIST]
                    middle_mcp = hand_landmarks.landmark[self.mp_hands.HandLandmark.MIDDLE_FINGER_MCP]
                    
                    dx = middle_mcp.x - wrist.x
                    dy = middle_mcp.y - wrist.y
                    angle = math.atan2(dy, dx)
                    normalized_rotation = angle + (math.pi / 2.0)
                    
                    if abs(normalized_rotation) > 0.3:
                        velocity = normalized_rotation * 0.1
                        self.global_offset += velocity

        # IF BOTH HANDS ARE NOT DETECTED: DO NOT MOVE ROBOT
        if not (left_found and right_found):
            # Display anyway but skip evaluation
            cv2.imshow('Gesture Control', img)
            if cv2.waitKey(1) & 0xFF == 27:
                rclpy.shutdown()
            return
            
        self.global_offset = max(-1.0, min(1.0, self.global_offset))

        # Check deadzone: only apply new target from vision if it moved significantly
        for i in range(5):
            delta = abs(target[i] - self.raw_angles[i])
            if delta > self.deadzone_threshold:
                self.raw_angles[i] = target[i]
                
        # Calculate final rotated targets
        final_targets = np.copy(self.raw_angles)
        for i in range(4):
            final_targets[i] += self.global_offset

        # Filter
        self.smoothed_angles = (self.alpha * final_targets) + ((1.0 - self.alpha) * self.smoothed_angles)

        # Ensure clamp on smoothed gripper array element just in case
        self.smoothed_angles[4] = max(0.0, min(0.5, self.smoothed_angles[4]))

        # Update gating: Only publish if final smoothed changed
        max_shift = np.max(np.abs(self.smoothed_angles - self.last_published_angles))
        if max_shift > 0.02:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ["joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"]
            msg.position = self.smoothed_angles.tolist()
            self.publisher_.publish(msg)
            self.last_published_angles = np.copy(self.smoothed_angles)

        cv2.imshow('Gesture Control', img)
        if cv2.waitKey(1) & 0xFF == 27:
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
