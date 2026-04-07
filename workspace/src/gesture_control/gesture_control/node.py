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
        # Publishing to /target_joint_angles so robot_control_node can translate it to Gazebo
        self.publisher_ = self.create_publisher(JointState, '/target_joint_angles', 10)
        
        # Initialize MediaPipe Hands
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7
        )
        self.mp_draw = mp.solutions.drawing_utils

        # Initialize Webcam
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open webcam!")

        # 5 DOF State: Base, Shoulder, Elbow, Wrist, Gripper
        self.smoothed_angles = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.alpha = 0.2  # Smoothing factor (moving average)

        self.timer_period = 0.05  # 20 Hz
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.get_logger().info('Gesture Control Node started.')

    def map_range(self, x, in_min, in_max, out_min, out_max):
        return max(min((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min, max(out_min, out_max)), min(out_min, out_max))

    def timer_callback(self):
        if not self.cap.isOpened():
            return

        success, img = self.cap.read()
        if not success:
            self.get_logger().error("Ignoring empty camera frame.")
            return

        img = cv2.flip(img, 1) # Mirror image
        img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        results = self.hands.process(img_rgb)

        raw_angles = self.smoothed_angles.copy()

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                self.mp_draw.draw_landmarks(img, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                
                wrist = hand_landmarks.landmark[self.mp_hands.HandLandmark.WRIST]
                thumb_tip = hand_landmarks.landmark[self.mp_hands.HandLandmark.THUMB_TIP]
                index_tip = hand_landmarks.landmark[self.mp_hands.HandLandmark.INDEX_FINGER_TIP]
                middle_tip = hand_landmarks.landmark[self.mp_hands.HandLandmark.MIDDLE_FINGER_TIP]
                ring_tip = hand_landmarks.landmark[self.mp_hands.HandLandmark.RING_FINGER_TIP]

                # 1. Base (Joint 1) -> Wrist X
                raw_angles[0] = self.map_range(wrist.x, 0.2, 0.8, -1.57, 1.57)

                # 2. Shoulder (Joint 2) -> Index finger Y
                raw_angles[1] = self.map_range(index_tip.y, 0.1, 0.9, -1.57, 1.57)

                # 3. Elbow (Joint 3) -> Middle finger Y
                raw_angles[2] = self.map_range(middle_tip.y, 0.1, 0.9, -1.57, 1.57)

                # 4. Wrist (Joint 4) -> Ring finger Y
                raw_angles[3] = self.map_range(ring_tip.y, 0.1, 0.9, -1.57, 1.57)

                # 5. Gripper (Joint 5) -> Distance between thumb and index
                dist = math.dist([thumb_tip.x, thumb_tip.y], [index_tip.x, index_tip.y])
                raw_angles[4] = self.map_range(dist, 0.05, 0.3, 0.0, 0.5)

        # Smooth the angles
        for i in range(5):
            self.smoothed_angles[i] = self.alpha * raw_angles[i] + (1.0 - self.alpha) * self.smoothed_angles[i]

        # Publish the joint commands
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"]
        msg.position = self.smoothed_angles
        self.publisher_.publish(msg)

        # Display feed
        cv2.imshow('Gesture Control', img)
        if cv2.waitKey(1) & 0xFF == 27: # ESC to close
            self.get_logger().info("ESC pressed, shutting down.")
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
