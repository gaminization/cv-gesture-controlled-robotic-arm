import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from PyQt5.QtWidgets import QApplication, QWidget, QVBoxLayout, QHBoxLayout, QSlider, QLabel
from PyQt5.QtCore import Qt, QTimer

class ROS2GuiNode(Node):
    def __init__(self):
        super().__init__('manual_control_gui')
        # Publishing to /target_joint_angles so robot_control_node can translate it to Gazebo trajectories
        self.publisher_ = self.create_publisher(JointState, '/target_joint_angles', 10)

    def publish_joints(self, joint_angles):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"]
        msg.position = joint_angles
        self.publisher_.publish(msg)

class ManualControlApp(QWidget):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.init_ui()

        # Timer to handle ROS2 spinning and publishing
        self.timer = QTimer()
        self.timer.timeout.connect(self.ros_loop)
        self.timer.start(50)  # 20 Hz update rate

    def init_ui(self):
        self.setWindowTitle('Robotic Arm Manual Control')
        self.resize(400, 300)
        
        main_layout = QVBoxLayout()
        
        self.sliders = {}
        # Configuration mapping label to (min, max) in float limits
        self.joint_config = {
            'Base': (-1.57, 1.57),
            'Shoulder': (-1.0, 1.0),
            'Elbow': (-1.0, 1.0),
            'Wrist': (-1.0, 1.0),
            'Gripper': (0.0, 1.0)
        }
        
        # We use an integer range of 0 to 1000 for sliding smoothly
        for name, (min_val, max_val) in self.joint_config.items():
            row_layout = QHBoxLayout()
            
            label = QLabel(name)
            label.setMinimumWidth(80)
            
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(0)
            slider.setMaximum(1000)
            
            # Start at center (or 0 for Gripper)
            if name == 'Gripper':
                slider.setValue(0)
            else:
                slider.setValue(500)
                
            value_label = QLabel("0.00")
            value_label.setMinimumWidth(50)
            
            # Update value label on change
            slider.valueChanged.connect(lambda val, l=value_label, mi=min_val, ma=max_val: 
                                        l.setText(f"{(mi + (val / 1000.0) * (ma - mi)):.2f}"))
            
            row_layout.addWidget(label)
            row_layout.addWidget(slider)
            row_layout.addWidget(value_label)
            
            main_layout.addLayout(row_layout)
            self.sliders[name] = slider

        self.setLayout(main_layout)

    def ros_loop(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.01)
        
        joint_angles = []
        for name, slider in self.sliders.items():
            min_val, max_val = self.joint_config[name]
            val = slider.value()
            float_val = min_val + (val / 1000.0) * (max_val - min_val)
            joint_angles.append(float_val)
            
        self.ros_node.publish_joints(joint_angles)

def main(args=None):
    rclpy.init(args=args)
    ros_node = ROS2GuiNode()
    
    app = QApplication(sys.argv)
    ex = ManualControlApp(ros_node)
    ex.show()
    
    # Exec handles the QT event loop until window is closed
    sys.exit_code = app.exec_()
    
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(sys.exit_code)

if __name__ == '__main__':
    main()
