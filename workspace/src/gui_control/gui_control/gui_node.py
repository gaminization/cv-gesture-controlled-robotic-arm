#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from std_msgs.msg import String

from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QSlider, QLabel, QGroupBox, QRadioButton, QTabWidget, QComboBox, QCheckBox)
from PyQt5.QtCore import Qt, QTimer

class ROS2GuiNode(Node):
    def __init__(self):
        super().__init__('robot_gui_node')
        self.pub_mode = self.create_publisher(String, '/control_mode', 10)
        self.pub_ik_mode = self.create_publisher(String, '/ik_mode', 10)
        self.pub_plan_toggles = self.create_publisher(String, '/plan_toggles', 10)
        self.pub_joints = self.create_publisher(JointState, '/gui/joint_commands', 10)
        self.pub_ee = self.create_publisher(Pose, '/gui/ee_commands', 10)
        self.sub_state = self.create_subscription(JointState, '/joint_states', self.state_cb, 10)
        
        self.current_joints = {"joint_base": 0.0, "joint_shoulder": 0.0, "joint_elbow": 0.0, 
                               "joint_wrist": 0.0, "joint_gripper_right": 0.0}

    def state_cb(self, msg):
        for i, name in enumerate(msg.name):
            if name in self.current_joints:
                self.current_joints[name] = msg.position[i]

    def publish_mode(self, mode):
        msg = String()
        msg.data = mode
        self.pub_mode.publish(msg)
        
    def publish_ik_mode(self, ik_mode):
        msg = String()
        msg.data = ik_mode
        self.pub_ik_mode.publish(msg)
        
    def publish_toggles(self, orientation_enabled, cartesian_enabled):
        msg = String()
        msg.data = f"{int(orientation_enabled)},{int(cartesian_enabled)}"
        self.pub_plan_toggles.publish(msg)

    def publish_joints(self, joint_angles):
        msg = JointState()
        msg.name = ["joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"]
        msg.position = joint_angles
        self.pub_joints.publish(msg)

    def publish_ee(self, x, y, z, gripper_cmd):
        msg = Pose()
        msg.position.x = x
        msg.position.y = y
        msg.position.z = z
        # Encode gripper command in orientation X to avoid creating custom msg type
        msg.orientation.x = gripper_cmd 
        self.pub_ee.publish(msg)


class ArmGuiApp(QWidget):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.init_ui()
        self.ros_node.publish_mode("FK")

        self.timer = QTimer()
        self.timer.timeout.connect(self.ros_loop)
        self.timer.start(50) # 20 Hz

    def init_ui(self):
        self.setWindowTitle('Industrial Control Dashboard')
        self.resize(650, 600)
        self.setStyleSheet("""
            QWidget { background-color: #1e1e2e; color: #cdd6f4; font-family: sans-serif; font-size: 12px; }
            QGroupBox { border: 1px solid #45475a; border-radius: 5px; margin-top: 15px; font-weight: bold; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QSlider::groove:horizontal { border: 1px solid #45475a; height: 8px; background: #313244; margin: 2px 0; border-radius: 4px; }
            QSlider::handle:horizontal { background: #89b4fa; border: 1px solid #1e1e2e; width: 14px; margin: -4px 0; border-radius: 7px; }
            QPushButton { background-color: #313244; border: 1px solid #585b70; border-radius: 4px; padding: 6px; }
            QComboBox { background-color: #313244; border: 1px solid #585b70; border-radius: 4px; padding: 4px; }
        """)
        
        main_layout = QVBoxLayout()
        
        # 1. MODE SELECTOR (Strict)
        mode_group = QGroupBox("Active Control Mode (Strict ISO)")
        mode_layout = QHBoxLayout()
        self.radio_fk = QRadioButton("FK (Joints)")
        self.radio_fk.setChecked(True)
        self.radio_ik = QRadioButton("IK (Cartesian)")
        self.radio_moveit = QRadioButton("MOVEIT")
        self.radio_gesture = QRadioButton("GESTURE")
        
        self.radio_fk.clicked.connect(lambda: self.ros_node.publish_mode("FK"))
        self.radio_ik.clicked.connect(lambda: self.ros_node.publish_mode("IK"))
        self.radio_moveit.clicked.connect(lambda: self.ros_node.publish_mode("MOVEIT"))
        self.radio_gesture.clicked.connect(lambda: self.ros_node.publish_mode("GESTURE"))
        
        mode_layout.addWidget(self.radio_fk)
        mode_layout.addWidget(self.radio_ik)
        mode_layout.addWidget(self.radio_moveit)
        mode_layout.addWidget(self.radio_gesture)
        mode_group.setLayout(mode_layout)
        main_layout.addWidget(mode_group)

        # 2. IK/PLANNING UPGRADES
        plan_group = QGroupBox("Planning Options")
        plan_layout = QHBoxLayout()
        
        ik_label = QLabel("IK Solver:")
        self.ik_combo = QComboBox()
        self.ik_combo.addItems(["analytical", "kdl", "trac_ik"])
        self.ik_combo.currentTextChanged.connect(self.ros_node.publish_ik_mode)
        
        self.cb_orient = QCheckBox("Orientation Constraint (Weighted)")
        self.cb_cart = QCheckBox("Cartesian Path Planning")
        
        plan_layout.addWidget(ik_label)
        plan_layout.addWidget(self.ik_combo)
        plan_layout.addWidget(self.cb_orient)
        plan_layout.addWidget(self.cb_cart)
        plan_group.setLayout(plan_layout)
        main_layout.addWidget(plan_group)

        # TAB WIDGET
        self.tabs = QTabWidget()
        
        # --- TAB 1: JOINT CONTROL (FK) ---
        self.tab_joints = QWidget()
        tab_joints_layout = QVBoxLayout()
        self.joint_sliders = []
        self.joint_config = [
            ("Base", -1.57, 1.57, 0.0),
            ("Shoulder", -1.57, 1.57, 0.0),
            ("Elbow", -1.57, 1.57, 0.0),
            ("Wrist", -1.57, 1.57, 0.0),
            ("Gripper", 0.0, 0.5, 0.0)
        ]
        for name, min_v, max_v, def_v in self.joint_config:
            row = QHBoxLayout()
            lbl = QLabel(name)
            lbl.setMinimumWidth(80)
            
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(0)
            slider.setMaximum(1000)
            target_val = int(((def_v - min_v) / (max_v - min_v)) * 1000)
            slider.setValue(target_val)
            
            val_lbl = QLabel(f"{def_v:.2f}")
            val_lbl.setMinimumWidth(50)
            
            slider.valueChanged.connect(lambda val, l=val_lbl, mi=min_v, ma=max_v: l.setText(f"{(mi + (val/1000.0)*(ma-mi)):.2f}"))
            
            row.addWidget(lbl)
            row.addWidget(slider)
            row.addWidget(val_lbl)
            tab_joints_layout.addLayout(row)
            self.joint_sliders.append((slider, min_v, max_v))
        self.tab_joints.setLayout(tab_joints_layout)
        
        # --- TAB 2: CARTESIAN CONTROL (IK) ---
        self.tab_cartesian = QWidget()
        tab_cart_layout = QVBoxLayout()
        self.cart_sliders = []
        self.cart_config = [
            ("X Coord", 0.0, 0.4, 0.2),
            ("Y Coord", -0.4, 0.4, 0.0),
            ("Z Coord", 0.0, 0.4, 0.2)
        ]
        for name, min_v, max_v, def_v in self.cart_config:
            row = QHBoxLayout()
            lbl = QLabel(name)
            lbl.setMinimumWidth(80)
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(0)
            slider.setMaximum(1000)
            target_val = int(((def_v - min_v) / (max_v - min_v)) * 1000)
            slider.setValue(target_val)
            val_lbl = QLabel(f"{def_v:.2f}")
            val_lbl.setMinimumWidth(50)
            slider.valueChanged.connect(lambda val, l=val_lbl, mi=min_v, ma=max_v: l.setText(f"{(mi + (val/1000.0)*(ma-mi)):.2f}"))
            
            row.addWidget(lbl)
            row.addWidget(slider)
            row.addWidget(val_lbl)
            tab_cart_layout.addLayout(row)
            self.cart_sliders.append((slider, min_v, max_v))
        self.tab_cartesian.setLayout(tab_cart_layout)
        
        self.tabs.addTab(self.tab_joints, "FK Parameters")
        self.tabs.addTab(self.tab_cartesian, "IK Settings / Target")
        main_layout.addWidget(self.tabs)

        # STATE FEEDBACK
        fb_group = QGroupBox("Live Encoder Feedback")
        self.fb_lbl = QLabel("Awaiting data...")
        fb_layout = QVBoxLayout()
        fb_layout.addWidget(self.fb_lbl)
        fb_group.setLayout(fb_layout)
        main_layout.addWidget(fb_group)
        
        self.setLayout(main_layout)

    def ros_loop(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.01)
        
        # Publish Toggles
        self.ros_node.publish_toggles(self.cb_orient.isChecked(), self.cb_cart.isChecked())
        
        # Publish Commands based on active mode
        grip_slider, g_min, g_max = self.joint_sliders[4]
        g_val = g_min + (grip_slider.value()/1000.0)*(g_max - g_min)

        if self.radio_fk.isChecked():
            j_cmds = []
            for s, mi, ma in self.joint_sliders:
                val = mi + (s.value()/1000.0)*(ma - mi)
                j_cmds.append(val)
            self.ros_node.publish_joints(j_cmds)
            
        elif self.radio_ik.isChecked() or self.radio_moveit.isChecked():
            # Send End effector targets
            x_s, x_min, x_max = self.cart_sliders[0]
            y_s, y_min, y_max = self.cart_sliders[1]
            z_s, z_min, z_max = self.cart_sliders[2]
            x = x_min + (x_s.value()/1000.0)*(x_max - x_min)
            y = y_min + (y_s.value()/1000.0)*(y_max - y_min)
            z = z_min + (z_s.value()/1000.0)*(z_max - z_min)
            self.ros_node.publish_ee(x, y, z, g_val)
        
        # Update Feedback string
        j = self.ros_node.current_joints
        state_str = f"B: {j['joint_base']:.2f} | Sh: {j['joint_shoulder']:.2f} | El: {j['joint_elbow']:.2f} | Wr: {j['joint_wrist']:.2f} | Gr: {j['joint_gripper_right']:.2f}"
        self.fb_lbl.setText(state_str)

def main(args=None):
    rclpy.init(args=args)
    ros_node = ROS2GuiNode()
    
    app = QApplication(sys.argv)
    ex = ArmGuiApp(ros_node)
    ex.show()
    
    sys.exit_code = app.exec_()
    
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(sys.exit_code)

if __name__ == '__main__':
    main()
