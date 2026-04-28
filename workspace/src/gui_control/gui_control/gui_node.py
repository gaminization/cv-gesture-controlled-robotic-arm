#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from std_msgs.msg import String

from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QSlider, QLabel, QGroupBox, QRadioButton, 
                             QTabWidget, QComboBox, QCheckBox, QFrame)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QColor
import pygame
pygame.mixer.init()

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
        self.setWindowTitle('Industrial Control Dashboard - Premium Modality Console')
        self.resize(800, 700)
        self.setStyleSheet("""
            QWidget { 
                background-color: #0f172a; 
                color: #e2e8f0; 
                font-family: 'Segoe UI', Inter, sans-serif; 
                font-size: 13px; 
            }
            QGroupBox { 
                border: 1px solid #334155; 
                border-radius: 8px; 
                margin-top: 20px; 
                font-weight: bold; 
                background-color: #1e293b;
            }
            QGroupBox::title { 
                subcontrol-origin: margin; 
                left: 15px; 
                padding: 0 8px; 
                color: #38bdf8;
                font-size: 14px;
            }
            QSlider::groove:horizontal { 
                border: 1px solid #334155; 
                height: 10px; 
                background: #0f172a; 
                margin: 2px 0; 
                border-radius: 5px; 
            }
            QSlider::handle:horizontal { 
                background: #0ea5e9; 
                border: 1px solid #0284c7; 
                width: 18px; 
                margin: -4px 0; 
                border-radius: 9px; 
            }
            QSlider::handle:horizontal:hover {
                background: #38bdf8;
            }
            QPushButton { 
                background-color: #334155; 
                border: 1px solid #475569; 
                border-radius: 6px; 
                padding: 10px; 
                color: #f8fafc;
                font-weight: 600;
            }
            QPushButton:hover { background-color: #475569; border-color: #64748b;}
            QPushButton:pressed { background-color: #0ea5e9; color: #ffffff; }
            QRadioButton { padding: 5px; font-weight: 600; }
            QRadioButton::indicator { width: 16px; height: 16px; border-radius: 8px; border: 2px solid #64748b; }
            QRadioButton::indicator:checked { background-color: #0ea5e9; border: 2px solid #e0f2fe; }
            QComboBox { background-color: #334155; border: 1px solid #475569; border-radius: 6px; padding: 6px; }
            QTabWidget::pane { border: 1px solid #334155; border-radius: 6px; }
            QTabBar::tab { background: #1e293b; padding: 8px 16px; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 2px; }
            QTabBar::tab:selected { background: #334155; color: #38bdf8; font-weight: bold; border-bottom: 2px solid #0ea5e9;}
            QLabel { color: #cbd5e1; }
        """)
        
        main_layout = QVBoxLayout()
        
        # 1. PREMIUM HEADER / MODE SELECTOR (Modern Toolbar Layout)
        mode_group = QGroupBox("Core Control Architectures")
        mode_layout = QHBoxLayout()
        
        self.radio_fk = QRadioButton("FK (Joints)")
        self.radio_fk.setChecked(True)
        self.radio_ik = QRadioButton("IK (Cartesian)")
        self.radio_moveit = QRadioButton("MoveIt (Planning)")
        self.radio_gesture = QRadioButton("Gesture (3D Depth)")
        self.radio_voice = QRadioButton("Voice (AI Intent)")
        self.radio_vr = QRadioButton("VR Control (Sim)")
        
        for r_btn, tag in [(self.radio_fk, "FK"), (self.radio_ik, "IK"), 
                          (self.radio_moveit, "MOVEIT"), (self.radio_gesture, "GESTURE"),
                          (self.radio_voice, "VOICE"), (self.radio_vr, "VR")]:
            r_btn.clicked.connect(lambda _, t=tag: self.trigger_mode_haptic(t))
            mode_layout.addWidget(r_btn)
            
        mode_group.setLayout(mode_layout)
        main_layout.addWidget(mode_group)

        # TAB WIDGET (Dynamic content specific to modes)
        self.tabs = QTabWidget()
        
        # --- TAB 1: FK Clean Spacing ---
        self.tab_joints = QWidget()
        tab_joints_layout = QVBoxLayout()
        tab_joints_layout.setSpacing(15)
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
            lbl.setFont(QFont("Arial", 11, QFont.Bold))
            
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(0)
            slider.setMaximum(1000)
            target_val = int(((def_v - min_v) / (max_v - min_v)) * 1000)
            slider.setValue(target_val)
            
            val_lbl = QLabel(f"{def_v:.2f}")
            val_lbl.setMinimumWidth(50)
            val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            
            slider.valueChanged.connect(lambda val, l=val_lbl, mi=min_v, ma=max_v: l.setText(f"{(mi + (val/1000.0)*(ma-mi)):.2f}"))
            
            row.addWidget(lbl)
            row.addWidget(slider)
            row.addWidget(val_lbl)
            tab_joints_layout.addLayout(row)
            self.joint_sliders.append((slider, min_v, max_v))
        self.tab_joints.setLayout(tab_joints_layout)
        
        # --- TAB 2: IK Cartesian + Plan Configs ---
        self.tab_ik = QWidget()
        tab_ik_layout = QVBoxLayout()
        tab_ik_layout.setSpacing(15)
        
        ik_solver_layout = QHBoxLayout()
        ik_solver_lbl = QLabel("Active IK Protocol:")
        self.ik_combo = QComboBox()
        self.ik_combo.addItems(["analytical", "kdl", "trac_ik"])
        self.ik_combo.currentTextChanged.connect(self.ros_node.publish_ik_mode)
        ik_solver_layout.addWidget(ik_solver_lbl)
        ik_solver_layout.addWidget(self.ik_combo)
        tab_ik_layout.addLayout(ik_solver_layout)

        options_layout = QHBoxLayout()
        self.cb_orient = QCheckBox("Enable Priority Orientation (TRAC-IK)")
        self.cb_cart = QCheckBox("Cartesian MoveIt Matrix")
        options_layout.addWidget(self.cb_orient)
        options_layout.addWidget(self.cb_cart)
        tab_ik_layout.addLayout(options_layout)

        self.cart_sliders = []
        self.cart_config = [
            ("X Position", 0.0, 0.4, 0.2),
            ("Y Position", -0.4, 0.4, 0.0),
            ("Z Position", 0.0, 0.4, 0.2)
        ]
        for name, min_v, max_v, def_v in self.cart_config:
            row = QHBoxLayout()
            lbl = QLabel(name)
            lbl.setMinimumWidth(80)
            lbl.setFont(QFont("Arial", 11, QFont.Bold))
            slider = QSlider(Qt.Horizontal)
            slider.setMinimum(0)
            slider.setMaximum(1000)
            target_val = int(((def_v - min_v) / (max_v - min_v)) * 1000)
            slider.setValue(target_val)
            val_lbl = QLabel(f"{def_v:.2f}")
            val_lbl.setMinimumWidth(50)
            val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            slider.valueChanged.connect(lambda val, l=val_lbl, mi=min_v, ma=max_v: l.setText(f"{(mi + (val/1000.0)*(ma-mi)):.2f}"))
            
            row.addWidget(lbl)
            row.addWidget(slider)
            row.addWidget(val_lbl)
            tab_ik_layout.addLayout(row)
            self.cart_sliders.append((slider, min_v, max_v))
        self.tab_ik.setLayout(tab_ik_layout)

        # --- TAB 3: Multimodal Feedback ---
        self.tab_multimodal = QWidget()
        m_layout = QVBoxLayout()
        
        g1 = QGroupBox("Voice Inference Pipeline")
        v_l = QVBoxLayout()
        self.voice_state = QLabel("Mic: STANDBY | Command Limit: Active")
        self.voice_conf = QLabel("Inference Confidence: N/A")
        v_l.addWidget(self.voice_state)
        v_l.addWidget(self.voice_conf)
        g1.setLayout(v_l)
        
        g2 = QGroupBox("Gesture Macro Predictor")
        gl = QVBoxLayout()
        self.macro_lbl = QLabel("Action Bias: None")
        self.preset_lbl = QLabel("Preset Overrides: OFF")
        gl.addWidget(self.macro_lbl)
        gl.addWidget(self.preset_lbl)
        g2.setLayout(gl)

        m_layout.addWidget(g1)
        m_layout.addWidget(g2)
        self.tab_multimodal.setLayout(m_layout)
        
        self.tabs.addTab(self.tab_joints, "FK Parameters")
        self.tabs.addTab(self.tab_ik, "IK & Planners")
        self.tabs.addTab(self.tab_multimodal, "AI & Multimodal")
        main_layout.addWidget(self.tabs)

        # Premium Status Bar
        status_group = QGroupBox("System Core Status")
        status_layout = QVBoxLayout()
        
        self.viz_mode_lbl = QLabel("HAPTIC STANDBY")
        self.viz_mode_lbl.setStyleSheet("color: #94a3b8; font-weight: bold; font-size: 16px;")
        
        self.fb_lbl = QLabel("Encoders Offline...")
        self.fb_lbl.setFont(QFont("Consolas", 11))
        self.fb_lbl.setStyleSheet("color: #10b981;") # bright green data
        
        status_layout.addWidget(self.viz_mode_lbl)
        
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        line.setFrameShadow(QFrame.Sunken)
        line.setStyleSheet("background-color: #334155;")
        status_layout.addWidget(line)
        
        status_layout.addWidget(self.fb_lbl)
        
        status_group.setLayout(status_layout)
        main_layout.addWidget(status_group)
        
        self.setLayout(main_layout)

    def trigger_mode_haptic(self, target_mode):
        self.ros_node.publish_mode(target_mode)
        # Visual Haptic Feedback Simulation
        self.viz_mode_lbl.setText(f">> [SYS ENGAGED] {target_mode} ACTIVE <<")
        self.viz_mode_lbl.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 16px; background-color: #1e293b;")
        
        # Audio Haptic (Generate Synth Beep)
        try:
            # Simple 440hz Tone simulation via array
            import numpy as np
            sample_rate = 44100
            duration = 0.1
            t = np.linspace(0, duration, int(sample_rate * duration), False)
            tone = np.sin(440 * t * 2 * np.pi)
            audio = np.zeros((len(tone), 2), dtype=np.int16)
            audio[:, 0] = tone * 4096
            audio[:, 1] = tone * 4096
            sound = pygame.sndarray.make_sound(audio)
            sound.play()
        except Exception:
            pass
            
        # Graphical Tab Locks
        if target_mode == "FK":
            self.tabs.setCurrentIndex(0)
            self.tab_joints.setEnabled(True)
            self.tab_ik.setEnabled(False)
        elif target_mode in ["IK", "MOVEIT"]:
            self.tabs.setCurrentIndex(1)
            self.tab_joints.setEnabled(False)
            self.tab_ik.setEnabled(True)
        else:
            self.tabs.setCurrentIndex(2)
            self.tab_joints.setEnabled(False)
            self.tab_ik.setEnabled(False)

    def ros_loop(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.01)
        self.ros_node.publish_toggles(self.cb_orient.isChecked(), self.cb_cart.isChecked())
        
        grip_slider, g_min, g_max = self.joint_sliders[4]
        g_val = g_min + (grip_slider.value()/1000.0)*(g_max - g_min)

        if self.radio_fk.isChecked():
            j_cmds = []
            for s, mi, ma in self.joint_sliders:
                val = mi + (s.value()/1000.0)*(ma - mi)
                j_cmds.append(val)
            self.ros_node.publish_joints(j_cmds)
            
        elif self.radio_ik.isChecked() or self.radio_moveit.isChecked():
            x_s, x_min, x_max = self.cart_sliders[0]
            y_s, y_min, y_max = self.cart_sliders[1]
            z_s, z_min, z_max = self.cart_sliders[2]
            x = x_min + (x_s.value()/1000.0)*(x_max - x_min)
            y = y_min + (y_s.value()/1000.0)*(y_max - y_min)
            z = z_min + (z_s.value()/1000.0)*(z_max - z_min)
            self.ros_node.publish_ee(x, y, z, g_val)
        
        # Real-time state update
        j = self.ros_node.current_joints
        state_str = f"B: {j['joint_base']:>5.2f} | Sh: {j['joint_shoulder']:>5.2f} | El: {j['joint_elbow']:>5.2f} | Wr: {j['joint_wrist']:>5.2f} | Gr: {j['joint_gripper_right']:>5.2f}"
        self.fb_lbl.setText(state_str)

def main(args=None):
    rclpy.init(args=args)
    ros_node = ROS2GuiNode()
    
    app = QApplication(sys.argv)
    app.setStyle('Fusion') # Clean cross-platform styling base
    ex = ArmGuiApp(ros_node)
    ex.show()
    
    sys.exit_code = app.exec_()
    
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(sys.exit_code)

if __name__ == '__main__':
    main()
