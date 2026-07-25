# Project Timeline & Development Roadmap

This document outlines the historical milestone progression and future development roadmap for the **CV Gesture-Controlled Robotic Arm** project.

---

## 🗓️ Development Phases & Milestone History

```mermaid
gantt
    title Development Timeline & Roadmap
    dateFormat  YYYY-MM-DD
    section Phase 1: Kinematics & URDF
    URDF Modeling & Mechanical Design      :done,    p1, 2025-11-01, 2025-11-15
    Xacro Linkage Parameterization         :done,    p2, 2025-11-16, 2025-11-30
    section Phase 2: Simulation & Controllers
    Gazebo World & Ignition Integration    :done,    p3, 2025-12-01, 2025-12-15
    ros2_control JointTrajectory Plugin   :done,    p4, 2025-12-16, 2025-12-31
    section Phase 3: Vision Engine
    OpenCV Frame Ingestion & Mirroring     :done,    p5, 2026-01-01, 2026-01-15
    MediaPipe Hands Feature Extraction     :done,    p6, 2026-01-16, 2026-01-31
    EMA Joint Filtering Implementation     :done,    p7, 2026-02-01, 2026-02-15
    section Phase 4: C++ Control & IK
    Trajectory Execution Node              :done,    p8, 2026-02-16, 2026-02-28
    2-Link Planar Analytical IK Solver     :done,    p9, 2026-03-01, 2026-03-20
    section Phase 5: GUI & Launch System
    Tkinter Manual Joint Control GUI       :done,    p10, 2026-03-21, 2026-04-10
    ROS 2 Unified Launchfile (bringup)    :done,    p11, 2026-04-11, 2026-05-01
    section Future Roadmap
    v1.1 RealSense 3D Depth Integration   :active,  r1, 2026-08-01, 2026-09-30
    v1.2 Custom ML Gesture Classification  :         r2, 2026-10-01, 2026-11-30
    v1.3 Hardware Micro-ROS ESP32 Driver   :         r3, 2026-12-01, 2027-01-31
```

---

## 📌 Historical Milestones Completed

### Phase 1: Mechanical Modeling & Kinematic Frame Definition (`v0.1.0`)
- Designed 5-DOF robotic manipulator structure (Base, Shoulder, Elbow, Wrist, Gripper).
- Formulated URDF / Xacro kinematics tree (`robot_description/urdf/robot_arm.xacro`).
- Documented link lengths ($L_1 = 0.14\text{ m}, L_2 = 0.12\text{ m}$) and physical limits.

### Phase 2: Gazebo & Control Integration (`v0.2.0`)
- Built Gazebo simulation environment (`simulation/launch/gazebo.launch.py`).
- Configured `ros2_control` hardware abstraction layer and `JointTrajectoryController`.
- Verified joint limit safety constraints in simulation.

### Phase 3: MediaPipe Vision Tracking Engine (`v0.3.0`)
- Implemented real-time camera ingestion pipeline with OpenCV.
- Integrated MediaPipe Hands landmark extraction for 21 3D keypoints at 20 Hz.
- Formulated Exponential Moving Average ($\alpha = 0.2$) signal smoothing.

### Phase 4: C++ Trajectory & Analytical IK Engine (`v0.4.0`)
- Developed high-performance C++ `robot_control_node`.
- Formulated 2-Link analytical inverse kinematics solver for `/ik_target_pose`.
- Added joint position state feedback integration with `/joint_states`.

### Phase 5: Dual Control Modes & Unified Bringup (`v1.0.0`)
- Built Tkinter slider manual control GUI (`manual_control_gui.py`).
- Created launchfile (`bringup.launch.py`) supporting `use_gui:=true/false` parameterization.
- Completed system integration and repository documentation overhaul.

---

## 🚀 Future Roadmap & Feature Pipeline

### 🔮 Release v1.1 — 3D Depth Sensing Integration
- **Objective**: Replace 2D RGB camera normalization with Intel RealSense D435i / Oak-D 3D point cloud spatial tracking.
- **Key Deliverables**:
  - Direct Cartesian $X, Y, Z$ hand tracking in 3D camera coordinate frame.
  - Depth-based hand isolation from complex background environments.

### 🔮 Release v1.2 — Machine Learning Custom Gesture Recognition
- **Objective**: Extend tracking beyond single finger landmarks to support complex gesture state commands.
- **Key Deliverables**:
  - Open hand / Fist / Pinch / Wave gesture classification via lightweight MLP.
  - State machine mode switching (e.g., Hold Position, Free Track, Emergency Stop).

### 🔮 Release v1.3 — Micro-ROS Physical Hardware Bridge
- **Objective**: Direct hardware deployment to physical servo-driven arm via microcontrollers.
- **Key Deliverables**:
  - ESP32 / Arduino Micro-ROS node for PCA9685 16-channel PWM servo driver.
  - Current feedback and stall detection safety node.

### 🔮 Release v2.0 — Closed-Loop Haptic & Teleoperation Feedback
- **Objective**: Provide bilateral haptic feedback to the teleoperator.
- **Key Deliverables**:
  - Force sensing resistors (FSR) on gripper tips.
  - Haptic feedback transmission back to operator UI.
