# Changelog

All notable changes to the **CV Gesture-Controlled Robotic Arm** project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [Unreleased]

### Planned
- Intel RealSense D435i 3D depth sensor integration for Cartesian hand tracking.
- Lightweight MLP machine learning gesture state classifier.
- Micro-ROS ESP32 driver for PCA9685 physical servo motor control.

---

## [1.0.0] - 2026-07-25

### Added
- **Documentation Suite Overhaul**:
  - Comprehensive `README.md` with ROS 2 shields, hardware photo galleries, kinematic mapping tables, and ROS 2 topic contracts.
  - Architectural deep dive document (`docs/ARCHITECTURE.md`) covering MediaPipe tracking math, EMA low-pass filtering, and 2-Link analytical IK solver equations.
  - Development timeline and milestone roadmap (`docs/TIMELINE.md`).
  - Developer handbook (`DEVELOPMENT.md`), contributing guidelines (`CONTRIBUTING.md`), and security policy (`SECURITY.md`).
- Unified ROS 2 launchfile (`bringup/launch/bringup.launch.py`) with `use_gui` mode switching.
- Tkinter interactive manual joint slider control panel (`gesture_control/manual_control_gui.py`).

### Changed
- Refactored `gesture_control_node` to publish smoothed joint positions over `/target_joint_angles` at 20 Hz.
- Updated C++ `robot_control_node` to handle target positions and compute analytical IK for `/ik_target_pose`.

---

## [0.4.0] - 2026-03-20

### Added
- C++ trajectory controller node (`robot_control_node`) converting `/target_joint_angles` into `trajectory_msgs::msg::JointTrajectory` commands.
- Analytical 2-Link Planar Inverse Kinematics (IK) solver module for vertical plane position target control ($L_1 = 0.14\text{ m}, L_2 = 0.12\text{ m}$).
- Feedback integration from `/joint_states`.

---

## [0.3.0] - 2026-01-31

### Added
- OpenCV monocular webcam frame ingestion module.
- MediaPipe Hands 21 3D landmark extraction pipeline (`gesture_control_node`).
- First-order Exponential Moving Average (EMA) low-pass joint smoothing filter ($\alpha = 0.2$).

---

## [0.2.0] - 2025-12-31

### Added
- Gazebo simulation environment launch setup (`simulation/launch/gazebo.launch.py`).
- `ros2_control` hardware abstraction layer configuration (`JointTrajectoryController` and `JointStateBroadcaster`).

---

## [0.1.0] - 2025-11-30

### Added
- Initial 5-DOF robotic manipulator mechanical model URDF / Xacro definition (`robot_description/urdf/robot_arm.xacro`).
- Base ROS 2 workspace package setup (`bringup`, `gesture_control`, `robot_control`, `robot_description`, `simulation`).
- Initial MIT project license.
