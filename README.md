# CV Gesture-Controlled Robotic Arm

<div align="center">

![ROS 2](https://img.shields.io/badge/ROS_2-Humble%2Firon-blue?style=for-the-badge&logo=ros&logoColor=white)
![MediaPipe](https://img.shields.io/badge/MediaPipe-Vision_Hands-00C7B7?style=for-the-badge&logo=google&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer_Vision-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![C++17](https://img.shields.io/badge/C++-17-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-FF6F00?style=for-the-badge&logo=gazebo&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green?style=for-the-badge)

**A 5-DOF ROS 2 robotic manipulator system driven in real-time by computer vision hand gestures & inverse kinematics.**

[Architecture](docs/ARCHITECTURE.md) • [Development](DEVELOPMENT.md) • [Timeline & Roadmap](docs/TIMELINE.md) • [Contributing](CONTRIBUTING.md) • [Changelog](CHANGELOG.md)

</div>

---

## 👁️ Executive Overview

The **CV Gesture-Controlled Robotic Arm** is a full-stack robotics framework built on **ROS 2**. It bridges monocular computer vision landmark detection with multi-joint trajectory execution. 

Using standard webcam feeds, **MediaPipe Hands** extracts 21 3D hand coordinates in real time. These coordinates are mapped directly to joint target angles or end-effector cartesian poses. A dedicated C++ controller node processes target positions, applies Exponential Moving Average ($\alpha = 0.2$) smoothing, calculates 2-Link planar Analytical Inverse Kinematics (IK), and dispatches hardware trajectory goals to `ros2_control` and Gazebo simulation controllers at **20 Hz**.

```
┌─────────────────┐      /target_joint_angles      ┌─────────────────────┐      /arm_controller/joint_trajectory      ┌─────────────────┐
│ Gesture Control │ ─────────────────────────────> │ Robot Control Node  │ ─────────────────────────────────────────> │ Gazebo / Hardware│
│ Node (Python)   │  (sensor_msgs/msg/JointState)  │      (C++)          │   (trajectory_msgs/msg/JointTrajectory)  │ (ros2_control)  │
└─────────────────┘                                └─────────────────────┘                                            └─────────────────┘
         ▲                                                    ▲
         │                                                    │
    Webcam Feed                                       /ik_target_pose
 (OpenCV + MediaPipe)                            (geometry_msgs/msg/Pose)
```

---

## 📸 Physical Hardware & Simulation Gallery

| Side Straight View | Front Gripper Detail | Top Down Perspective |
|:---:|:---:|:---:|
| ![Side Straight](docs/side_straight.jpeg) | ![Front Gripper](docs/front_gripper.jpeg) | ![Top Gripper](docs/top_gripper.jpeg) |
| *Full 5-DOF Extended Arm Assembly* | *Dual-claw end-effector linkage detail* | *Top-down joint rotation alignment* |

| Side Gripper Angle | Side Rotation View |
|:---:|:---:|
| ![Side Gripper](docs/side_gripper.jpeg) | ![Side Rotate](docs/side_rotate.jpeg) |
| *Close-up of servo-driven gripper mechanism* | *Base rotation joint & shoulder elevation* |

---

## ✨ Key Features

- **Real-Time Hand Landmark Tracking**: Extracts 21 3D landmark positions using MediaPipe Hands at 20 Hz without specialized depth cameras.
- **5-DOF Intuitive Teleoperation**: Direct spatial mapping between human hand movements and robot joints (Base Yaw, Shoulder Pitch, Elbow Pitch, Wrist Pitch, Gripper Pinch).
- **Smooth Trajectory Generation**: Exponential Moving Average (EMA) filtering combined with `ros2_control` smooth joint trajectory interpolation.
- **Analytical Inverse Kinematics (IK)**: Built-in 2-Link analytical IK solver for Cartesian target control over `/ik_target_pose`.
- **Dual Teleoperation Modes**:
  - **Vision Mode**: Autonomous camera-driven gesture tracking.
  - **Manual GUI Mode**: Interactive Tkinter control panel for joint-by-joint calibration and testing.
- **Modular ROS 2 Architecture**: Clean package breakdown into `bringup`, `gesture_control`, `robot_control`, `robot_description`, and `simulation`.

---

## ✋ Kinematic Gesture Mapping Specification

Hand gesture inputs are normalized and translated into Joint angles within physical joint safety limits:

| Robot Joint | Degree of Freedom | Hand Landmark Source | Input Domain | Output Angle Range |
|:---|:---|:---|:---|:---|
| **Joint 1** (`joint_base`) | Base Yaw Rotation | Wrist $X$ position | $[0.2, 0.8]$ normalized X | $[-1.57, +1.57]\text{ rad } (\pm 90^\circ)$ |
| **Joint 2** (`joint_shoulder`) | Shoulder Pitch | Index Finger Tip $Y$ | $[0.1, 0.9]$ normalized Y | $[-1.57, +1.57]\text{ rad } (\pm 90^\circ)$ |
| **Joint 3** (`joint_elbow`) | Elbow Pitch | Middle Finger Tip $Y$ | $[0.1, 0.9]$ normalized Y | $[-1.57, +1.57]\text{ rad } (\pm 90^\circ)$ |
| **Joint 4** (`joint_wrist`) | Wrist Pitch | Ring Finger Tip $Y$ | $[0.1, 0.9]$ normalized Y | $[-1.57, +1.57]\text{ rad } (\pm 90^\circ)$ |
| **Joint 5** (`joint_gripper_right`) | Gripper Pinch | Thumb Tip $\leftrightarrow$ Index Tip Euclidean Dist | $[0.05, 0.3]$ normalized distance | $[0.0, 0.5]\text{ rad } (\text{Closed} \rightarrow \text{Open})$ |

---

## 📐 Inverse Kinematics & Signal Smoothing

### Exponential Moving Average (EMA) Joint Filter
To eliminate frame jitter from raw webcam tracking, raw joint angles $\theta_{\text{raw}}$ are smoothed using an exponential filter with factor $\alpha = 0.2$:
$$\theta_{\text{smoothed}}[t] = \alpha \cdot \theta_{\text{raw}}[t] + (1 - \alpha) \cdot \theta_{\text{smoothed}}[t-1]$$

### 2-Link Planar Analytical IK Solver
For Cartesian end-effector positioning in the vertical plane ($R = \sqrt{X^2 + Y^2}$, $Z_{\text{adj}} = Z - L_{\text{base}}$), shoulder ($\theta_1$) and elbow ($\theta_2$) angles are calculated using the Law of Cosines ($L_1 = 0.14\text{ m}, L_2 = 0.12\text{ m}$):

$$\theta_{\text{base}} = \operatorname{atan2}(Y, X)$$
$$\alpha = \arccos\left(\frac{L_1^2 + d^2 - L_2^2}{2 L_1 d}\right), \quad \beta = \operatorname{atan2}(Z_{\text{adj}}, R)$$
$$\theta_{\text{shoulder}} = \frac{\pi}{2} - (\alpha + \beta)$$
$$\theta_{\text{elbow}} = \pi - \arccos\left(\frac{L_1^2 + L_2^2 - d^2}{2 L_1 L_2}\right)$$

For complete mathematical derivations, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

---

## 💻 Quick Start Guide

### 1. Prerequisites & Dependencies
Ensure **ROS 2 Humble** (or newer) is installed on Ubuntu 22.04 LTS alongside `ros2_control` and Gazebo:

```bash
# Install ROS 2 Control & Gazebo ROS packages
sudo apt update
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-joint-state-publisher-gui

# Install Python Computer Vision dependencies
pip install opencv-python mediapipe numpy
```

### 2. Workspace Compilation
Clone and build the ROS 2 workspace:

```bash
# Navigate to workspace directory
cd workspace/

# Build all workspace packages
colcon build --symlink-install

# Source workspace setup script
source install/setup.bash
```

### 3. Launching the System

#### Mode A: Automated CV Gesture Control Mode (Default)
Launches Gazebo simulation, the C++ trajectory controller, and the Python MediaPipe tracking node:

```bash
ros2 launch bringup bringup.launch.py
```

#### Mode B: Manual GUI Calibration Mode
Launches Gazebo simulation with the interactive slider control panel for testing joint limits:

```bash
ros2 launch bringup bringup.launch.py use_gui:=true
```

---

## 📡 ROS 2 Interfaces & Node Specifications

```mermaid
graph TD
    SubCam[Webcam Feed] --> NodeGesture[gesture_control_node]
    NodeGesture -- /target_joint_angles <br/> (sensor_msgs/JointState) --> NodeRobot[robot_control_node]
    NodeIK[IK Target Publisher] -- /ik_target_pose <br/> (geometry_msgs/Pose) --> NodeRobot
    NodeRobot -- /arm_controller/joint_trajectory <br/> (trajectory_msgs/JointTrajectory) --> Gazebo[Gazebo / ros2_control]
    Gazebo -- /joint_states <br/> (sensor_msgs/JointState) --> NodeRobot
```

| Node Name | Package | Executable | Primary Responsibilities | Published Topics | Subscribed Topics |
|:---|:---|:---|:---|:---|:---|
| `gesture_control_node` | `gesture_control` | Python | MediaPipe hand tracking, EMA smoothing, joint angle mapping | `/target_joint_angles` | Webcam OpenCV Feed |
| `manual_control_gui` | `gesture_control` | Python | Slider GUI for joint manual control | `/target_joint_angles` | N/A |
| `robot_control_node` | `robot_control` | C++ | Trajectory interpolation, analytical IK solver | `/arm_controller/joint_trajectory` | `/target_joint_angles`, `/ik_target_pose`, `/joint_states` |

---

## 📁 Repository Structure

```
cv-gesture-controlled-robotic-arm/
├── README.md                           # Flagship project documentation
├── DEVELOPMENT.md                      # Developer setup & build guidelines
├── CONTRIBUTING.md                     # Community contribution guidelines
├── CHANGELOG.md                        # Version history & releases
├── SECURITY.md                         # Security policy & reporting
├── docs/                               # Architectural & media documentation
│   ├── ARCHITECTURE.md                 # Detailed ROS 2 architecture & kinematics
│   ├── TIMELINE.md                     # Roadmap & project timeline
│   ├── front_gripper.jpeg              # Hardware photos
│   ├── side_gripper.jpeg
│   ├── side_rotate.jpeg
│   ├── side_straight.jpeg
│   └── top_gripper.jpeg
└── workspace/                          # ROS 2 Workspace root
    └── src/
        ├── bringup/                    # System launch launchfiles
        ├── gesture_control/            # OpenCV & MediaPipe tracking nodes
        ├── robot_control/              # C++ trajectory & IK solver node
        ├── robot_description/          # URDF / Xacro robot model
        └── simulation/                 # Gazebo world & physics launch
```

---

## 📄 License

This repository is licensed under the **MIT License**. See the [LICENSE](LICENSE) file for complete details.