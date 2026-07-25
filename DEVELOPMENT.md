# Developer Handbook & Setup Guide

Welcome to the developer guide for the **CV Gesture-Controlled Robotic Arm** workspace. This guide provides step-by-step instructions for setting up your environment, building packages with `colcon`, debugging ROS 2 topics, and adhering to development standards.

---

## 🛠️ Environment Prerequisites

### Core System Requirements
- **Operating System**: Ubuntu 22.04 LTS (Jammy Jellyfish) or compatible Linux distribution.
- **ROS 2 Distribution**: ROS 2 Humble Hawksbill (or Iron Irwini / Rolling Ridley).
- **Python**: Python 3.10 or higher.
- **C++ Compiler**: GCC 11+ or Clang 14+ supporting C++17.

### Installing ROS 2 & System Dependencies

```bash
# 1. Update apt repositories
sudo apt update && sudo apt upgrade -y

# 2. Install ROS 2 Humble Desktop (if not already installed)
sudo apt install -y ros-humble-desktop

# 3. Install ros2_control & Gazebo ROS interfaces
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  python3-colcon-common-extensions

# 4. Install Computer Vision Python libraries
pip3 install opencv-python mediapipe numpy
```

---

## 🏗️ Workspace Setup & Build Instructions

The project uses standard ROS 2 `colcon` workspace organization under `workspace/src/`.

### 1. Cloning & Directory Sourcing
```bash
# Sourcing ROS 2 base installation
source /opt/ros/humble/setup.bash

# Navigate to workspace
cd workspace/
```

### 2. Building Packages with Colcon
Build the entire workspace or specific packages:

```bash
# Build all packages with symlink install (recommended for active development)
colcon build --symlink-install

# Alternatively, build a single package (e.g. gesture_control)
colcon build --packages-select gesture_control --symlink-install
```

### 3. Sourcing Workspace Overlay
After every build, source the generated overlay:

```bash
source install/setup.bash
```

> [!TIP]
> Add `source /opt/ros/humble/setup.bash` and `source ~/Projects/cv-gesture-controlled-robotic-arm/workspace/install/setup.bash` to your `~/.bashrc` file for convenience.

---

## ⚡ Running & Testing

### Launching Full System
```bash
# Automated Gesture Control Mode (OpenCV + Gazebo)
ros2 launch bringup bringup.launch.py

# Manual Slider GUI Mode
ros2 launch bringup bringup.launch.py use_gui:=true
```

### Running Individual Nodes
If you wish to run nodes manually in separate terminals:

```bash
# Terminal 1: Launch Gazebo Simulation
ros2 launch simulation gazebo.launch.py

# Terminal 2: Run C++ Robot Trajectory Controller
ros2 run robot_control robot_control_node

# Terminal 3: Run Python Gesture Control Node
ros2 run gesture_control gesture_control_node
```

---

## 🔍 Debugging & Introspection Tools

### 1. Topic Echo & Frequency Inspection
Verify real-time joint publisher outputs:

```bash
# Echo vision node output target joint angles
ros2 topic echo /target_joint_angles

# Check publication frequency (should be ~20 Hz)
ros2 topic hz /target_joint_angles

# Echo ros2_control trajectory execution command
ros2 topic echo /arm_controller/joint_trajectory
```

### 2. Node Graph Visualization (`rqt_graph`)
Visualize active ROS 2 nodes, topics, and subscriber/publisher links:

```bash
rqt_graph
```

### 3. Gazebo Controller Verification
Inspect `ros2_control` hardware interface state:

```bash
ros2 control list_controllers
```
*Expected output:*
```
arm_controller[joint_trajectory_controller/JointTrajectoryController] active
joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
```

### 4. Direct IK Pose Testing
Publish a mock target pose to test the 2-Link analytical inverse kinematics solver:

```bash
ros2 topic pub --once /ik_target_pose geometry_msgs/msg/Pose "{position: {x: 0.15, y: 0.0, z: 0.20}}"
```

---

## 🎨 Code Style & Quality Standards

### Python (`gesture_control` package)
- Adhere strictly to **PEP 8** guidelines.
- Use explicit type annotations where appropriate.
- Format code using `black` and lint with `flake8`:
  ```bash
  black workspace/src/gesture_control/
  flake8 workspace/src/gesture_control/
  ```

### C++ (`robot_control` package)
- Adhere to the **Google C++ Style Guide** (C++17 standard).
- Use `std::shared_ptr`, smart pointers, and RAII principles.
- Format code using `clang-format`:
  ```bash
  clang-format -i workspace/src/robot_control/src/*.cpp
  ```

---

## 🧪 Automated Testing

Execute automated unit tests and linter tests across all ROS 2 workspace packages:

```bash
cd workspace/
colcon test
colcon test-result --all
```
