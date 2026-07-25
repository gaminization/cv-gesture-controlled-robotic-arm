# System Architecture & Kinematics Specification

This document provides a comprehensive technical breakdown of the hardware modeling, computer vision hand tracking, mathematical kinematic solvers, signal filtering, and ROS 2 control interfaces for the **CV Gesture-Controlled Robotic Arm**.

---

## 1. High-Level Architecture Overview

The system operates as a distributed ROS 2 pipeline, separating vision sensing from low-level joint trajectory execution.

```mermaid
graph TB
    subgraph Vision Layer [Vision Layer - Python / OpenCV / MediaPipe]
        Cam[Monocular RGB Camera] --> CVProc[OpenCV Frame Ingestion & Mirroring]
        CVProc --> MP[MediaPipe Hands 21-Landmark Extractor]
        MP --> Map[Linear Feature Mapping to Joint Angles]
        Map --> EMA[Exponential Moving Average EMA Filter]
        EMA --> PubTarget[/target_joint_angles <br/> sensor_msgs/msg/JointState]
    end

    subgraph Control Layer [Control & Kinematics Layer - C++]
        PubTarget --> SubTarget[Joint Angle Subscriber]
        IKPose[/ik_target_pose <br/> geometry_msgs/msg/Pose] --> IKEngine[2-Link Analytical IK Solver]
        SubTarget --> TrajGen[Trajectory Generator 200ms Interpolation]
        IKEngine --> TrajGen
        TrajGen --> PubTraj[/arm_controller/joint_trajectory <br/> trajectory_msgs/msg/JointTrajectory]
    end

    subgraph Simulation Layer [Physics & Hardware Layer - Gazebo / ros2_control]
        PubTraj --> ROS2Control[ros2_control Controller Manager]
        ROS2Control --> Gazebo[Gazebo Ignition / Classic Physics Engine]
        Gazebo --> Feedback[/joint_states <br/> sensor_msgs/msg/JointState]
        Feedback --> SubTarget
    end
```

---

## 2. Vision Pipeline & Feature Extraction (`gesture_control_node`)

The vision pipeline is implemented in Python (`workspace/src/gesture_control/gesture_control/node.py`). It processes video frames at 20 Hz (`timer_period = 0.05s`).

### 2.1 MediaPipe Landmark Map
MediaPipe extracts 21 3D landmarks $(x, y, z)$ normalized to $[0.0, 1.0]$. The node monitors five key points:

```
 Landmark 0  : WRIST
 Landmark 4  : THUMB_TIP
 Landmark 8  : INDEX_FINGER_TIP
 Landmark 12 : MIDDLE_FINGER_TIP
 Landmark 16 : RING_FINGER_TIP
```

### 2.2 Feature Mapping Equations
Each joint angle $\theta_i$ is mapped linearly from input domain $[in_{\min}, in_{\max}]$ to joint limit domain $[out_{\min}, out_{\max}]$ using:

$$f(x, in_{\min}, in_{\max}, out_{\min}, out_{\max}) = \operatorname{clamp}\left(\frac{(x - in_{\min}) \cdot (out_{\max} - out_{\min})}{in_{\max} - in_{\min}} + out_{\min}, \, out_{\min}, \, out_{\max}\right)$$

#### Joint Mapping Rules:
1. **Base Yaw ($\theta_0$)**: Mapped from Wrist X coordinate:
   $$\theta_0 = f(\text{wrist.x}, \, 0.2, \, 0.8, \, -\pi/2, \, +\pi/2)$$
2. **Shoulder Pitch ($\theta_1$)**: Mapped from Index Finger Tip Y coordinate:
   $$\theta_1 = f(\text{index\_tip.y}, \, 0.1, \, 0.9, \, -\pi/2, \, +\pi/2)$$
3. **Elbow Pitch ($\theta_2$)**: Mapped from Middle Finger Tip Y coordinate:
   $$\theta_2 = f(\text{middle\_tip.y}, \, 0.1, \, 0.9, \, -\pi/2, \, +\pi/2)$$
4. **Wrist Pitch ($\theta_3$)**: Mapped from Ring Finger Tip Y coordinate:
   $$\theta_3 = f(\text{ring\_tip.y}, \, 0.1, \, 0.9, \, -\pi/2, \, +\pi/2)$$
5. **Gripper Pinch ($\theta_4$)**: Mapped from Euclidean distance between Thumb Tip and Index Tip:
   $$d_{\text{pinch}} = \sqrt{(\text{thumb.x} - \text{index.x})^2 + (\text{thumb.y} - \text{index.y})^2}$$
   $$\theta_4 = f(d_{\text{pinch}}, \, 0.05, \, 0.3, \, 0.0, \, 0.5)$$

### 2.3 Low-Pass Exponential Moving Average (EMA) Filter
Raw webcam detection exhibits frame-to-frame noise. To maintain smooth physical arm motion, joint targets are passed through a first-order recursive filter with smoothing coefficient $\alpha = 0.2$:

$$\theta_{i}[t] = \alpha \cdot \theta_{\text{raw}, i}[t] + (1 - \alpha) \cdot \theta_{i}[t-1]$$

---

## 3. Kinematic Engine & Control (`robot_control_node`)

The controller node (`workspace/src/robot_control/src/robot_control_node.cpp`) is written in standard C++17 for deterministic performance.

### 3.1 2-Link Analytical Inverse Kinematics (IK)
When a target Cartesian pose $(X, Y, Z)$ is published to `/ik_target_pose`, the node computes joint positions analytically.

```
       (X,Y,Z) End-Effector
          o
         / \
    L2  /   \  gamma
       /     \
      o       o
     /   alpha \
 L1 /           \
   / beta        \
  o───────────────o  (Base Link Z_base = 0.14m)
```

#### Structural Link Parameters:
- Base Link Height ($Z_{\text{base}}$): $0.14\text{ m}$
- Upper Arm Link Length ($L_1$): $0.14\text{ m}$
- Forearm Link Length ($L_2$): $0.12\text{ m}$

#### Derivation Steps:
1. **Base Yaw Angle ($\theta_0$)**:
   $$\theta_{\text{base}} = \operatorname{atan2}(Y, X)$$
2. **Planar Distance ($R$) & Height ($Z_{\text{adj}}$)**:
   $$R = \sqrt{X^2 + Y^2}, \quad Z_{\text{adj}} = Z - Z_{\text{base}}$$
   $$d = \sqrt{R^2 + Z_{\text{adj}}^2}$$
   *Reachable Workspace Limit Enforcer*: If $d > (L_1 + L_2)$, set $d = L_1 + L_2 - 0.001\text{ m}$.
3. **Shoulder Angle ($\theta_{\text{shoulder}}$)**:
   $$\alpha = \arccos\left(\frac{L_1^2 + d^2 - L_2^2}{2 \cdot L_1 \cdot d}\right), \quad \beta = \operatorname{atan2}(Z_{\text{adj}}, R)$$
   $$\theta_{\text{shoulder}} = \frac{\pi}{2} - (\alpha + \beta)$$
4. **Elbow Angle ($\theta_{\text{elbow}}$)**:
   $$\gamma = \arccos\left(\frac{L_1^2 + L_2^2 - d^2}{2 \cdot L_1 \cdot L_2}\right)$$
   $$\theta_{\text{elbow}} = \pi - \gamma$$

### 3.2 Smooth Trajectory Generation
To prevent velocity spikes, target configurations are converted to trajectory points with a $0.2\text{ s}$ execution window:

```cpp
auto point = trajectory_msgs::msg::JointTrajectoryPoint();
point.positions = target_positions;
point.time_from_start.sec = 0;
point.time_from_start.nanosec = 200000000; // 0.2 seconds
```

---

## 4. Robot Modeling & Gazebo Simulation Integration

### 4.1 URDF / Xacro Model Structure (`robot_description`)
The robot manipulator URDF (`workspace/src/robot_description/urdf/robot_arm.xacro`) defines the tree structure:

```
world
 └── base_link
      └── link_shoulder (Joint: joint_base [Revolute Z])
           └── link_elbow (Joint: joint_shoulder [Revolute Y])
                └── link_wrist (Joint: joint_elbow [Revolute Y])
                     └── link_gripper_base (Joint: joint_wrist [Revolute Y])
                          ├── link_gripper_left (Joint: joint_gripper_left [Prismatic X])
                          └── link_gripper_right (Joint: joint_gripper_right [Prismatic X])
```

### 4.2 Controller Configuration (`ros2_control`)
The arm is actuated using the `joint_trajectory_controller/JointTrajectoryController` plugin in `ros2_control`.

---

## 5. Topic Interface Contracts

| Topic | Message Type | Publisher Node | Subscriber Node | Update Rate |
|:---|:---|:---|:---|:---|
| `/target_joint_angles` | `sensor_msgs/msg/JointState` | `gesture_control_node` | `robot_control_node` | 20 Hz |
| `/ik_target_pose` | `geometry_msgs/msg/Pose` | External Planner / User | `robot_control_node` | On Demand |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `robot_control_node` | `gazebo_ros2_control` | 20 Hz |
| `/joint_states` | `sensor_msgs/msg/JointState` | `gazebo_ros2_control` | `robot_control_node` | 50 Hz |
