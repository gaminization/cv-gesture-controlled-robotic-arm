# Security Policy

The **CV Gesture-Controlled Robotic Arm** maintainers prioritize safety across both physical hardware teleoperation and digital data handling.

---

## 🛡️ Supported Versions

We provide security updates and safety patches for the following versions:

| Version | Supported | ROS 2 Target | Security Maintenance Status |
|:---|:---|:---|:---|
| 1.0.x | :white_check_mark: Yes | ROS 2 Humble / Iron | Active Maintenance |
| 0.4.x | :x: No | ROS 2 Humble | Deprecated |
| < 0.4.0 | :x: No | ROS 2 Foxy | End of Life |

---

## 📹 Camera Feed Privacy & Data Handling

The `gesture_control_node` accesses local video hardware (`/dev/video0`) via OpenCV:

1. **Local Processing Only**: Video frames captured from the webcam are processed entirely in-memory using MediaPipe. No raw images, video streams, or biometric templates are stored to disk or transmitted over network interfaces.
2. **Memory Sanitization**: Frame buffers are released immediately upon landmark inference completion (`cv2.imshow` frame destroyed on node shutdown).
3. **Network Isolation**: Only normalized geometric floats (wrist coordinates and joint angles in radians) are broadcast over ROS 2 topics (`/target_joint_angles`).

---

## 🦾 Physical Hardware Safety & Boundary Protection

To mitigate physical damage or unpredictable manipulator behavior during vision signal drops:

1. **Joint Angle Range Clamping**: All input spatial coordinates are passed through strict mathematical clamping (`map_range`) enforcing mechanical joint limits ($[-1.57, +1.57]\text{ rad}$).
2. **Signal Loss Fallback**: If hand landmarks are lost or obscured, the EMA filter holds the previous valid joint configuration, preventing sudden arm drops or collisions.
3. **Execution Smoothing**: Trajectory execution is bounded to a minimum time-from-start window of $0.2\text{ s}$ to prevent infinite jerk or motor stall.

---

## 🔒 ROS 2 Network Security (SROS2)

When deploying this system on shared local networks, we recommend enabling **SROS2 (Secure ROS 2)**:

- Enable DDS Security via SROS2 environment variables:
  ```bash
  export ROS_SECURITY_ENABLE=true
  export ROS_SECURITY_STRATEGY=Enforce
  ```
- Restrict ROS 2 Domain IDs to prevent unintended cross-talk between workspaces:
  ```bash
  export ROS_DOMAIN_ID=42
  ```

---

## 🚨 Reporting a Vulnerability

If you discover a security vulnerability or physical safety flaw in this repository:

1. **Do NOT open a public GitHub issue.**
2. Send a detailed report via email to the project maintainers.
3. Include:
   - Type of issue (e.g., buffer overflow, camera leak, physical overshoot).
   - Step-by-step instructions or proof-of-concept scripts to reproduce.
   - Recommended mitigations if available.
4. The maintainers will acknowledge receipt within **48 hours** and provide a patch timeline within **7 business days**.
