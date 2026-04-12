#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String

from rclpy.action import ActionClient

try:
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import PositionConstraint, OrientationConstraint, Constraints, BoundingVolume
    from moveit_msgs.srv import GetCartesianPath
    from shape_msgs.msg import SolidPrimitive
    MOVEIT_AVAILABLE = True
except ImportError:
    MOVEIT_AVAILABLE = False

import numpy as np
import math
import scipy.optimize

class IKManager:
    def __init__(self, node_logger):
        self.logger = node_logger
        self.joint_limits = [
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57) # Gripper excluded from IK
        ]
        # Link lengths
        self.L_BASE = 0.14
        self.L1 = 0.14
        self.L2 = 0.12

    def forward_kinematics_5dof(self, joints):
        # Calculate Forward Kinematics End-Effector Position based on 4 positioning joints
        t_base, t_sh, t_el, t_wr = joints[0], joints[1], joints[2], joints[3]
        
        # Planar projection
        r = self.L1 * math.cos(t_sh) + self.L2 * math.cos(t_sh + t_el)
        z = self.L_BASE + self.L1 * math.sin(t_sh) + self.L2 * math.sin(t_sh + t_el)
        
        x = r * math.cos(t_base)
        y = r * math.sin(t_base)
        
        # Approximate wrist direction vector
        pitch = t_sh + t_el + t_wr
        return np.array([x, y, z, pitch])

    def solve(self, mode, pose_msg, current_joint_state, use_orientation=False):
        if mode == "analytical" or mode == "kdl":
            if mode == "kdl":
                self.logger.warn("KDL Native Solver unavailable. Bridging to Analytical.")
            return self.solve_analytical(pose_msg)
        elif mode == "trac_ik":
            return self.solve_trac_ik(pose_msg, current_joint_state, use_orientation)
        return current_joint_state

    def solve_analytical(self, pose_msg):
        x = pose_msg.position.x
        y = pose_msg.position.y
        z = pose_msg.position.z
        
        theta_base = math.atan2(y, x)
        r = math.sqrt(x**2 + y**2)
        z_adj = z - self.L_BASE

        D = (r**2 + z_adj**2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
        D = max(-1.0, min(1.0, D)) # Domain clamp

        theta_elbow = math.atan2(math.sqrt(1 - D**2), D)
        theta_shoulder = math.atan2(z_adj, r) - math.atan2(self.L2 * math.sin(theta_elbow), self.L1 + self.L2 * math.cos(theta_elbow))

        # Wrist planar constraint
        theta_wrist = -(theta_shoulder + theta_elbow)

        return np.array([theta_base, theta_shoulder, theta_elbow, theta_wrist, pose_msg.orientation.x])

    def solve_trac_ik(self, pose_msg, current_joint_state, use_orientation):
        # Trac-IK Optimization Emulation - min(Position Error + Lambda * Orientation Error)
        target_pos = np.array([pose_msg.position.x, pose_msg.position.y, pose_msg.position.z])
        # Approximate Target Pitch from Quat X scaling for wrist alignment
        target_pitch = pose_msg.orientation.y * math.pi
        
        def cost_function(joints):
            fk_state = self.forward_kinematics_5dof(joints)
            pos_error = np.linalg.norm(fk_state[0:3] - target_pos)
            
            error = pos_error
            if use_orientation:
                ori_error = abs(fk_state[3] - target_pitch)
                error += (0.5 * ori_error) # Lambda Weighted Constraint
            return error

        bounds = self.joint_limits
        init_guess = current_joint_state[:4]

        res = scipy.optimize.minimize(
            cost_function,
            init_guess,
            method='SLSQP',
            bounds=bounds,
            tol=1e-3,
            options={'maxiter': 50}
        )

        if res.success:
            return np.array([res.x[0], res.x[1], res.x[2], res.x[3], pose_msg.orientation.x])
        else:
            self.logger.warn("TRAC-IK Optimization failed! Reverting closely found point.")
            return np.array([res.x[0], res.x[1], res.x[2], res.x[3], pose_msg.orientation.x])


class ControlManagerNode(Node):
    def __init__(self):
        super().__init__('control_manager_node')

        self.joint_names = [
            "joint_base", "joint_shoulder", "joint_elbow", 
            "joint_wrist", "joint_gripper_right"
        ]
        
        self.current_state = np.zeros(5)
        self.target_state = np.zeros(5)
        self.filtered_state = np.zeros(5)
        self.previous_velocity = np.zeros(5)
        
        # Buffer For Latency-Aware Control
        self.latency_buffer = []  # List of previous command states
        self.buffer_size = 2      # Holds roughly 100ms at 20Hz base operations
        
        self.last_published_target = np.zeros(5)
        self.goal_tolerance = 0.02
        
        self.control_mode = "GUI"
        self.ik_mode = "analytical"
        self.use_orientation = False
        self.use_cartesian = False

        self.ik_manager = IKManager(self.get_logger())

        if MOVEIT_AVAILABLE:
            self.move_group_client = ActionClient(self, MoveGroup, 'move_action')
            self.cartesian_client = self.create_client(GetCartesianPath, 'compute_cartesian_path')

        # Subscribers
        self.sub_mode = self.create_subscription(String, '/control_mode', self.mode_cb, 10)
        self.sub_ik_mode = self.create_subscription(String, '/ik_mode', self.ik_mode_cb, 10)
        self.sub_plan_cfg = self.create_subscription(String, '/plan_toggles', self.plan_cfg_cb, 10)
        
        self.sub_state = self.create_subscription(JointState, '/joint_states', self.state_cb, 10)
        self.sub_gui_joints = self.create_subscription(JointState, '/gui/joint_commands', self.gui_joints_cb, 10)
        self.sub_gui_ee = self.create_subscription(Pose, '/gui/ee_commands', self.gui_ee_cb, 10)
        self.sub_gesture_joints = self.create_subscription(JointState, '/gesture/joint_commands', self.gesture_joints_cb, 10)

        # Publisher
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

        self.dt = 0.05 # 20Hz internal calculation, publishing max 10Hz effectively
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.alpha_filter = 0.15 # EMA
        
        self.joint_limits = [
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57),
            (0.0, 0.5)
        ]
        self.max_velocity = np.array([1.5, 1.5, 1.5, 1.5, 1.0])
        self.max_acceleration = np.array([1.0, 1.0, 1.0, 1.0, 1.0])

        self.get_logger().info("Modular Industrial Control Manager Online.")

    def mode_cb(self, msg):
        if msg.data in ["FK", "IK", "MOVEIT", "GESTURE"]:
            if self.control_mode != msg.data:
                self.get_logger().info(f"--- ACTIVE ISO MODE: {msg.data} ---")
                self.control_mode = msg.data
                self.target_state = np.copy(self.current_state)
                self.filtered_state = np.copy(self.current_state)
                self.previous_velocity = np.zeros(5)
                self.latency_buffer.clear()

    def ik_mode_cb(self, msg):
        if msg.data in ["analytical", "kdl", "trac_ik"]:
            self.ik_mode = msg.data
            self.get_logger().info(f"IK Wrapper Switch: {self.ik_mode}")

    def plan_cfg_cb(self, msg):
        try:
            parts = msg.data.split(',')
            self.use_orientation = (int(parts[0]) == 1)
            self.use_cartesian = (int(parts[1]) == 1)
        except:
            pass

    def state_cb(self, msg):
        for i, name in enumerate(msg.name):
            try:
                idx = self.joint_names.index(name)
                self.current_state[idx] = msg.position[i]
            except ValueError:
                pass

    def gui_joints_cb(self, msg):
        if self.control_mode != "FK":
            return
        for i, name in enumerate(msg.name):
            try:
                idx = self.joint_names.index(name)
                self.target_state[idx] = msg.position[i]
            except ValueError:
                pass

    def gui_ee_cb(self, msg):
        if self.control_mode == "MOVEIT":
            if self.use_cartesian:
                self.execute_cartesian_path(msg)
            else:
                self.execute_moveit_goal(msg)
            return

        if self.control_mode != "IK":
            return
            
        self.target_state = self.ik_manager.solve(self.ik_mode, msg, self.current_state, self.use_orientation)

    def execute_moveit_goal(self, pose_msg):
        if not MOVEIT_AVAILABLE:
            return
        
        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = 'arm'
        goal_msg.request.num_planning_attempts = 1
        goal_msg.request.allowed_planning_time = 1.0
        
        constraint = Constraints()
        pos = PositionConstraint()
        pos.header.frame_id = "base_link"
        pos.link_name = "gripper_link"
        
        bv = BoundingVolume()
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [0.015] 
        bv.primitives.append(prim)
        bv.primitive_poses.append(pose_msg)
        pos.constraint_region = bv
        pos.weight = 1.0
        constraint.position_constraints.append(pos)
        
        if self.use_orientation:
            ori = OrientationConstraint()
            ori.header.frame_id = "base_link"
            ori.link_name = "gripper_link"
            ori.orientation = pose_msg.orientation
            ori.absolute_x_axis_tolerance = 0.1
            ori.absolute_y_axis_tolerance = 0.1
            ori.absolute_z_axis_tolerance = 0.1
            ori.weight = 1.0
            constraint.orientation_constraints.append(ori)

        goal_msg.request.goal_constraints.append(constraint)
        
        if self.move_group_client.wait_for_server(timeout_sec=0.1):
            self.move_group_client.send_goal_async(goal_msg)

    def execute_cartesian_path(self, pose_msg):
        if not MOVEIT_AVAILABLE:
            return
        
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.group_name = 'arm'
        req.waypoints.append(pose_msg)
        req.max_step = 0.05
        req.jump_threshold = 1.5
        
        if self.cartesian_client.wait_for_service(timeout_sec=0.1):
            self.cartesian_client.call_async(req)

    def gesture_joints_cb(self, msg):
        if self.control_mode != "GESTURE":
            return
            
        # Optional: freeze handling natively from node 
        # But bounds typically mapped cleanly
        for i, name in enumerate(msg.name):
            try:
                idx = self.joint_names.index(name)
                self.target_state[idx] = msg.position[i]
            except ValueError:
                pass

    def restrict_joints(self, target):
        clamped = np.copy(target)
        for i in range(5):
            clamped[i] = max(self.joint_limits[i][0], min(self.joint_limits[i][1], clamped[i]))
        return clamped

    def control_loop(self):
        if self.control_mode == "MOVEIT":
            return

        # 1. EMA Filter
        self.filtered_state = (self.alpha_filter * self.target_state) + \
                              ((1.0 - self.alpha_filter) * self.filtered_state)

        # 2. Latency Fifo Buffer processing
        if len(self.latency_buffer) >= self.buffer_size:
            delayed_state = self.latency_buffer.pop(0)
        else:
            delayed_state = self.current_state

        self.latency_buffer.append(self.current_state.copy())

        # 3. Use delayed state for delta tracking
        desired_velocity = (self.filtered_state - delayed_state) / self.dt
        dv = desired_velocity - self.previous_velocity
        dv = np.clip(dv, -self.max_acceleration * self.dt, self.max_acceleration * self.dt)
        cmd_velocity = self.previous_velocity + dv

        cmd_velocity = np.clip(cmd_velocity, -self.max_velocity, self.max_velocity)

        final_positions = delayed_state + (cmd_velocity * self.dt)
        final_positions = self.restrict_joints(final_positions)

        self.previous_velocity = cmd_velocity

        err_published = np.max(np.abs(final_positions - self.last_published_target))
        err_current = np.max(np.abs(self.current_state - self.target_state))

        # Spring deadband bounds
        if err_published < self.goal_tolerance and err_current < self.goal_tolerance:
            return
            
        self.last_published_target = np.copy(final_positions)

        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        
        point_curr = JointTrajectoryPoint()
        point_curr.positions = self.current_state.tolist()
        point_curr.time_from_start.sec = 0
        point_curr.time_from_start.nanosec = 0
        
        point_target = JointTrajectoryPoint()
        point_target.positions = final_positions.tolist()
        point_target.time_from_start.sec = 0
        point_target.time_from_start.nanosec = 500000000 # 500ms bounds for tight mapping
        
        msg.points.append(point_curr)
        msg.points.append(point_target)
        
        self.pub_traj.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ControlManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
