#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <cmath>
#include <vector>

using std::placeholders::_1;

class RobotControlNode : public rclcpp::Node
{
public:
    RobotControlNode() : Node("robot_control_node")
    {
        // Publisher to ros2_control JointTrajectoryController
        traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
        
        // Subscriber from python gesture node (direct joint mapping)
        joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/target_joint_angles", 10, std::bind(&RobotControlNode::jointTargetCallback, this, _1));

        // Subscriber for basic IK target
        pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/ik_target_pose", 10, std::bind(&RobotControlNode::poseTargetCallback, this, _1));

        // State subscriber
        state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10, std::bind(&RobotControlNode::stateCallback, this, _1));

        joint_names_ = {"joint_base", "joint_shoulder", "joint_elbow", "joint_wrist", "joint_gripper_right"};
        current_positions_.resize(5, 0.0);
    }

private:
    void stateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        for (size_t i = 0; i < msg->name.size(); ++i) {
            for (size_t j = 0; j < joint_names_.size(); ++j) {
                if (msg->name[i] == joint_names_[j]) {
                    current_positions_[j] = msg->position[i];
                }
            }
        }
    }

    void jointTargetCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        publishSmoothTrajectory(msg->position);
    }

    void poseTargetCallback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        // Basic approximate IK (Position focused)
        double R = std::sqrt(msg->position.x * msg->position.x + msg->position.y * msg->position.y);
        double Z = msg->position.z;
        
        double base_yaw = std::atan2(msg->position.y, msg->position.x);

        // Simple 2-link planar IK approximation for shoulder and elbow
        // Assuming link1=0.14, link2=0.12, ignoring wrist for simple positional IK
        double L1 = 0.14;
        double L2 = 0.12;
        
        // Adjust Z by base height
        double z_adj = Z - 0.14; 
        double d = std::sqrt(R*R + z_adj*z_adj);

        if (d > (L1 + L2)) d = L1 + L2 - 0.001; // Reachable limit

        double alpha = std::acos((L1*L1 + d*d - L2*L2) / (2 * L1 * d));
        double beta = std::atan2(z_adj, R);
        double shoulder = (M_PI/2) - (alpha + beta); // Respect to Z-up
        
        double gamma = std::acos((L1*L1 + L2*L2 - d*d) / (2 * L1 * L2));
        double elbow = M_PI - gamma;

        // Keep wrist straight for basic
        double wrist = 0.0;
        
        std::vector<double> target = {base_yaw, shoulder, elbow, wrist, current_positions_[4]};
        publishSmoothTrajectory(target);
    }

    void publishSmoothTrajectory(const std::vector<double>& target_positions)
    {
        auto traj_msg = trajectory_msgs::msg::JointTrajectory();
        traj_msg.joint_names = joint_names_;

        auto point = trajectory_msgs::msg::JointTrajectoryPoint();
        point.positions = target_positions;
        
        // Smooth control by setting a standard time from start (0.5 seconds for smoothness)
        point.time_from_start.sec = 0;
        point.time_from_start.nanosec = 200000000; // 0.2s

        traj_msg.points.push_back(point);
        traj_pub_->publish(traj_msg);
    }

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
    
    std::vector<std::string> joint_names_;
    std::vector<double> current_positions_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotControlNode>());
    rclcpp::shutdown();
    return 0;
}
