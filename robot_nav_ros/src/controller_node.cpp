// Path + estimated pose + laser in, speed command out: pure pursuit, then obstacle avoidance.
#include <memory>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/obstacle_avoidance.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav_ros/conversions.hpp"
#include "std_msgs/msg/bool.hpp"

class ControllerNode : public rclcpp::Node {
 public:
  ControllerNode() : Node("controller") {
    robot_nav::FollowerConfig follower;
    follower.lookahead = declare_parameter<double>("lookahead", follower.lookahead);
    follower.max_linear = declare_parameter<double>("max_linear", follower.max_linear);
    follower.max_angular = declare_parameter<double>("max_angular", follower.max_angular);
    follower_ = std::make_unique<robot_nav::PathFollower>(follower);

    robot_nav::AvoidanceConfig avoidance;
    avoidance.safe_radius = declare_parameter<double>("safe_radius", avoidance.safe_radius);
    avoidance.look_ahead_time = declare_parameter<double>("look_ahead_time", avoidance.look_ahead_time);
    avoidance.max_angular = follower.max_angular;
    avoidance_ = std::make_unique<robot_nav::ObstacleAvoidance>(avoidance);

    const auto latched = rclcpp::QoS(1).transient_local();
    command_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan& msg) {
          obstacles_ = robot_nav::hit_points(robot_nav_ros::from_msg(msg));
          has_scan_ = true;
        });
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "path", latched, [this](const nav_msgs::msg::Path& msg) {
          path_ = robot_nav_ros::from_msg(msg);
          has_path_ = true;
        });
    reached_sub_ = create_subscription<std_msgs::msg::Bool>(
        "goal_reached", latched, [this](const std_msgs::msg::Bool& msg) {
          if (msg.data) has_path_ = false;
        });
    // A new pose arrives for every scan, so this runs at the scan rate (10 Hz).
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "estimated_pose", 10, [this](const geometry_msgs::msg::PoseStamped& msg) {
          publish(choose_command(robot_nav_ros::from_msg(msg.pose)));
        });
  }

 private:
  robot_nav::Velocity choose_command(const robot_nav::Pose& pose) const {
    if (!has_scan_ || !has_path_) return {};  // nothing to do, or blind: stand still
    if (path_.empty()) return {0.0, 0.5};     // no route: turn slowly and look around
    return avoidance_->make_safe(follower_->follow(pose, path_), obstacles_);
  }

  void publish(const robot_nav::Velocity& command) {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.linear;
    msg.angular.z = command.angular;
    command_pub_->publish(msg);
  }

  std::unique_ptr<robot_nav::PathFollower> follower_;
  std::unique_ptr<robot_nav::ObstacleAvoidance> avoidance_;
  std::vector<robot_nav::Point> path_;
  std::vector<robot_nav::Point> obstacles_;
  bool has_path_ = false;
  bool has_scan_ = false;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reached_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
