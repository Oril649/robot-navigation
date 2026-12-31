// Map + estimated pose + goal in, path out. Also decides when the goal is reached.
#include <chrono>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/planner.hpp"
#include "robot_nav_ros/conversions.hpp"
#include "std_msgs/msg/bool.hpp"

class PlannerNode : public rclcpp::Node {
 public:
  PlannerNode() : Node("planner") {
    robot_nav::PlannerConfig config;
    config.min_clearance = declare_parameter<double>("min_clearance", config.min_clearance);
    config.comfort_clearance = declare_parameter<double>("comfort_clearance", config.comfort_clearance);
    config.comfort_weight = declare_parameter<double>("comfort_weight", config.comfort_weight);
    config.unknown_weight = declare_parameter<double>("unknown_weight", config.unknown_weight);
    planner_ = std::make_unique<robot_nav::Planner>(config);
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.15);

    const auto latched = rclcpp::QoS(1).transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("path", latched);
    reached_pub_ = create_publisher<std_msgs::msg::Bool>("goal_reached", latched);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { map_ = msg; });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "estimated_pose", 10, [this](const geometry_msgs::msg::PoseStamped& msg) {
          pose_ = robot_nav_ros::from_msg(msg.pose);
          check_goal();
        });
    // Not latched, so that goals clicked in RViz ("2D Goal Pose") are accepted too.
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped& msg) {
          goal_ = robot_nav::position(robot_nav_ros::from_msg(msg.pose));
          publish_reached(false);
          RCLCPP_INFO(get_logger(), "New goal: (%.2f, %.2f)", goal_->x, goal_->y);
          plan();
        });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { plan(); });
  }

 private:
  void check_goal() {
    if (!goal_ || robot_nav::distance(robot_nav::position(*pose_), *goal_) > goal_tolerance_) return;
    publish_reached(true);
    RCLCPP_INFO(get_logger(), "Goal reached (according to the estimated position)");
    goal_.reset();
  }

  void plan() {
    if (!goal_ || !pose_ || !map_) return;
    nav_msgs::msg::Path msg = robot_nav_ros::to_msg(
        planner_->plan(robot_nav_ros::from_msg(*map_), robot_nav::position(*pose_), *goal_));
    if (msg.poses.empty()) RCLCPP_WARN(get_logger(), "No route to the goal in the current map");
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    for (auto& stamped : msg.poses) stamped.header = msg.header;
    path_pub_->publish(msg);
  }

  void publish_reached(bool reached) {
    std_msgs::msg::Bool msg;
    msg.data = reached;
    reached_pub_->publish(msg);
  }

  std::unique_ptr<robot_nav::Planner> planner_;
  double goal_tolerance_ = 0.0;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  std::optional<robot_nav::Pose> pose_;
  std::optional<robot_nav::Point> goal_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reached_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
