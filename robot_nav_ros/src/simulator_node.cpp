// The "hardware": a simulated robot in a random room. It also judges the result, because only
// the simulator knows the true position.
#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/simulator.hpp"
#include "robot_nav_ros/conversions.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace std::chrono_literals;

class SimulatorNode : public rclcpp::Node {
 public:
  SimulatorNode() : Node("simulator"), tf_broadcaster_(*this) {
    const auto seed = static_cast<std::uint64_t>(declare_parameter<int>("seed", 12));
    max_seconds_ = declare_parameter<double>("max_seconds", 180.0);
    success_distance_ = declare_parameter<double>("success_distance", 0.30);
    exit_when_done_ = declare_parameter<bool>("exit_when_done", false);
    robot_nav::SimulatorConfig config;
    config.range_noise = declare_parameter<double>("range_noise", config.range_noise);
    config.wheel_bias = declare_parameter<double>("wheel_bias", config.wheel_bias);
    config.slips_per_second = declare_parameter<double>("slips_per_second", config.slips_per_second);
    simulator_ = std::make_unique<robot_nav::Simulator>(robot_nav::random_room(seed), seed, config);

    // "Latched": a node that joins later still gets the last message.
    const auto latched = rclcpp::QoS(1).transient_local();
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
    truth_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("ground_truth_pose", 10);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", latched);
    result_pub_ = create_publisher<std_msgs::msg::String>("result", latched);

    command_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](const geometry_msgs::msg::Twist& msg) {
          command_ = {msg.linear.x, msg.angular.z};
          last_command_time_ = seconds_;
        });
    reached_sub_ = create_subscription<std_msgs::msg::Bool>(
        "goal_reached", latched, [this](const std_msgs::msg::Bool& msg) {
          if (msg.data) robot_says_done();
        });
    timer_ = create_wall_timer(20ms, [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Room %lu is ready", static_cast<unsigned long>(seed));
  }

 private:
  static constexpr double kStep = 0.02;           // seconds of simulated time per tick
  static constexpr int kTicksPerScan = 5;         // 10 scans per simulated second
  static constexpr double kCommandTimeout = 0.5;  // stop if no command arrives for this long

  void tick() {
    if (finished_) return;
    if (tick_count_++ % kTicksPerScan == 0) publish_sensors();

    // Send the goal once, when the planner is there to hear it.
    if (!goal_sent_ && goal_pub_->get_subscription_count() > 0) {
      geometry_msgs::msg::PoseStamped goal;
      goal.header.stamp = now();
      goal.header.frame_id = "map";
      const robot_nav::Point p = simulator_->room().goal;
      goal.pose = robot_nav_ros::to_msg(robot_nav::Pose{p.x, p.y, 0.0});
      goal_pub_->publish(goal);
      goal_sent_ = true;
    }

    if (seconds_ - last_command_time_ > kCommandTimeout) command_ = {};
    simulator_->step(command_, kStep);
    seconds_ += kStep;
    if (simulator_->collided()) finish("collision");
    else if (seconds_ > max_seconds_) finish("timeout");
  }

  void publish_sensors() {
    const auto stamp = now();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose = robot_nav_ros::to_msg(simulator_->odometry());
    odom.twist.twist.linear.x = simulator_->velocity().linear;
    odom.twist.twist.angular.z = simulator_->velocity().angular;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = "base_link";
    tf.transform = robot_nav_ros::to_transform_msg(simulator_->odometry());
    tf_broadcaster_.sendTransform(tf);

    sensor_msgs::msg::LaserScan scan = robot_nav_ros::to_msg(simulator_->scan());
    scan.header.stamp = stamp;
    scan.header.frame_id = "base_link";
    scan_pub_->publish(scan);

    geometry_msgs::msg::PoseStamped truth;
    truth.header.stamp = stamp;
    truth.header.frame_id = "map";
    truth.pose = robot_nav_ros::to_msg(simulator_->true_pose());
    truth_pub_->publish(truth);
  }

  void robot_says_done() {
    if (!finished_) finish(goal_distance() <= success_distance_ ? "reached" : "wrong_place");
  }

  double goal_distance() const {
    return robot_nav::distance(robot_nav::position(simulator_->true_pose()),
                               simulator_->room().goal);
  }

  void finish(const std::string& outcome) {
    finished_ = true;
    std_msgs::msg::String msg;
    msg.data = outcome;
    result_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "RESULT: %s | %.1f s simulated | drove %.2f m | %.2f m from the goal",
                outcome.c_str(), seconds_, simulator_->distance_driven(), goal_distance());
    if (exit_when_done_) rclcpp::shutdown();
  }

  std::unique_ptr<robot_nav::Simulator> simulator_;
  robot_nav::Velocity command_;
  double seconds_ = 0.0;
  double last_command_time_ = 0.0;
  double max_seconds_ = 0.0;
  double success_distance_ = 0.0;
  int tick_count_ = 0;
  bool exit_when_done_ = false;
  bool goal_sent_ = false;
  bool finished_ = false;

  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr truth_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reached_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulatorNode>());
  rclcpp::shutdown();
  return 0;
}
