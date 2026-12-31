// Wheels + laser in, estimated pose + map out.
#include <chrono>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/slam.hpp"
#include "robot_nav_ros/conversions.hpp"
#include "tf2_ros/transform_broadcaster.h"

class SlamNode : public rclcpp::Node {
 public:
  SlamNode() : Node("slam"), tf_broadcaster_(*this) {
    shape_.width = declare_parameter<int>("map_width", 220);
    shape_.height = declare_parameter<int>("map_height", 220);
    shape_.resolution = declare_parameter<double>("resolution", 0.05);
    shape_.origin.x = declare_parameter<double>("origin_x", -0.5);
    shape_.origin.y = declare_parameter<double>("origin_y", -0.5);
    config_.use_scan_matching = declare_parameter<bool>("use_scan_matching", true);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("estimated_pose", 10);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map",
                                                              rclcpp::QoS(1).transient_local());

    // Each scan must be paired with the wheel pose from the same moment.
    const auto qos = rclcpp::SensorDataQoS().get_rmw_qos_profile();
    scan_sub_.subscribe(this, "scan", qos);
    odom_sub_.subscribe(this, "odom", qos);
    synchronizer_ = std::make_unique<Synchronizer>(scan_sub_, odom_sub_, 10);
    synchronizer_->registerCallback(&SlamNode::on_scan, this);

    map_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { publish_map(); });
  }

 private:
  using Synchronizer =
      message_filters::TimeSynchronizer<sensor_msgs::msg::LaserScan, nav_msgs::msg::Odometry>;

  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan,
               const nav_msgs::msg::Odometry::ConstSharedPtr& odom) {
    const robot_nav::Pose odometry = robot_nav_ros::from_msg(odom->pose.pose);
    if (!slam_) slam_.emplace(shape_, odometry, config_);  // the start defines the map frame
    const robot_nav::Pose pose = slam_->update(odometry, robot_nav_ros::from_msg(*scan));

    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = scan->header.stamp;
    msg.header.frame_id = "map";
    msg.pose = robot_nav_ros::to_msg(pose);
    pose_pub_->publish(msg);

    // By convention the correction is published as map -> odom, so that
    // (map -> odom) followed by (odom -> base_link) gives the corrected pose.
    const robot_nav::Pose odom_inverse = robot_nav::motion_between(odometry, robot_nav::Pose{});
    geometry_msgs::msg::TransformStamped tf;
    tf.header = msg.header;
    tf.child_frame_id = "odom";
    tf.transform = robot_nav_ros::to_transform_msg(robot_nav::compose(pose, odom_inverse));
    tf_broadcaster_.sendTransform(tf);
  }

  void publish_map() {
    if (!slam_) return;
    nav_msgs::msg::OccupancyGrid msg = robot_nav_ros::to_msg(slam_->map());
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    map_pub_->publish(msg);
  }

  robot_nav::GridShape shape_;
  robot_nav::SlamConfig config_;
  std::optional<robot_nav::Slam> slam_;

  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan_sub_;
  message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
  std::unique_ptr<Synchronizer> synchronizer_;
  rclcpp::TimerBase::SharedPtr map_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlamNode>());
  rclcpp::shutdown();
  return 0;
}
