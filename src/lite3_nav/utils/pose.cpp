#include "lite3_nav/pose.hpp"

#include <chrono>
#include <thread>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace lite3_nav
{
bool lookup_map_pose(
  const rclcpp::Node::SharedPtr & node, const std::string & map_frame,
  const std::string & base_frame, double timeout_s, Place & out)
{
  tf2_ros::Buffer buf(node->get_clock());
  tf2_ros::TransformListener listener(buf);
  auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
    try {
      auto t = buf.lookupTransform(map_frame, base_frame, tf2::TimePointZero);
      const auto & q = t.transform.rotation;
      out.x = t.transform.translation.x;
      out.y = t.transform.translation.y;
      out.yaw = yaw_from_quat(q.x, q.y, q.z, q.w);
      return true;
    } catch (const tf2::TransformException &) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  return false;
}

void publish_initial_pose(const rclcpp::Node::SharedPtr & node, const Place & p)
{
  auto pub = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", rclcpp::QoS(1).reliable().transient_local());
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.header.stamp = node->now();
  m.pose.pose.position.x = p.x;
  m.pose.pose.position.y = p.y;
  quat_from_yaw(p.yaw, m.pose.pose.orientation.z, m.pose.pose.orientation.w);
  m.pose.covariance[0] = 0.25;
  m.pose.covariance[7] = 0.25;
  m.pose.covariance[35] = 0.07;
  for (int i = 0; i < 5; ++i) {
    pub->publish(m);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }
}
}  // namespace lite3_nav
