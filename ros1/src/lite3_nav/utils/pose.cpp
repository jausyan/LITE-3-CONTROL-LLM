#include "lite3_nav/pose.hpp"

#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "nav_msgs/Odometry.h"

namespace lite3_nav
{
bool read_map_pose(ros::NodeHandle & nh, const std::string & odom_topic, double timeout_s, Place & out)
{
  auto msg = ros::topic::waitForMessage<nav_msgs::Odometry>(
    odom_topic, nh, ros::Duration(timeout_s));
  if (!msg) {return false;}
  const auto & q = msg->pose.pose.orientation;
  out.x = msg->pose.pose.position.x;
  out.y = msg->pose.pose.position.y;
  out.yaw = yaw_from_quat(q.x, q.y, q.z, q.w);
  return true;
}

void publish_initial_pose(ros::NodeHandle & nh, const Place & p,
  double delay_s, int repeats)
{
  ros::Publisher pub = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose", 1, true);
  geometry_msgs::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.pose.pose.position.x = p.x;
  m.pose.pose.position.y = p.y;
  quat_from_yaw(p.yaw, m.pose.pose.orientation.z, m.pose.pose.orientation.w);
  m.pose.covariance[0] = 0.25;
  m.pose.covariance[7] = 0.25;
  m.pose.covariance[35] = 0.07;

  if (delay_s > 0.0) {
    ROS_INFO("initial pose in %.1f s (x=%.2f y=%.2f yaw=%.2f)",
      delay_s, p.x, p.y, p.yaw);
    ros::Duration(delay_s).sleep();
  }
  if (repeats < 1) {repeats = 1;}
  for (int i = 0; i < repeats && ros::ok(); ++i) {
    m.header.stamp = ros::Time::now();
    pub.publish(m);
    ros::spinOnce();
    ros::Duration(0.3).sleep();
  }
}
}  // namespace lite3_nav
