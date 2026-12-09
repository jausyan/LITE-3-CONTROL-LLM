#pragma once
#include <string>

#include "lite3_nav/places.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lite3_nav
{
// current robot pose in the map frame from TF; false if not available within timeout_s
bool lookup_map_pose(
  const rclcpp::Node::SharedPtr & node, const std::string & map_frame,
  const std::string & base_frame, double timeout_s, Place & out);

// publish /initialpose (several times: amcl may start late)
void publish_initial_pose(const rclcpp::Node::SharedPtr & node, const Place & p);
}  // namespace lite3_nav
