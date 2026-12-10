#pragma once
#include <string>

#include "lite3_nav/places.hpp"
#include "ros/ros.h"

namespace lite3_nav
{
// current robot pose in the map frame. The Lite3 /odom (hdl_localization) is already map -> base_link.
bool read_map_pose(ros::NodeHandle & nh, const std::string & odom_topic, double timeout_s, Place & out);

// publish /initialpose (several times: localization may start late).
// delay_s lets a launch file wait until hdl_localization is ready;
// repeats covers a localization node that subscribes a moment later.
void publish_initial_pose(ros::NodeHandle & nh, const Place & p,
  double delay_s = 0.0, int repeats = 5);
}  // namespace lite3_nav
