#pragma once
#include <string>
#include <vector>

#include "lite3_nav/places.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace lite3_nav
{
using Nav = nav2_msgs::action::NavigateToPose;
using NavClient = rclcpp_action::Client<Nav>::SharedPtr;

enum class NavStatus { SUCCEEDED, ABORTED, CANCELED, REJECTED, TIMEOUT };

struct NavResult { NavStatus status; double seconds; };

const char * status_name(NavStatus s);

NavClient make_nav_client(const rclcpp::Node::SharedPtr & node);
bool wait_for_nav(const NavClient & client, double timeout_s);
NavResult go_to(const rclcpp::Node::SharedPtr & node, const NavClient & client,
  const Place & place, double timeout_s);

// visit names `repeat` times, print one line per goal, return the number of failures
int run_visits(const rclcpp::Node::SharedPtr & node, const NavClient & client,
  const Places & places, const std::vector<std::string> & names, int repeat, double timeout_s);
}  // namespace lite3_nav
