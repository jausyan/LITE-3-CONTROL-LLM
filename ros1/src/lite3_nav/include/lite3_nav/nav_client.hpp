#pragma once
#include <memory>
#include <string>
#include <vector>

#include "actionlib/client/simple_action_client.h"
#include "lite3_nav/places.hpp"
#include "move_base_msgs/MoveBaseAction.h"
#include "ros/ros.h"

namespace lite3_nav
{
using MoveBase = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
using NavClient = std::shared_ptr<MoveBase>;

enum class NavStatus { SUCCEEDED, ABORTED, CANCELED, REJECTED, TIMEOUT };

struct NavResult { NavStatus status; double seconds; };

const char * status_name(NavStatus s);

NavClient make_nav_client();                       // action /move_base
bool wait_for_nav(const NavClient & client, double timeout_s);
NavResult go_to(const NavClient & client, const Place & place, double timeout_s);

// visit names `repeat` times, print one line per goal, return the number of failures
int run_visits(const NavClient & client, const Places & places,
  const std::vector<std::string> & names, int repeat, double timeout_s);
}  // namespace lite3_nav
