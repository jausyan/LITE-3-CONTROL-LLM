#include "lite3_nav/nav_client.hpp"

#include <cstdio>

namespace lite3_nav
{
using actionlib::SimpleClientGoalState;

const char * status_name(NavStatus s)
{
  switch (s) {
    case NavStatus::SUCCEEDED: return "SUCCEEDED";
    case NavStatus::ABORTED: return "ABORTED";
    case NavStatus::CANCELED: return "CANCELED";
    case NavStatus::REJECTED: return "REJECTED";
    default: return "TIMEOUT";
  }
}

NavClient make_nav_client() {return NavClient(new MoveBase("move_base", true));}

bool wait_for_nav(const NavClient & client, double timeout_s)
{
  return client->waitForServer(ros::Duration(timeout_s));
}

NavResult go_to(const NavClient & client, const Place & place, double timeout_s)
{
  ros::Time t0 = ros::Time::now();
  auto elapsed = [&]() {return (ros::Time::now() - t0).toSec();};

  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.header.stamp = ros::Time::now();
  goal.target_pose.pose.position.x = place.x;
  goal.target_pose.pose.position.y = place.y;
  quat_from_yaw(place.yaw, goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w);
  client->sendGoal(goal);

  if (!client->waitForResult(ros::Duration(timeout_s))) {
    client->cancelGoal();
    client->waitForResult(ros::Duration(5.0));
    return {NavStatus::TIMEOUT, elapsed()};
  }
  auto s = client->getState();
  if (s == SimpleClientGoalState::SUCCEEDED) {return {NavStatus::SUCCEEDED, elapsed()};}
  if (s == SimpleClientGoalState::REJECTED) {return {NavStatus::REJECTED, elapsed()};}
  if (s == SimpleClientGoalState::PREEMPTED || s == SimpleClientGoalState::RECALLED) {
    return {NavStatus::CANCELED, elapsed()};
  }
  return {NavStatus::ABORTED, elapsed()};
}

int run_visits(const NavClient & client, const Places & places,
  const std::vector<std::string> & names, int repeat, double timeout_s)
{
  int fails = 0;
  for (int r = 1; r <= repeat; ++r) {
    for (const auto & n : names) {
      auto res = go_to(client, places.at(n), timeout_s);
      std::printf("[%d] %-10s %-9s %.1fs\n", r, n.c_str(), status_name(res.status), res.seconds);
      if (res.status != NavStatus::SUCCEEDED) {++fails;}
    }
  }
  return fails;
}
}  // namespace lite3_nav
