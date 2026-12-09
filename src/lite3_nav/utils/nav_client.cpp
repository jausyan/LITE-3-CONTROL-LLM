#include "lite3_nav/nav_client.hpp"

#include <chrono>
#include <cstdio>

namespace lite3_nav
{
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

NavClient make_nav_client(const rclcpp::Node::SharedPtr & node)
{
  return rclcpp_action::create_client<Nav>(node, "navigate_to_pose");
}

bool wait_for_nav(const NavClient & client, double timeout_s)
{
  return client->wait_for_action_server(std::chrono::duration<double>(timeout_s));
}

NavResult go_to(const rclcpp::Node::SharedPtr & node, const NavClient & client,
  const Place & place, double timeout_s)
{
  auto t0 = node->now();
  auto elapsed = [&]() {return (node->now() - t0).seconds();};

  Nav::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = node->now();
  goal.pose.pose.position.x = place.x;
  goal.pose.pose.position.y = place.y;
  quat_from_yaw(place.yaw, goal.pose.pose.orientation.z, goal.pose.pose.orientation.w);

  auto gh_f = client->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node, gh_f, std::chrono::seconds(10)) !=
    rclcpp::FutureReturnCode::SUCCESS || !gh_f.get())
  {
    return {NavStatus::REJECTED, elapsed()};
  }
  auto gh = gh_f.get();
  auto res_f = client->async_get_result(gh);
  if (rclcpp::spin_until_future_complete(node, res_f, std::chrono::duration<double>(timeout_s)) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    auto c = client->async_cancel_goal(gh);
    rclcpp::spin_until_future_complete(node, c, std::chrono::seconds(5));
    return {NavStatus::TIMEOUT, elapsed()};
  }
  switch (res_f.get().code) {
    case rclcpp_action::ResultCode::SUCCEEDED: return {NavStatus::SUCCEEDED, elapsed()};
    case rclcpp_action::ResultCode::CANCELED: return {NavStatus::CANCELED, elapsed()};
    default: return {NavStatus::ABORTED, elapsed()};
  }
}

int run_visits(const rclcpp::Node::SharedPtr & node, const NavClient & client,
  const Places & places, const std::vector<std::string> & names, int repeat, double timeout_s)
{
  int fails = 0;
  for (int r = 1; r <= repeat; ++r) {
    for (const auto & n : names) {
      auto res = go_to(node, client, places.at(n), timeout_s);
      std::printf("[%d] %-10s %-9s %.1fs\n", r, n.c_str(), status_name(res.status), res.seconds);
      if (res.status != NavStatus::SUCCEEDED) {++fails;}
    }
  }
  return fails;
}
}  // namespace lite3_nav
