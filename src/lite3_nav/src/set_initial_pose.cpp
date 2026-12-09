// usage: set_initial_pose [x y yaw]
#include <cstdio>
#include <string>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/pose.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto w = lite3_nav::positional_args(argc, argv);
  lite3_nav::Place p;
  if (w.size() > 0) {p.x = std::stod(w[0]);}
  if (w.size() > 1) {p.y = std::stod(w[1]);}
  if (w.size() > 2) {p.yaw = std::stod(w[2]);}

  auto node = rclcpp::Node::make_shared("set_initial_pose");
  lite3_nav::publish_initial_pose(node, p);

  std::printf("initial pose x=%.2f y=%.2f yaw=%.2f\n", p.x, p.y, p.yaw);
  rclcpp::shutdown();
  return 0;
}
