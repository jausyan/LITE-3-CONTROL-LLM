#include "lite3_nav/cli.hpp"

#include "rclcpp/rclcpp.hpp"

namespace lite3_nav
{
std::vector<std::string> positional_args(int argc, char ** argv)
{
  auto all = rclcpp::remove_ros_arguments(argc, argv);
  return std::vector<std::string>(all.begin() + 1, all.end());
}
}  // namespace lite3_nav
