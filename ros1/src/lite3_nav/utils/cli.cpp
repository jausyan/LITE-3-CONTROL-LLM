#include "lite3_nav/cli.hpp"

#include "ros/ros.h"

namespace lite3_nav
{
std::vector<std::string> positional_args(int argc, char ** argv)
{
  std::vector<std::string> all;
  ros::removeROSArgs(argc, argv, all);
  return std::vector<std::string>(all.begin() + 1, all.end());
}
}  // namespace lite3_nav
