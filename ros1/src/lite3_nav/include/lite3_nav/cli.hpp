#pragma once
#include <string>
#include <vector>

namespace lite3_nav
{
// non-ROS command line words (without the program name)
std::vector<std::string> positional_args(int argc, char ** argv);
}  // namespace lite3_nav
