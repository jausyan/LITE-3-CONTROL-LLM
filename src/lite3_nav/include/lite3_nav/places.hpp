#pragma once
#include <map>
#include <string>
#include <vector>

namespace lite3_nav
{
struct Place { double x{0}, y{0}, yaw{0}; };
using Places = std::map<std::string, Place>;

Places load_places(const std::string & path);
void save_places(const std::string & path, const Places & places);
bool all_known(const Places & places, const std::vector<std::string> & names);

double yaw_from_quat(double x, double y, double z, double w);
void quat_from_yaw(double yaw, double & z, double & w);
}  // namespace lite3_nav
