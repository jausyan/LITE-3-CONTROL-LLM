#include "lite3_nav/places.hpp"

#include <cmath>
#include <fstream>

#include "yaml-cpp/yaml.h"

namespace lite3_nav
{
Places load_places(const std::string & path)
{
  Places out;
  if (!std::ifstream(path).good()) {return out;}
  YAML::Node root = YAML::LoadFile(path);
  if (!root["places"]) {return out;}
  for (auto it = root["places"].begin(); it != root["places"].end(); ++it) {
    Place p;
    p.x = it->second["x"].as<double>();
    p.y = it->second["y"].as<double>();
    p.yaw = it->second["yaw"].as<double>();
    out[it->first.as<std::string>()] = p;
  }
  return out;
}

void save_places(const std::string & path, const Places & places)
{
  YAML::Emitter e;
  e.SetDoublePrecision(3);
  e << YAML::BeginMap << YAML::Key << "places" << YAML::Value << YAML::BeginMap;
  for (const auto & kv : places) {
    e << YAML::Key << kv.first << YAML::Value << YAML::Flow << YAML::BeginMap
      << YAML::Key << "x" << YAML::Value << kv.second.x
      << YAML::Key << "y" << YAML::Value << kv.second.y
      << YAML::Key << "yaw" << YAML::Value << kv.second.yaw << YAML::EndMap;
  }
  e << YAML::EndMap << YAML::EndMap;
  std::ofstream(path) << e.c_str() << "\n";
}

bool all_known(const Places & places, const std::vector<std::string> & names)
{
  for (const auto & n : names) {
    if (!places.count(n)) {return false;}
  }
  return true;
}

double yaw_from_quat(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

void quat_from_yaw(double yaw, double & z, double & w)
{
  z = std::sin(yaw / 2.0);
  w = std::cos(yaw / 2.0);
}
}  // namespace lite3_nav
