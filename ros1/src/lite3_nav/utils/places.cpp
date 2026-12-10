#include "lite3_nav/places.hpp"

#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>

#include "yaml-cpp/yaml.h"

namespace lite3_nav
{
Places load_places(const std::string & path)
{
  Places out;
  if (!std::ifstream(path).good()) {
    std::fprintf(stderr, "places file %s not found\n", path.c_str());
    return out;
  }
  try {
    YAML::Node root = YAML::LoadFile(path);
    if (!root["places"]) {return out;}
    for (auto it = root["places"].begin(); it != root["places"].end(); ++it) {
      const YAML::Node & node = it->second;
      if (!node["x"] || !node["y"] || !node["yaw"]) {
        std::fprintf(stderr, "places file %s: '%s' needs x, y and yaw\n",
          path.c_str(), it->first.as<std::string>().c_str());
        continue;
      }
      Place p;
      p.x = node["x"].as<double>();
      p.y = node["y"].as<double>();
      p.yaw = node["yaw"].as<double>();
      out[it->first.as<std::string>()] = p;
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "cannot read places file %s: %s\n", path.c_str(), e.what());
    out.clear();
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
