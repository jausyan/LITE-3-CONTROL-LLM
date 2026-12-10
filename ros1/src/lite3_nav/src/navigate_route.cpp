// Navigate the robot along an ordered route from a YAML file.
//
// usage: rosrun lite3_nav navigate_route _route_file:=config/route.yaml \
//                                      _places_file:=config/places.yaml
//
// Route file (config/route.yaml):
//   route: [place1, place2, place3]   # ordered, every name must be in places.yaml
//   repeat: 1
//   nav_timeout_s: 90
//
// Reuses the same move_base client as go_to_place, so behaviour and status
// names are identical; this program just makes the route a file, which is what
// the demo needs (a repeatable navigation program, not an ad-hoc CLI list).
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "lite3_nav/nav_client.hpp"
#include "lite3_nav/places.hpp"
#include "yaml-cpp/yaml.h"

namespace
{
bool load_route(const std::string & path, std::vector<std::string> & names,
  int & repeat, double & timeout_s)
{
  try {
    YAML::Node root = YAML::LoadFile(path);
    if (!root["route"] || !root["route"].IsSequence()) {
      std::fprintf(stderr, "route file %s: missing a 'route:' list\n", path.c_str());
      return false;
    }
    for (const auto & n : root["route"]) {names.push_back(n.as<std::string>());}
    repeat = root["repeat"] ? root["repeat"].as<int>() : 1;
    timeout_s = root["nav_timeout_s"] ? root["nav_timeout_s"].as<double>() : 120.0;
    if (names.empty()) {
      std::fprintf(stderr, "route file %s: 'route:' is empty\n", path.c_str());
      return false;
    }
    if (repeat < 1) {repeat = 1;}
    return true;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "cannot read route file %s: %s\n", path.c_str(), e.what());
    return false;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "navigate_route");
  ros::NodeHandle pnh("~");

  std::string route_file, places_file;
  pnh.param<std::string>("route_file", route_file, "config/route.yaml");
  pnh.param<std::string>("places_file", places_file, "config/places.yaml");

  std::vector<std::string> names;
  int repeat = 1;
  double timeout_s = 120.0;
  if (!load_route(route_file, names, repeat, timeout_s)) {return 2;}

  auto places = lite3_nav::load_places(places_file);
  if (!lite3_nav::all_known(places, names)) {
    std::fprintf(stderr, "route refers to places missing from %s:\n", places_file.c_str());
    for (const auto & n : names) {
      if (!places.count(n)) {std::fprintf(stderr, "  missing: %s\n", n.c_str());}
    }
    std::fprintf(stderr, "save points with: script/place.sh save <name>\n");
    return 2;
  }

  auto client = lite3_nav::make_nav_client();
  if (!lite3_nav::wait_for_nav(client, 15.0)) {
    std::fprintf(stderr, "move_base not available (is localization running?)\n");
    return 1;
  }

  std::printf("route %s: %zu places, repeat %d, timeout %.0f s\n",
    route_file.c_str(), names.size(), repeat, timeout_s);
  int fails = lite3_nav::run_visits(client, places, names, repeat, timeout_s);

  std::printf("%s (%d failed)\n", fails ? "FAIL" : "OK", fails);
  return fails ? 1 : 0;
}
