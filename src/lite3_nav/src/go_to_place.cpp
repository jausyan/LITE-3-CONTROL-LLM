// usage: go_to_place <place> [<place> ...] [--ros-args -p repeat:=3 -p nav_timeout_s:=60.0]
#include <cstdio>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/nav_client.hpp"
#include "lite3_nav/places.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto names = lite3_nav::positional_args(argc, argv);
  if (names.empty()) {std::fprintf(stderr, "usage: go_to_place <place>...\n"); return 2;}

  auto node = rclcpp::Node::make_shared("go_to_place");
  auto file = node->declare_parameter<std::string>("places_file", "config/places.yaml");
  auto timeout_s = node->declare_parameter<double>("nav_timeout_s", 120.0);
  auto repeat = node->declare_parameter<int>("repeat", 1);

  auto places = lite3_nav::load_places(file);
  if (!lite3_nav::all_known(places, names)) {
    std::fprintf(stderr, "unknown place in %s\n", file.c_str());
    return 2;
  }
  auto client = lite3_nav::make_nav_client(node);
  if (!lite3_nav::wait_for_nav(client, 10.0)) {
    std::fprintf(stderr, "navigate_to_pose not available (is nav2 up?)\n");
    return 1;
  }

  int fails = lite3_nav::run_visits(node, client, places, names, repeat, timeout_s);

  std::printf("%s (%d failed)\n", fails ? "FAIL" : "OK", fails);
  rclcpp::shutdown();
  return fails ? 1 : 0;
}
