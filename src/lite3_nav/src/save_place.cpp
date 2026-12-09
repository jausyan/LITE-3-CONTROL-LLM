// usage: save_place <name> [--ros-args -p places_file:=...]
#include <cstdio>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/places.hpp"
#include "lite3_nav/pose.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto words = lite3_nav::positional_args(argc, argv);
  if (words.empty()) {std::fprintf(stderr, "usage: save_place <name>\n"); return 2;}

  auto node = rclcpp::Node::make_shared("save_place");
  auto file = node->declare_parameter<std::string>("places_file", "config/places.yaml");
  auto map_frame = node->declare_parameter<std::string>("map_frame", "map");
  auto base_frame = node->declare_parameter<std::string>("base_frame", "base_link");

  lite3_nav::Place here;
  if (!lite3_nav::lookup_map_pose(node, map_frame, base_frame, 5.0, here)) {
    std::fprintf(stderr, "no TF %s -> %s (is localization running?)\n",
      map_frame.c_str(), base_frame.c_str());
    return 1;
  }
  auto places = lite3_nav::load_places(file);
  places[words[0]] = here;
  lite3_nav::save_places(file, places);

  std::printf("saved '%s': x=%.2f y=%.2f yaw=%.2f -> %s\n",
    words[0].c_str(), here.x, here.y, here.yaw, file.c_str());
  rclcpp::shutdown();
  return 0;
}
