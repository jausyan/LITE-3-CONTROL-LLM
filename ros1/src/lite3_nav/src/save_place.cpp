// usage: rosrun lite3_nav save_place <name> _places_file:=...
#include <cstdio>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/places.hpp"
#include "lite3_nav/pose.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "save_place");
  ros::NodeHandle nh, pnh("~");
  auto words = lite3_nav::positional_args(argc, argv);
  if (words.empty()) {std::fprintf(stderr, "usage: save_place <name>\n"); return 2;}

  std::string file, odom;
  pnh.param<std::string>("places_file", file, "config/places.yaml");
  pnh.param<std::string>("odom_topic", odom, "/odom");

  lite3_nav::Place here;
  if (!lite3_nav::read_map_pose(nh, odom, 5.0, here)) {
    std::fprintf(stderr, "no pose on %s (is localization running?)\n", odom.c_str());
    return 1;
  }
  auto places = lite3_nav::load_places(file);
  places[words[0]] = here;
  lite3_nav::save_places(file, places);

  std::printf("saved '%s': x=%.2f y=%.2f yaw=%.2f -> %s\n",
    words[0].c_str(), here.x, here.y, here.yaw, file.c_str());
  return 0;
}
