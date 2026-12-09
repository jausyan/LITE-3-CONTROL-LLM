// usage: rosrun lite3_nav go_to_place <place>... _places_file:=... _repeat:=3 _nav_timeout_s:=60
#include <cstdio>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/nav_client.hpp"
#include "lite3_nav/places.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "go_to_place");
  ros::NodeHandle pnh("~");
  auto names = lite3_nav::positional_args(argc, argv);
  if (names.empty()) {std::fprintf(stderr, "usage: go_to_place <place>...\n"); return 2;}

  std::string file;
  double timeout_s;
  int repeat;
  pnh.param<std::string>("places_file", file, "config/places.yaml");
  pnh.param("nav_timeout_s", timeout_s, 120.0);
  pnh.param("repeat", repeat, 1);

  auto places = lite3_nav::load_places(file);
  if (!lite3_nav::all_known(places, names)) {
    std::fprintf(stderr, "unknown place in %s\n", file.c_str());
    return 2;
  }
  auto client = lite3_nav::make_nav_client();
  if (!lite3_nav::wait_for_nav(client, 10.0)) {
    std::fprintf(stderr, "move_base not available\n");
    return 1;
  }

  int fails = lite3_nav::run_visits(client, places, names, repeat, timeout_s);

  std::printf("%s (%d failed)\n", fails ? "FAIL" : "OK", fails);
  return fails ? 1 : 0;
}
