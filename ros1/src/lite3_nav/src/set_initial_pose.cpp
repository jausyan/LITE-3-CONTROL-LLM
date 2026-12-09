// usage: rosrun lite3_nav set_initial_pose [x y yaw]
#include <cstdio>
#include <string>

#include "lite3_nav/cli.hpp"
#include "lite3_nav/pose.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "set_initial_pose");
  ros::NodeHandle nh;
  auto w = lite3_nav::positional_args(argc, argv);
  lite3_nav::Place p;
  if (w.size() > 0) {p.x = std::stod(w[0]);}
  if (w.size() > 1) {p.y = std::stod(w[1]);}
  if (w.size() > 2) {p.yaw = std::stod(w[2]);}

  lite3_nav::publish_initial_pose(nh, p);

  std::printf("initial pose x=%.2f y=%.2f yaw=%.2f\n", p.x, p.y, p.yaw);
  return 0;
}
