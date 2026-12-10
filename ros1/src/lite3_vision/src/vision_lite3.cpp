#include "lite3_vision/vision_node.hpp"

#include <exception>

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "vision_lite3");
  ros::NodeHandle nh, pnh("~");
  try {
    lite3_vision::VisionNode node(nh, pnh);
    ros::spin();
  } catch (const std::exception & e) {
    ROS_FATAL("vision_lite3: %s", e.what());
    return 1;
  }
  return 0;
}
