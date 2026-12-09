#include "lite3_vision/vision_node.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "vision_lite3");
  ros::NodeHandle nh, pnh("~");
  lite3_vision::VisionNode node(nh, pnh);
  ros::spin();
  return 0;
}
