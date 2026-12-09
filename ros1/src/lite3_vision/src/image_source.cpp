#include "lite3_vision/image_source_node.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "image_source");
  ros::NodeHandle nh, pnh("~");
  lite3_vision::ImageSourceNode node(nh, pnh);
  node.run();
  return 0;
}
