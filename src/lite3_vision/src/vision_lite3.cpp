#include "lite3_vision/vision_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lite3_vision::VisionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
