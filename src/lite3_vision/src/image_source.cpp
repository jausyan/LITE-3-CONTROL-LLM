#include "lite3_vision/image_source_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lite3_vision::ImageSourceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
