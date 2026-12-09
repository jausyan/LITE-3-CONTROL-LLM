#include "lite3_driver/cmd_vel_gate.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lite3_driver::CmdVelGate>();
  rclcpp::spin(node);
  if (rclcpp::ok()) {node->stop();}
  rclcpp::shutdown();
  return 0;
}
