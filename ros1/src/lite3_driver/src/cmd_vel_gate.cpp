#include "lite3_driver/cmd_vel_gate.hpp"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "cmd_vel_gate");
  ros::NodeHandle nh, pnh("~");
  lite3_driver::CmdVelGate gate(nh, pnh);
  ros::spin();
  gate.stop();
  return 0;
}
