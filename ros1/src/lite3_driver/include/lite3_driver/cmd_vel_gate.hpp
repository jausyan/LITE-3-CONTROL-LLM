#pragma once
#include <string>

#include "geometry_msgs/Twist.h"
#include "ros/ros.h"

namespace lite3_driver
{
struct Limits { double vx, vy, wz; };

double clamp(double v, double lim);
geometry_msgs::Twist limit_twist(const geometry_msgs::Twist & in, const Limits & l);

// Limits velocity from <input_topic> and forwards it to <output_topic> (/cmd_vel on the Lite3).
// Publishes only while commands are fresh, then ONE zero when they stop: it never fights
// move_base / teleop with a constant stream of zeros.
class CmdVelGate
{
public:
  CmdVelGate(ros::NodeHandle & nh, ros::NodeHandle & pnh);
  void stop();

private:
  void on_cmd(const geometry_msgs::Twist::ConstPtr & msg);
  void tick(const ros::TimerEvent &);

  Limits limits_;
  double timeout_s_;
  bool fresh_{false};
  geometry_msgs::Twist last_;
  ros::Time last_t_;
  ros::Publisher pub_;
  ros::Subscriber sub_;
  ros::Timer timer_;
};
}  // namespace lite3_driver
