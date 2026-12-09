#include "lite3_driver/cmd_vel_gate.hpp"

namespace lite3_driver
{
CmdVelGate::CmdVelGate(ros::NodeHandle & nh, ros::NodeHandle & pnh)
{
  std::string in, out;
  double rate;
  pnh.param<std::string>("input_topic", in, "/lite3/cmd_vel_in");
  pnh.param<std::string>("output_topic", out, "/cmd_vel");
  pnh.param("max_vx", limits_.vx, 0.4);
  pnh.param("max_vy", limits_.vy, 0.2);
  pnh.param("max_wz", limits_.wz, 0.6);
  pnh.param("timeout_s", timeout_s_, 0.5);
  pnh.param("rate_hz", rate, 20.0);

  pub_ = nh.advertise<geometry_msgs::Twist>(out, 1);
  sub_ = nh.subscribe(in, 1, &CmdVelGate::on_cmd, this);
  timer_ = nh.createTimer(ros::Duration(1.0 / rate), &CmdVelGate::tick, this);
  ROS_INFO("cmd_vel_gate: %s -> %s  limits vx=%.2f vy=%.2f wz=%.2f",
    in.c_str(), out.c_str(), limits_.vx, limits_.vy, limits_.wz);
}

void CmdVelGate::on_cmd(const geometry_msgs::Twist::ConstPtr & msg)
{
  last_ = *msg;
  last_t_ = ros::Time::now();
  fresh_ = true;
}

void CmdVelGate::tick(const ros::TimerEvent &)
{
  if (!fresh_) {return;}
  if ((ros::Time::now() - last_t_).toSec() < timeout_s_) {
    pub_.publish(limit_twist(last_, limits_));
  } else {
    fresh_ = false;
    pub_.publish(geometry_msgs::Twist());    // one stop when commands end
  }
}

void CmdVelGate::stop() {pub_.publish(geometry_msgs::Twist());}
}  // namespace lite3_driver
