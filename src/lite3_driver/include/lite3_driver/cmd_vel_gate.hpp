#pragma once
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lite3_driver
{
struct Limits { double vx, vy, wz; };

double clamp(double v, double lim);
geometry_msgs::msg::Twist limit_twist(const geometry_msgs::msg::Twist & in, const Limits & l);

class CmdVelGate : public rclcpp::Node
{
public:
  CmdVelGate();
  void stop();

private:
  void on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg);
  void tick();

  Limits limits_;
  double timeout_s_;
  bool has_cmd_{false};
  geometry_msgs::msg::Twist last_;
  rclcpp::Time last_t_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace lite3_driver
