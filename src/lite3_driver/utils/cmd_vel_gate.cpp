#include "lite3_driver/cmd_vel_gate.hpp"

#include <chrono>

namespace lite3_driver
{
CmdVelGate::CmdVelGate() : Node("cmd_vel_gate")
{
  auto in = declare_parameter<std::string>("input_topic", "/cmd_vel");
  auto out = declare_parameter<std::string>("output_topic", "/lite3/cmd_vel");
  limits_.vx = declare_parameter<double>("max_vx", 0.4);
  limits_.vy = declare_parameter<double>("max_vy", 0.2);
  limits_.wz = declare_parameter<double>("max_wz", 0.6);
  timeout_s_ = declare_parameter<double>("timeout_s", 0.5);
  auto rate = declare_parameter<double>("rate_hz", 20.0);

  pub_ = create_publisher<geometry_msgs::msg::Twist>(out, 10);
  sub_ = create_subscription<geometry_msgs::msg::Twist>(
    in, 10, std::bind(&CmdVelGate::on_cmd, this, std::placeholders::_1));
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {tick();});

  RCLCPP_INFO(get_logger(), "%s -> %s  limits vx=%.2f vy=%.2f wz=%.2f",
    in.c_str(), out.c_str(), limits_.vx, limits_.vy, limits_.wz);
}

void CmdVelGate::on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  last_ = *msg;
  last_t_ = now();
  has_cmd_ = true;
}

void CmdVelGate::tick()
{
  bool fresh = has_cmd_ && (now() - last_t_).seconds() < timeout_s_;
  pub_->publish(fresh ? limit_twist(last_, limits_) : geometry_msgs::msg::Twist());
}

void CmdVelGate::stop() {pub_->publish(geometry_msgs::msg::Twist());}
}  // namespace lite3_driver
