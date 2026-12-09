#include <algorithm>

#include "lite3_driver/cmd_vel_gate.hpp"

namespace lite3_driver
{
double clamp(double v, double lim) {return std::max(-lim, std::min(lim, v));}

geometry_msgs::msg::Twist limit_twist(const geometry_msgs::msg::Twist & in, const Limits & l)
{
  geometry_msgs::msg::Twist out;
  out.linear.x = clamp(in.linear.x, l.vx);
  out.linear.y = clamp(in.linear.y, l.vy);
  out.angular.z = clamp(in.angular.z, l.wz);
  return out;
}
}  // namespace lite3_driver
