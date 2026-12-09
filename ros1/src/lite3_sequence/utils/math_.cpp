#include "lite3_sequence/math_.hpp"

#include <algorithm>
#include <cmath>

namespace lite3_sequence
{
double clamp(double v, double lim) {return std::max(-lim, std::min(lim, v));}

double normalize_angle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a <= -M_PI) {a += 2.0 * M_PI;}
  return a;
}

double deg2rad(double d) {return d * M_PI / 180.0;}
double rad2deg(double r) {return r * 180.0 / M_PI;}

Cmd move_to_command(const Pose2D & cur, double tx, double ty, double hold_yaw,
  const MoveParams & p, double elapsed, double & dist)
{
  double dx = tx - cur.x, dy = ty - cur.y;
  dist = std::hypot(dx, dy);
  Cmd out;
  out.wz = clamp(p.heading_kp * normalize_angle(hold_yaw - cur.yaw), p.max_wz);
  if (dist < 1e-6) {return out;}

  double bx = std::cos(cur.yaw) * dx + std::sin(cur.yaw) * dy;       // target in body frame
  double by = -std::sin(cur.yaw) * dx + std::cos(cur.yaw) * dy;
  double ramp = p.ramp_s > 0 ? std::max(0.2, std::min(1.0, elapsed / p.ramp_s)) : 1.0;
  double taper = std::max(p.min_scale, std::min(1.0, dist / p.slow_radius));
  double speed = p.max_speed * ramp * taper;
  out.vx = bx / dist * speed;
  out.vy = clamp(by / dist * speed, p.max_vy);
  return out;
}

double rotate_command(double cur_yaw, double target_yaw, const RotateParams & p, double elapsed)
{
  double err = normalize_angle(target_yaw - cur_yaw);
  double w = std::fabs(p.kp * err);
  w = std::min(p.max_wz, std::max(p.min_wz, w));
  double ramp = p.ramp_s > 0 ? std::max(0.3, std::min(1.0, elapsed / p.ramp_s)) : 1.0;
  return (err >= 0 ? 1.0 : -1.0) * w * ramp;
}
}  // namespace lite3_sequence
