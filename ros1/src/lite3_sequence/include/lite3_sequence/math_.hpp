#pragma once
// Pure maths for the motion functions (no ROS): easy to unit-test.

namespace lite3_sequence
{
struct Pose2D { double x{0}, y{0}, yaw{0}; };       // map frame, yaw in rad
struct Cmd { double vx{0}, vy{0}, wz{0}; };         // body frame

struct MoveParams
{
  double max_speed{0.2};       // m/s
  double max_vy{0.2};          // m/s sideways
  double ramp_s{1.0};          // soft start
  double slow_radius{0.25};    // start slowing this far from the target
  double min_scale{0.5};       // never slower than this fraction while slowing
  double heading_kp{1.0};
  double max_wz{0.4};          // rad/s while holding heading
};

struct RotateParams
{
  double max_wz{0.4};          // rad/s
  double min_wz{0.15};         // below this the robot does not turn
  double kp{1.5};
  double ramp_s{0.5};
};

double clamp(double v, double lim);
double normalize_angle(double a);                    // -> (-pi, pi]
double deg2rad(double d);
double rad2deg(double r);

// velocity that drives cur toward (tx, ty) while holding hold_yaw. dist is set to the remaining distance
Cmd move_to_command(const Pose2D & cur, double tx, double ty, double hold_yaw,
  const MoveParams & p, double elapsed, double & dist);

// angular velocity that turns cur toward target_yaw by the shortest way
double rotate_command(double cur_yaw, double target_yaw, const RotateParams & p, double elapsed);
}  // namespace lite3_sequence
