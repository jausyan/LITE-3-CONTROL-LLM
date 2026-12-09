#include "lite3_sequence/control_.hpp"

#include <cmath>

#include "message_transformer/SimpleCMD.h"
#include "std_msgs/String.h"
#include "tf/transform_datatypes.h"

namespace lite3_sequence
{
static const int HEARTBEAT = 0x21040001;      // like Group 1's mission (motion host protocol)

// ------------------------------------------------------------------ RobotController
RobotController::RobotController(ros::NodeHandle & nh, ros::NodeHandle & pnh)
{
  std::string odom_topic, cmd_topic;
  pnh.param("execute", execute_, false);
  pnh.param("send_heartbeat", heartbeat_, true);
  pnh.param("rate_hz", rate_hz_, 20.0);
  pnh.param("odom_timeout_s", odom_timeout_s, 2.0);
  pnh.param("max_speed", move.max_speed, 0.2);
  pnh.param("max_vy", move.max_vy, 0.2);
  pnh.param("ramp_s", move.ramp_s, 1.0);
  pnh.param("slow_radius", move.slow_radius, 0.25);
  pnh.param("max_wz", rotate.max_wz, 0.4);
  pnh.param<std::string>("odom_topic", odom_topic, "/odom");
  pnh.param<std::string>("cmd_topic", cmd_topic, "/lite3/cmd_vel_in");

  odom_sub_ = nh.subscribe(odom_topic, 1, &RobotController::onOdom, this);
  cmd_pub_ = nh.advertise<geometry_msgs::Twist>(cmd_topic, 1);
  simple_pub_ = nh.advertise<message_transformer::SimpleCMD>("/simple_cmd", 1);
  state_pub_ = nh.advertise<std_msgs::String>("/lite3_sequence/state", 1, true);
  if (!execute_) {have_odom_ = true; odom_t_ = ros::Time::now();}      // dry run: simulated odometry
  ROS_INFO("RobotController: %s", execute_ ? "EXECUTE (robot will move)" : "DRY RUN (nothing is sent to the robot)");
}

void RobotController::onOdom(const nav_msgs::Odometry::ConstPtr & msg)
{
  if (!execute_) {return;}
  pose_.x = msg->pose.pose.position.x;
  pose_.y = msg->pose.pose.position.y;
  pose_.yaw = tf::getYaw(msg->pose.pose.orientation);
  have_odom_ = true;
  odom_t_ = ros::Time::now();
}

double RobotController::odomAge() const {return (ros::Time::now() - odom_t_).toSec();}

void RobotController::spinOnce(double dt)
{
  ros::spinOnce();
  if (!execute_) {                              // pretend the robot did what we asked
    pose_.x += (last_cmd_.vx * std::cos(pose_.yaw) - last_cmd_.vy * std::sin(pose_.yaw)) * dt;
    pose_.y += (last_cmd_.vx * std::sin(pose_.yaw) + last_cmd_.vy * std::cos(pose_.yaw)) * dt;
    pose_.yaw = normalize_angle(pose_.yaw + last_cmd_.wz * dt);
    odom_t_ = ros::Time::now();
  }
}

void RobotController::sendVel(double vx, double vy, double wz)
{
  last_cmd_.vx = vx;
  last_cmd_.vy = vy;
  last_cmd_.wz = wz;
  if (!execute_) {return;}
  geometry_msgs::Twist t;
  t.linear.x = vx;
  t.linear.y = vy;
  t.angular.z = wz;
  cmd_pub_.publish(t);
}

void RobotController::sendMode(int code)
{
  if (!execute_) {return;}
  message_transformer::SimpleCMD m;
  m.cmd_code = code;
  m.cmd_value = 0;
  m.type = 0;
  simple_pub_.publish(m);
}

void RobotController::sendHeartbeat() {if (heartbeat_) {sendMode(HEARTBEAT);}}

void RobotController::setState(const std::string & s)
{
  std_msgs::String m;
  m.data = s;
  state_pub_.publish(m);
  ROS_INFO("state %s", s.c_str());
}

// ------------------------------------------------------------------ helpers
static bool odomOk(const RobotPtr & robot)
{
  if (robot->odomAge() > robot->odom_timeout_s) {
    ROS_ERROR("odometry lost (%.1f s)", robot->odomAge());
    return false;
  }
  return true;
}

static void halt(const RobotPtr & robot) {robot->sendVel(0, 0, 0);}

// ------------------------------------------------------------------ functions
bool waitForOdom(const RobotPtr & robot, ros::Rate & rate, double timeout_s)
{
  robot->setState("WAIT_ODOM");
  ros::Time t0 = ros::Time::now();
  while (ros::ok() && !robot->hasOdom()) {
    robot->spinOnce(1.0 / robot->rate_hz());
    if ((ros::Time::now() - t0).toSec() > timeout_s) {ROS_ERROR("no odometry"); return false;}
    rate.sleep();
  }
  return ros::ok();
}

void countdown(const RobotPtr & robot, ros::Rate & rate, double seconds)
{
  robot->setState("COUNTDOWN");
  ros::Time t0 = ros::Time::now();
  int shown = -1;
  while (ros::ok()) {
    double left = seconds - (ros::Time::now() - t0).toSec();
    if (left <= 0) {break;}
    if (static_cast<int>(std::ceil(left)) != shown) {
      shown = static_cast<int>(std::ceil(left));
      ROS_WARN("moving in %d s", shown);
    }
    robot->spinOnce(1.0 / robot->rate_hz());
    robot->sendHeartbeat();
    rate.sleep();
  }
}

void stopRobot(const RobotPtr & robot, ros::Rate & rate, double seconds)
{
  robot->setState("STOP");
  ros::Time t0 = ros::Time::now();
  do {
    halt(robot);
    robot->spinOnce(1.0 / robot->rate_hz());
    robot->sendHeartbeat();
    rate.sleep();
  } while (ros::ok() && (ros::Time::now() - t0).toSec() < seconds);
}

void holdPosition(const RobotPtr & robot, ros::Rate & rate, double seconds)
{
  robot->setState("HOLD");
  stopRobot(robot, rate, seconds);
}

bool moveTo(const RobotPtr & robot, ros::Rate & rate, double x, double y,
  double speed, double tolerance, double max_time)
{
  robot->setState("MOVE_TO");
  MoveParams p = robot->move;
  p.max_speed = speed;
  const double dt = 1.0 / robot->rate_hz();
  const double hold_yaw = robot->pose().yaw;
  double dist = 0, d0 = 0, last_log = -1;
  move_to_command(robot->pose(), x, y, hold_yaw, p, 0.0, d0);
  ROS_INFO("moveTo (%.2f, %.2f): %.2f m away", x, y, d0);
  ros::Time t0 = ros::Time::now();

  while (ros::ok()) {
    robot->spinOnce(dt);
    double elapsed = (ros::Time::now() - t0).toSec();
    if (!odomOk(robot)) {halt(robot); return false;}
    Cmd c = move_to_command(robot->pose(), x, y, hold_yaw, p, elapsed, dist);
    if (dist <= tolerance) {halt(robot); ROS_INFO("moveTo done, %.2f m left", dist); return true;}
    if (elapsed > max_time) {halt(robot); ROS_ERROR("moveTo timeout, %.2f m left", dist); return false;}
    if (dist > d0 + 0.5) {halt(robot); ROS_ERROR("moveTo moving away from the target"); return false;}
    robot->sendVel(c.vx, c.vy, c.wz);
    robot->sendHeartbeat();
    if (elapsed - last_log >= 1.0) {
      last_log = elapsed;
      ROS_INFO("moveTo  left=%.2f m  v=(%.2f, %.2f) w=%.2f", dist, c.vx, c.vy, c.wz);
    }
    rate.sleep();
  }
  halt(robot);
  return false;
}

bool moveLocal(const RobotPtr & robot, ros::Rate & rate, double forward, double left,
  double speed, double tolerance, double max_time)
{
  Pose2D s = robot->pose();
  double tx = s.x + std::cos(s.yaw) * forward - std::sin(s.yaw) * left;
  double ty = s.y + std::sin(s.yaw) * forward + std::cos(s.yaw) * left;
  return moveTo(robot, rate, tx, ty, speed, tolerance, max_time);
}

bool moveForward(const RobotPtr & robot, ros::Rate & rate, double distance,
  double speed, double tolerance, double max_time)
{
  return moveLocal(robot, rate, distance, 0.0, speed, tolerance, max_time);
}

bool rotateTo(const RobotPtr & robot, ros::Rate & rate, double yaw_deg,
  double speed, double tolerance_deg, double max_time)
{
  robot->setState("ROTATE");
  RotateParams p = robot->rotate;
  p.max_wz = speed;
  const double dt = 1.0 / robot->rate_hz();
  const double target = normalize_angle(deg2rad(yaw_deg));
  const double tol = deg2rad(tolerance_deg);
  ros::Time t0 = ros::Time::now();
  double last_log = -1;

  while (ros::ok()) {
    robot->spinOnce(dt);
    double elapsed = (ros::Time::now() - t0).toSec();
    if (!odomOk(robot)) {halt(robot); return false;}
    double err = normalize_angle(target - robot->pose().yaw);
    if (std::fabs(err) <= tol) {halt(robot); ROS_INFO("rotate done, %.1f deg left", rad2deg(err)); return true;}
    if (elapsed > max_time) {halt(robot); ROS_ERROR("rotate timeout, %.1f deg left", rad2deg(err)); return false;}
    robot->sendVel(0, 0, rotate_command(robot->pose().yaw, target, p, elapsed));
    robot->sendHeartbeat();
    if (elapsed - last_log >= 1.0) {
      last_log = elapsed;
      ROS_INFO("rotate  left=%.1f deg", rad2deg(err));
    }
    rate.sleep();
  }
  halt(robot);
  return false;
}

bool rotateByDegree(const RobotPtr & robot, ros::Rate & rate, double degrees,
  double speed, double tolerance_deg, double max_time)
{
  double target = rad2deg(robot->pose().yaw) + degrees;
  return rotateTo(robot, rate, target, speed, tolerance_deg, max_time);
}
}  // namespace lite3_sequence
