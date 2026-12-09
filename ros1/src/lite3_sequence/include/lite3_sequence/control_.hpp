#pragma once
// Basic motion functions for the Lite3, same style as ~/krti/KRTI_2026 control_.hpp:
// a controller object + blocking functions that take (robot, rate, ...) and return true on success.
#include <memory>
#include <string>

#include "geometry_msgs/Twist.h"
#include "lite3_sequence/math_.hpp"
#include "nav_msgs/Odometry.h"
#include "ros/ros.h"

namespace lite3_sequence
{
// Owns the ROS side: reads /odom, sends speed through the velocity gate, heartbeat, state topic.
// execute=false (default) is a dry run: nothing is sent to the robot, odometry is simulated.
class RobotController
{
public:
  RobotController(ros::NodeHandle & nh, ros::NodeHandle & pnh);

  void spinOnce(double dt);                 // ros::spinOnce + dry-run odometry
  void sendVel(double vx, double vy, double wz);
  void sendHeartbeat();
  void sendMode(int code);
  void setState(const std::string & s);

  Pose2D pose() const {return pose_;}
  bool hasOdom() const {return have_odom_;}
  double odomAge() const;
  bool execute() const {return execute_;}
  double rate_hz() const {return rate_hz_;}

  MoveParams move;
  RotateParams rotate;
  double odom_timeout_s{2.0};

private:
  void onOdom(const nav_msgs::Odometry::ConstPtr & msg);

  bool execute_{false}, heartbeat_{true};
  double rate_hz_{20.0};
  Pose2D pose_;
  bool have_odom_{false};
  Cmd last_cmd_;
  ros::Time odom_t_;
  ros::Subscriber odom_sub_;
  ros::Publisher cmd_pub_, simple_pub_, state_pub_;
};

using RobotPtr = std::shared_ptr<RobotController>;

// wait for the first /odom (dry run: returns at once)
bool waitForOdom(const RobotPtr & robot, ros::Rate & rate, double timeout_s = 10.0);

// log a countdown, robot does not move
void countdown(const RobotPtr & robot, ros::Rate & rate, double seconds);

// send zero speed for `seconds`
void stopRobot(const RobotPtr & robot, ros::Rate & rate, double seconds = 1.0);

// stand still for `seconds` (heartbeat keeps going)
void holdPosition(const RobotPtr & robot, ros::Rate & rate, double seconds);

// go to a point in the map frame, holding the current heading
bool moveTo(const RobotPtr & robot, ros::Rate & rate, double x, double y,
  double speed = 0.2, double tolerance = 0.05, double max_time = 30.0);

// move relative to the current pose: forward / left in metres (body frame at the start)
bool moveLocal(const RobotPtr & robot, ros::Rate & rate, double forward, double left,
  double speed = 0.2, double tolerance = 0.05, double max_time = 30.0);

bool moveForward(const RobotPtr & robot, ros::Rate & rate, double distance,
  double speed = 0.2, double tolerance = 0.05, double max_time = 30.0);

// turn in place by an angle (positive = left / counter-clockwise)
bool rotateByDegree(const RobotPtr & robot, ros::Rate & rate, double degrees,
  double speed = 0.4, double tolerance_deg = 3.0, double max_time = 30.0);

// turn in place to an absolute heading in the map frame
bool rotateTo(const RobotPtr & robot, ros::Rate & rate, double yaw_deg,
  double speed = 0.4, double tolerance_deg = 3.0, double max_time = 30.0);
}  // namespace lite3_sequence
