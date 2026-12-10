// Test sequence: wait for odometry, count down, drive forward, (optionally turn), stop.
// Dry run unless _execute:=true.
#include "lite3_sequence/control_.hpp"

using namespace lite3_sequence;

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "forward_test");
  ros::NodeHandle nh, pnh("~");
  auto robot = std::make_shared<RobotController>(nh, pnh);

  double distance, speed, countdown_s, rotate_deg;
  bool auto_mode;
  pnh.param("distance", distance, 1.0);
  pnh.param("speed", speed, 0.2);
  pnh.param("countdown_s", countdown_s, 3.0);
  pnh.param("rotate_deg", rotate_deg, 0.0);
  pnh.param("auto_mode", auto_mode, false);
  ros::Rate rate(robot->rate_hz());

  if (!waitForOdom(robot, rate)) {return 1;}
  if (auto_mode && robot->execute()) {
    // Some Lite3 firmware ignores /cmd_vel unless it is in AUTO_MODE (Group 1).
    robot->sendMode(0x21010C03);
    ROS_WARN("sent AUTO_MODE 0x21010C03");
  }
  countdown(robot, rate, countdown_s);

  bool ok = moveForward(robot, rate, distance, speed);
  if (ok && rotate_deg != 0.0) {ok = rotateByDegree(robot, rate, rotate_deg);}
  stopRobot(robot, rate, 1.0);

  robot->setState(ok ? "DONE" : "ABORTED");
  return ok ? 0 : 1;
}
