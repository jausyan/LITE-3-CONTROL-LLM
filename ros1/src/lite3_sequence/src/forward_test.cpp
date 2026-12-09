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
  pnh.param("distance", distance, 1.0);
  pnh.param("speed", speed, 0.2);
  pnh.param("countdown_s", countdown_s, 3.0);
  pnh.param("rotate_deg", rotate_deg, 0.0);
  ros::Rate rate(robot->rate_hz());

  if (!waitForOdom(robot, rate)) {return 1;}
  countdown(robot, rate, countdown_s);

  bool ok = moveForward(robot, rate, distance, speed);
  if (ok && rotate_deg != 0.0) {ok = rotateByDegree(robot, rate, rotate_deg);}
  stopRobot(robot, rate, 1.0);

  robot->setState(ok ? "DONE" : "ABORTED");
  return ok ? 0 : 1;
}
