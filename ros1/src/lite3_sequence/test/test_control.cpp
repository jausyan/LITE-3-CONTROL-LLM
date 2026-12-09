#include <gtest/gtest.h>

#include <cmath>

#include "lite3_sequence/math_.hpp"

using namespace lite3_sequence;

TEST(Math, NormalizeAngleWraps)
{
  EXPECT_NEAR(normalize_angle(3 * M_PI / 2), -M_PI / 2, 1e-9);
  EXPECT_NEAR(normalize_angle(-3 * M_PI / 2), M_PI / 2, 1e-9);
  EXPECT_NEAR(normalize_angle(0.3), 0.3, 1e-9);
}

TEST(MoveTo, ForwardTargetGivesOnlyVx)
{
  Pose2D cur;
  double dist;
  Cmd c = move_to_command(cur, 1.0, 0.0, 0.0, MoveParams(), 5.0, dist);
  EXPECT_NEAR(dist, 1.0, 1e-9);
  EXPECT_GT(c.vx, 0.0);
  EXPECT_NEAR(c.vy, 0.0, 1e-9);
  EXPECT_NEAR(c.wz, 0.0, 1e-9);
}

TEST(MoveTo, TargetOnTheLeftGivesPositiveVy)
{
  Pose2D cur;
  double dist;
  Cmd c = move_to_command(cur, 0.0, 1.0, 0.0, MoveParams(), 5.0, dist);
  EXPECT_GT(c.vy, 0.0);
  EXPECT_NEAR(c.vx, 0.0, 1e-9);
}

TEST(MoveTo, BodyFrameFollowsHeading)
{
  Pose2D cur{0, 0, M_PI / 2};                  // facing +y: a target at +y is straight ahead
  double dist;
  Cmd c = move_to_command(cur, 0.0, 1.0, M_PI / 2, MoveParams(), 5.0, dist);
  EXPECT_GT(c.vx, 0.0);
  EXPECT_NEAR(c.vy, 0.0, 1e-9);
}

TEST(MoveTo, NeverFasterThanMaxSpeed)
{
  MoveParams p;
  p.max_speed = 0.2;
  Pose2D cur;
  double dist;
  for (double t = 0; t < 5; t += 0.1) {
    Cmd c = move_to_command(cur, 3.0, 0.0, 0.0, p, t, dist);
    EXPECT_LE(std::hypot(c.vx, c.vy), 0.2 + 1e-9);
  }
}

TEST(MoveTo, SoftStartAndSlowNearTarget)
{
  MoveParams p;
  Pose2D cur;
  double dist;
  Cmd start = move_to_command(cur, 3.0, 0.0, 0.0, p, 0.0, dist);
  Cmd cruise = move_to_command(cur, 3.0, 0.0, 0.0, p, 5.0, dist);
  Cmd near = move_to_command(Pose2D{2.9, 0, 0}, 3.0, 0.0, 0.0, p, 5.0, dist);
  EXPECT_LT(start.vx, cruise.vx);
  EXPECT_LT(near.vx, cruise.vx);
  EXPECT_GT(near.vx, 0.0);
}

TEST(MoveTo, HoldsHeading)
{
  Pose2D cur{0, 0, 0.2};                       // drifted left by 0.2 rad, should turn back right
  double dist;
  Cmd c = move_to_command(cur, 1.0, 0.0, 0.0, MoveParams(), 5.0, dist);
  EXPECT_LT(c.wz, 0.0);
  EXPECT_LE(std::fabs(c.wz), MoveParams().max_wz + 1e-9);
}

TEST(Rotate, TakesTheShortWay)
{
  RotateParams p;
  EXPECT_GT(rotate_command(0.0, 1.0, p, 5.0), 0.0);
  EXPECT_LT(rotate_command(0.0, -1.0, p, 5.0), 0.0);
  EXPECT_LT(rotate_command(3.0, -3.0, p, 5.0), 0.0 + 1e-9 + 1.0);   // crosses +-pi: 3 -> -3 is a short LEFT turn
  EXPECT_GT(rotate_command(3.0, -3.0, p, 5.0), 0.0);
}

TEST(Rotate, SpeedWithinLimits)
{
  RotateParams p;
  for (double e = 0.01; e < 3.0; e += 0.1) {
    double w = std::fabs(rotate_command(0.0, e, p, 5.0));
    EXPECT_LE(w, p.max_wz + 1e-9);
    EXPECT_GE(w, p.min_wz - 1e-9);
  }
}

// closed loop on the pure functions: simulated robot, odometry only at 5 Hz
TEST(Loop, MoveToReachesOneMeter)
{
  MoveParams p;
  Pose2D robot;
  Cmd c;
  double dt = 0.05, t = 0, dist = 1.0;
  Pose2D odom = robot;
  for (int i = 0; i < 2000 && dist > 0.05; ++i, t += dt) {
    if (i % 4 == 0) {odom = robot;}
    Cmd cmd = move_to_command(odom, 1.0, 0.0, 0.0, p, t, dist);
    c = cmd;
    robot.x += c.vx * dt;
    robot.y += c.vy * dt;
    robot.yaw += c.wz * dt;
  }
  EXPECT_NEAR(robot.x, 1.0, 0.1);
  EXPECT_LT(robot.x, 1.1);
}

TEST(Loop, RotateReachesNinetyDegrees)
{
  RotateParams p;
  double yaw = 0, odom = 0, target = M_PI / 2, t = 0, dt = 0.05;
  for (int i = 0; i < 2000 && std::fabs(normalize_angle(target - odom)) > deg2rad(3); ++i, t += dt) {
    if (i % 4 == 0) {odom = yaw;}
    yaw += rotate_command(odom, target, p, t) * dt;
  }
  EXPECT_NEAR(yaw, target, deg2rad(8));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
