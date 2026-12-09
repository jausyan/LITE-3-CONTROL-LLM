#include <gtest/gtest.h>

#include "lite3_vision/confirm.hpp"
#include "lite3_vision/detector.hpp"
#include "lite3_vision/pose.hpp"

using namespace lite3_vision;

static cv::Mat K600() {return (cv::Mat_<double>(3, 3) << 600, 0, 320, 0, 600, 240, 0, 0, 1);}

TEST(Pose, DistanceFromBoxWidth)
{
  // 0.10 m object at 1.5 m, fx = 600 -> 40 px wide, centred
  Detection d{0, 0.9f, cv::Rect(300, 220, 40, 40)};
  cv::Point3d p;
  ASSERT_TRUE(estimate_position(d, 0.10, K600(), cv::Mat::zeros(1, 5, CV_64F), p));
  EXPECT_NEAR(p.z, 1.5, 0.02);
  EXPECT_NEAR(p.x, 0.0, 0.01);
  EXPECT_NEAR(p.y, 0.0, 0.01);
}

TEST(Pose, RightOfCentreIsPositiveX)
{
  Detection d{0, 0.9f, cv::Rect(400, 220, 40, 40)};
  cv::Point3d p;
  ASSERT_TRUE(estimate_position(d, 0.10, K600(), cv::Mat::zeros(1, 5, CV_64F), p));
  EXPECT_GT(p.x, 0.1);
}

TEST(Pose, ClosestWins)
{
  std::vector<Located> v = {{Detection{1, .9f, {}}, {0, 0, 3.0}}, {Detection{1, .8f, {}}, {0, 0, 1.2}}};
  ASSERT_NE(closest_of(v, 1), nullptr);
  EXPECT_DOUBLE_EQ(closest_of(v, 1)->p.z, 1.2);
  EXPECT_EQ(closest_of(v, 2), nullptr);
}

TEST(Decode, YoloOutputToFramePixels)
{
  // 640x480 frame, 320x320 letterbox: scale 0.5, pad_y 40. one box centred at model (160,160) 40x40
  DetectorConfig c;
  c.input_w = c.input_h = 320;
  Letterbox lb;
  cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(0));
  make_input(frame, c, lb);
  EXPECT_FLOAT_EQ(lb.scale, 0.5f);
  EXPECT_EQ(lb.pad_y, 40);

  int sz[3] = {1, 6, 10};              // [1, 4+2 classes, 10 candidates]
  cv::Mat out(3, sz, CV_32F, cv::Scalar(0));
  float vals[6] = {160, 160, 40, 40, 0.1f, 0.9f};
  for (int f = 0; f < 6; ++f) {out.at<float>(0, f, 0) = vals[f];}   // candidate 0
  auto dets = decode_yolo(out, frame.size(), c, lb);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_EQ(dets[0].class_id, 1);
  EXPECT_NEAR(dets[0].box.width, 80, 1);
  EXPECT_NEAR(dets[0].box.x + dets[0].box.width / 2.0, 320, 1);
  EXPECT_NEAR(dets[0].box.y + dets[0].box.height / 2.0, 240, 1);
}

TEST(Confirm, FiveOfEight)
{
  Confirmer c(5, 8);
  for (int i = 0; i < 4; ++i) {EXPECT_FALSE(c.update(true));}
  EXPECT_TRUE(c.update(true));
  Confirmer d(5, 8);
  for (int i = 0; i < 20; ++i) {EXPECT_FALSE(d.update(i % 2 == 0));}   // flicker never confirms
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
