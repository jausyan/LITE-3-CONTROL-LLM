#pragma once
#include <opencv2/core.hpp>

namespace lite3_vision
{
struct Detection
{
  int class_id{-1};
  float conf{0.f};
  cv::Rect box;
};

struct Located
{
  Detection det;
  cv::Point3d p;   // camera frame, metres: x right, y down, z forward
};

struct Letterbox
{
  float scale{1.f};
  int pad_x{0}, pad_y{0};
};
}  // namespace lite3_vision
