#pragma once
#include <vector>

#include "lite3_vision/types.hpp"

namespace lite3_vision
{
// solvePnP of the box corners against a square of size_m (same method as vision_geo)
bool estimate_position(
  const Detection & d, double size_m, const cv::Mat & K, const cv::Mat & dist, cv::Point3d & out);

// every detection with a known size gets a 3D position
std::vector<Located> locate(
  const std::vector<Detection> & dets, const std::vector<double> & sizes,
  const cv::Mat & K, const cv::Mat & dist);

// closest (smallest z) detection of a class, or nullptr
const Located * closest_of(const std::vector<Located> & located, int class_id);
}  // namespace lite3_vision
