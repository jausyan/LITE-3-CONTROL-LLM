#pragma once
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "lite3_vision/types.hpp"

namespace lite3_vision
{
void draw_detections(
  cv::Mat & img, const std::vector<Located> & located, const std::vector<std::string> & names);
}  // namespace lite3_vision
