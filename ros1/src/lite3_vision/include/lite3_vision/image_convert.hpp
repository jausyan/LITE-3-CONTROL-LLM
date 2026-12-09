#pragma once
#include <opencv2/core.hpp>

#include "sensor_msgs/Image.h"
#include "std_msgs/Header.h"

namespace lite3_vision
{
// sensor_msgs/Image (bgr8, rgb8, mono8) -> BGR cv::Mat. No cv_bridge: it links another OpenCV than the system one.
bool to_bgr(const sensor_msgs::Image & msg, cv::Mat & out);

// BGR cv::Mat -> sensor_msgs/Image (bgr8)
void to_image(const std_msgs::Header & h, const cv::Mat & bgr, sensor_msgs::Image & out);
}  // namespace lite3_vision
