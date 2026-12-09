#pragma once
#include <algorithm>
#include <string>

#include <opencv2/videoio.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace lite3_vision
{
// publishes a video file or a V4L2 camera index as sensor_msgs/Image (for tests off the robot)
class ImageSourceNode : public rclcpp::Node
{
public:
  ImageSourceNode();

private:
  void tick();

  cv::VideoCapture cap_;
  bool loop_{true};
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace lite3_vision
