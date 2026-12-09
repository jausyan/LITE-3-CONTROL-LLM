#pragma once
#include <string>

#include <opencv2/videoio.hpp>

#include "ros/ros.h"

namespace lite3_vision
{
// Publishes an RTSP stream, video file or V4L2 index as sensor_msgs/Image.
// Lite3: source = rtsp://192.168.1.120:8554/test
class ImageSourceNode
{
public:
  ImageSourceNode(ros::NodeHandle & nh, ros::NodeHandle & pnh);
  void run();

private:
  cv::VideoCapture cap_;
  bool loop_{true};
  double fps_{15.0};
  std::string frame_id_;
  ros::Publisher pub_;
};
}  // namespace lite3_vision
