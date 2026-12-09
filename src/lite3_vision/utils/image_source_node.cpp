#include "lite3_vision/image_source_node.hpp"

#include <chrono>

#include "cv_bridge/cv_bridge.h"

namespace lite3_vision
{
ImageSourceNode::ImageSourceNode() : Node("image_source")
{
  auto src = declare_parameter<std::string>("source", "0");
  auto topic = declare_parameter<std::string>("topic", "/camera/image_raw");
  auto fps = declare_parameter<double>("fps", 15.0);
  loop_ = declare_parameter<bool>("loop", true);
  frame_id_ = declare_parameter<std::string>("frame_id", "camera");

  bool is_index = !src.empty() && std::all_of(src.begin(), src.end(), ::isdigit);
  if (is_index) {cap_.open(std::stoi(src));} else {cap_.open(src);}
  if (!cap_.isOpened()) {RCLCPP_ERROR(get_logger(), "cannot open '%s'", src.c_str());}

  pub_ = create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / fps), [this]() {tick();});
}

void ImageSourceNode::tick()
{
  cv::Mat frame;
  if (!cap_.read(frame) || frame.empty()) {
    if (loop_) {cap_.set(cv::CAP_PROP_POS_FRAMES, 0);}
    return;
  }
  std_msgs::msg::Header h;
  h.stamp = now();
  h.frame_id = frame_id_;
  pub_->publish(*cv_bridge::CvImage(h, "bgr8", frame).toImageMsg());
}
}  // namespace lite3_vision
