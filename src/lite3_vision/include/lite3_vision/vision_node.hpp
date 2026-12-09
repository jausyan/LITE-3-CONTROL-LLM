#pragma once
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "lite3_msgs/msg/detection_array.hpp"
#include "lite3_vision/confirm.hpp"
#include "lite3_vision/detector.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"

namespace lite3_vision
{
class VisionNode : public rclcpp::Node
{
public:
  VisionNode();

private:
  void load_params();
  void make_publishers();
  void on_image(const sensor_msgs::msg::Image::SharedPtr msg);
  void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void publish_targets(const std::vector<Located> & located, const std_msgs::msg::Header & h);
  void publish_detections(const std::vector<Located> & located, const std_msgs::msg::Header & h);

  std::unique_ptr<Detector> detector_;
  std::vector<std::string> names_;
  std::vector<double> sizes_;
  cv::Mat K_, dist_;
  bool use_camera_info_{false}, publish_image_{true};
  int confirm_n_{5}, confirm_m_{8};
  std::string frame_id_;

  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> target_pubs_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> confirm_pubs_;
  std::vector<Confirmer> confirmers_;
  rclcpp::Publisher<lite3_msgs::msg::DetectionArray>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
};
}  // namespace lite3_vision
