#pragma once
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/PoseStamped.h"
#include "lite3_msgs/DetectionArray.h"
#include "lite3_vision/confirm.hpp"
#include "lite3_vision/detector.hpp"
#include "ros/ros.h"
#include "sensor_msgs/CameraInfo.h"
#include "sensor_msgs/Image.h"
#include "std_msgs/Bool.h"

namespace lite3_vision
{
class VisionNode
{
public:
  VisionNode(ros::NodeHandle & nh, ros::NodeHandle & pnh);

private:
  void load_params(ros::NodeHandle & pnh);
  void make_publishers(ros::NodeHandle & nh, ros::NodeHandle & pnh);
  void on_image(const sensor_msgs::Image::ConstPtr & msg);
  void on_camera_info(const sensor_msgs::CameraInfo::ConstPtr & msg);
  void publish_targets(const std::vector<Located> & located, const std_msgs::Header & h);
  void publish_detections(const std::vector<Located> & located, const std_msgs::Header & h);

  std::unique_ptr<Detector> detector_;
  std::vector<std::string> names_;
  std::vector<double> sizes_;
  cv::Mat K_, dist_;
  bool use_camera_info_{false}, publish_image_{true};
  int confirm_n_{5}, confirm_m_{8};
  std::string frame_id_;

  std::vector<ros::Publisher> target_pubs_, confirm_pubs_;
  std::vector<Confirmer> confirmers_;
  ros::Publisher det_pub_, img_pub_;
  ros::Subscriber img_sub_, info_sub_;
};
}  // namespace lite3_vision
