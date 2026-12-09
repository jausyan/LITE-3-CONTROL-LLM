#include "lite3_vision/vision_node.hpp"

#include <algorithm>
#include <chrono>

#include "cv_bridge/cv_bridge.h"
#include "lite3_vision/draw.hpp"
#include "lite3_vision/pose.hpp"

namespace lite3_vision
{
static std::string topic_name(std::string s)
{
  std::replace(s.begin(), s.end(), ' ', '_');
  return s;
}

VisionNode::VisionNode() : Node("vision_lite3")
{
  load_params();
  make_publishers();
  RCLCPP_INFO(get_logger(), "vision_lite3 ready: %zu classes", names_.size());
}

void VisionNode::load_params()
{
  DetectorConfig c;
  c.model_path = declare_parameter<std::string>("model_path", "");
  c.backend = declare_parameter<std::string>("backend", "onnxruntime");
  c.input_w = declare_parameter<int>("input_width", 320);
  c.input_h = declare_parameter<int>("input_height", 320);
  c.letterbox = declare_parameter<bool>("letterbox", true);
  c.conf = static_cast<float>(declare_parameter<double>("conf_threshold", 0.4));
  c.nms = static_cast<float>(declare_parameter<double>("nms_threshold", 0.45));
  detector_.reset(new Detector(c));

  names_ = declare_parameter<std::vector<std::string>>("class_names", std::vector<std::string>());
  sizes_ = declare_parameter<std::vector<double>>("object_size_m", std::vector<double>());
  sizes_.resize(names_.size(), 0.0);          // size 0 = class ignored

  auto k = declare_parameter<std::vector<double>>(
    "camera_matrix", std::vector<double>{600, 0, 320, 0, 600, 240, 0, 0, 1});
  auto d = declare_parameter<std::vector<double>>("distortion_coeffs", std::vector<double>(5, 0.0));
  K_ = cv::Mat(3, 3, CV_64F, k.data()).clone();
  dist_ = cv::Mat(d, true).reshape(1, 1).clone();
  use_camera_info_ = declare_parameter<bool>("use_camera_info", false);

  confirm_n_ = declare_parameter<int>("confirm_n", 5);
  confirm_m_ = declare_parameter<int>("confirm_m", 8);
  frame_id_ = declare_parameter<std::string>("pose_frame_id", "camera");
  publish_image_ = declare_parameter<bool>("publish_image", true);
}

void VisionNode::make_publishers()
{
  for (const auto & n : names_) {
    auto t = topic_name(n);
    target_pubs_.push_back(create_publisher<geometry_msgs::msg::PoseStamped>(
      "/vision_lite3/target/" + t, 10));
    confirm_pubs_.push_back(create_publisher<std_msgs::msg::Bool>(
      "/vision_lite3/confirmed/" + t, 10));
    confirmers_.emplace_back(confirm_n_, confirm_m_);
  }
  det_pub_ = create_publisher<lite3_msgs::msg::DetectionArray>("/vision_lite3/detections", 10);
  img_pub_ = create_publisher<sensor_msgs::msg::Image>("/vision_lite3/image", 1);

  auto image_topic = declare_parameter<std::string>("image_topic", "/camera/image_raw");
  img_sub_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic, rclcpp::SensorDataQoS(),
    std::bind(&VisionNode::on_image, this, std::placeholders::_1));
  if (use_camera_info_) {
    auto info_topic = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, 1, std::bind(&VisionNode::on_camera_info, this, std::placeholders::_1));
  }
}

void VisionNode::on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  K_ = cv::Mat::eye(3, 3, CV_64F);
  K_.at<double>(0, 0) = msg->k[0];
  K_.at<double>(0, 2) = msg->k[2];
  K_.at<double>(1, 1) = msg->k[4];
  K_.at<double>(1, 2) = msg->k[5];
  dist_ = cv::Mat(msg->d, true).reshape(1, 1).clone();
  info_sub_.reset();                                    // intrinsics are fixed: read once
}

void VisionNode::on_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
  cv::Mat frame;
  try {
    frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
    return;
  }
  auto t0 = std::chrono::steady_clock::now();
  auto dets = detector_->infer(frame);
  auto located = locate(dets, sizes_, K_, dist_);
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "inference+pose %.1f ms", ms);

  publish_targets(located, msg->header);
  publish_detections(located, msg->header);
  if (publish_image_) {
    draw_detections(frame, located, names_);
    img_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", frame).toImageMsg());
  }
}

void VisionNode::publish_targets(const std::vector<Located> & located, const std_msgs::msg::Header & h)
{
  for (size_t c = 0; c < names_.size(); ++c) {
    geometry_msgs::msg::PoseStamped m;       // all zeros = not detected
    m.header = h;
    m.header.frame_id = frame_id_;
    m.pose.orientation.w = 1.0;
    const Located * l = closest_of(located, static_cast<int>(c));
    if (l) {
      m.pose.position.x = l->p.x;
      m.pose.position.y = l->p.y;
      m.pose.position.z = l->p.z;
    }
    target_pubs_[c]->publish(m);

    std_msgs::msg::Bool b;
    b.data = confirmers_[c].update(l != nullptr);
    confirm_pubs_[c]->publish(b);
  }
}

void VisionNode::publish_detections(const std::vector<Located> & located, const std_msgs::msg::Header & h)
{
  lite3_msgs::msg::DetectionArray arr;
  arr.header = h;
  for (const auto & l : located) {
    lite3_msgs::msg::Detection d;
    d.class_name = names_[l.det.class_id];
    d.confidence = l.det.conf;
    d.x = l.det.box.x;
    d.y = l.det.box.y;
    d.w = l.det.box.width;
    d.h = l.det.box.height;
    d.position.x = l.p.x;
    d.position.y = l.p.y;
    d.position.z = l.p.z;
    arr.detections.push_back(d);
  }
  det_pub_->publish(arr);
}
}  // namespace lite3_vision
