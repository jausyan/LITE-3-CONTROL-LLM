#include "lite3_vision/vision_node.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <stdexcept>

#include "lite3_vision/image_convert.hpp"
#include "lite3_vision/draw.hpp"
#include "lite3_vision/pose.hpp"

namespace lite3_vision
{
static std::string topic_name(std::string s)
{
  std::replace(s.begin(), s.end(), ' ', '_');
  return s;
}

VisionNode::VisionNode(ros::NodeHandle & nh, ros::NodeHandle & pnh)
{
  load_params(pnh);
  make_publishers(nh, pnh);
  ROS_INFO("vision_lite3 ready: %zu classes", names_.size());
}

void VisionNode::load_params(ros::NodeHandle & pnh)
{
  DetectorConfig c;
  pnh.param<std::string>("model_path", c.model_path, "");
  pnh.param<std::string>("backend", c.backend, "onnxruntime");
  pnh.param("input_width", c.input_w, 320);
  pnh.param("input_height", c.input_h, 320);
  pnh.param("letterbox", c.letterbox, true);
  double conf, nms;
  pnh.param("conf_threshold", conf, 0.4);
  pnh.param("nms_threshold", nms, 0.45);
  c.conf = static_cast<float>(conf);
  c.nms = static_cast<float>(nms);

  // Fail with a readable message instead of an OpenCV/ORT stack trace: the
  // weights are copied by hand (sync_robot.sh does not copy models/).
  if (c.model_path.empty()) {
    throw std::runtime_error(
      "model_path is empty - copy the ONNX to the robot and set model_path in "
      "src/lite3_vision/config/vision_lite3.yaml");
  }
  if (!std::ifstream(c.model_path).good()) {
    throw std::runtime_error("model_path does not exist: " + c.model_path);
  }
  detector_.reset(new Detector(c));

  pnh.param("class_names", names_, std::vector<std::string>());
  pnh.param("object_size_m", sizes_, std::vector<double>());
  if (names_.empty()) {
    throw std::runtime_error("class_names is empty - it must match the model");
  }
  if (!sizes_.empty() && sizes_.size() != names_.size()) {
    ROS_WARN("object_size_m has %zu entries, class_names has %zu; "
      "sizes are padded/truncated, check vision_lite3.yaml",
      sizes_.size(), names_.size());
  }
  sizes_.resize(names_.size(), 0.0);          // size 0 = class ignored

  std::vector<double> k, d;
  pnh.param("camera_matrix", k, std::vector<double>{600, 0, 320, 0, 600, 240, 0, 0, 1});
  pnh.param("distortion_coeffs", d, std::vector<double>(5, 0.0));
  K_ = cv::Mat(3, 3, CV_64F, k.data()).clone();
  dist_ = cv::Mat(d, true).reshape(1, 1).clone();
  pnh.param("use_camera_info", use_camera_info_, false);

  pnh.param("confirm_n", confirm_n_, 5);
  pnh.param("confirm_m", confirm_m_, 8);
  pnh.param<std::string>("pose_frame_id", frame_id_, "camera");
  pnh.param("publish_image", publish_image_, true);
}

void VisionNode::make_publishers(ros::NodeHandle & nh, ros::NodeHandle & pnh)
{
  for (const auto & n : names_) {
    auto t = topic_name(n);
    target_pubs_.push_back(nh.advertise<geometry_msgs::PoseStamped>("/vision_lite3/target/" + t, 1));
    confirm_pubs_.push_back(nh.advertise<std_msgs::Bool>("/vision_lite3/confirmed/" + t, 1));
    confirmers_.emplace_back(confirm_n_, confirm_m_);
  }
  det_pub_ = nh.advertise<lite3_msgs::DetectionArray>("/vision_lite3/detections", 1);
  img_pub_ = nh.advertise<sensor_msgs::Image>("/vision_lite3/image", 1);

  std::string image_topic, info_topic;
  pnh.param<std::string>("image_topic", image_topic, "/camera/image_raw");
  pnh.param<std::string>("camera_info_topic", info_topic, "/camera/camera_info");
  img_sub_ = nh.subscribe(image_topic, 1, &VisionNode::on_image, this);
  if (use_camera_info_) {info_sub_ = nh.subscribe(info_topic, 1, &VisionNode::on_camera_info, this);}
}

void VisionNode::on_camera_info(const sensor_msgs::CameraInfo::ConstPtr & msg)
{
  K_ = cv::Mat::eye(3, 3, CV_64F);
  K_.at<double>(0, 0) = msg->K[0];
  K_.at<double>(0, 2) = msg->K[2];
  K_.at<double>(1, 1) = msg->K[4];
  K_.at<double>(1, 2) = msg->K[5];
  dist_ = cv::Mat(msg->D, true).reshape(1, 1).clone();
  info_sub_.shutdown();                                 // intrinsics are fixed: read once
}

void VisionNode::on_image(const sensor_msgs::Image::ConstPtr & msg)
{
  cv::Mat frame;
  if (!to_bgr(*msg, frame)) {
    ROS_WARN_THROTTLE(5.0, "unsupported image encoding '%s'", msg->encoding.c_str());
    return;
  }
  auto t0 = std::chrono::steady_clock::now();
  auto dets = detector_->infer(frame);
  auto located = locate(dets, sizes_, K_, dist_);
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ROS_INFO_THROTTLE(5.0, "inference+pose %.1f ms", ms);

  publish_targets(located, msg->header);
  publish_detections(located, msg->header);
  if (publish_image_) {
    draw_detections(frame, located, names_);
    sensor_msgs::Image out;
    to_image(msg->header, frame, out);
    img_pub_.publish(out);
  }
}

void VisionNode::publish_targets(const std::vector<Located> & located, const std_msgs::Header & h)
{
  for (size_t c = 0; c < names_.size(); ++c) {
    geometry_msgs::PoseStamped m;            // all zeros = not detected
    m.header = h;
    m.header.frame_id = frame_id_;
    m.pose.orientation.w = 1.0;
    const Located * l = closest_of(located, static_cast<int>(c));
    if (l) {
      m.pose.position.x = l->p.x;
      m.pose.position.y = l->p.y;
      m.pose.position.z = l->p.z;
    }
    target_pubs_[c].publish(m);

    std_msgs::Bool b;
    b.data = confirmers_[c].update(l != nullptr);
    confirm_pubs_[c].publish(b);
  }
}

void VisionNode::publish_detections(const std::vector<Located> & located, const std_msgs::Header & h)
{
  lite3_msgs::DetectionArray arr;
  arr.header = h;
  for (const auto & l : located) {
    lite3_msgs::Detection d;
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
  det_pub_.publish(arr);
}
}  // namespace lite3_vision
