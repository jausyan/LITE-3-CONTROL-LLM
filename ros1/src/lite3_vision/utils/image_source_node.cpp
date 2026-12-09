#include "lite3_vision/image_source_node.hpp"

#include <algorithm>
#include <cstdlib>

#include "lite3_vision/image_convert.hpp"
#include "sensor_msgs/Image.h"

namespace lite3_vision
{
ImageSourceNode::ImageSourceNode(ros::NodeHandle & nh, ros::NodeHandle & pnh)
{
  std::string src, topic;
  pnh.param<std::string>("source", src, "0");
  pnh.param<std::string>("topic", topic, "/camera/image_raw");
  pnh.param("fps", fps_, 15.0);
  pnh.param("loop", loop_, true);
  pnh.param<std::string>("frame_id", frame_id_, "camera");

  setenv("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp", 0);   // RTSP over TCP, no packet loss
  bool is_index = !src.empty() && std::all_of(src.begin(), src.end(), ::isdigit);
  if (is_index) {cap_.open(std::stoi(src));} else {cap_.open(src);}
  if (!cap_.isOpened()) {ROS_ERROR("cannot open '%s'", src.c_str());}
  pub_ = nh.advertise<sensor_msgs::Image>(topic, 1);
}

void ImageSourceNode::run()
{
  ros::Rate rate(fps_);
  cv::Mat frame;
  while (ros::ok() && cap_.isOpened()) {
    if (!cap_.read(frame) || frame.empty()) {
      if (!loop_) {break;}
      cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
      continue;
    }
    std_msgs::Header h;
    h.stamp = ros::Time::now();
    h.frame_id = frame_id_;
    sensor_msgs::Image msg;
    to_image(h, frame, msg);
    pub_.publish(msg);
    ros::spinOnce();
    rate.sleep();
  }
}
}  // namespace lite3_vision
