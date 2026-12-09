#include "lite3_vision/image_convert.hpp"

#include <cstring>

#include <opencv2/imgproc.hpp>

namespace lite3_vision
{
bool to_bgr(const sensor_msgs::Image & msg, cv::Mat & out)
{
  int type;
  if (msg.encoding == "bgr8" || msg.encoding == "rgb8") {type = CV_8UC3;}
  else if (msg.encoding == "mono8") {type = CV_8UC1;}
  else {return false;}
  if (msg.data.size() < static_cast<size_t>(msg.step) * msg.height) {return false;}
  cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), type,
    const_cast<uint8_t *>(msg.data.data()), msg.step);
  if (msg.encoding == "rgb8") {cv::cvtColor(view, out, cv::COLOR_RGB2BGR);}
  else if (msg.encoding == "mono8") {cv::cvtColor(view, out, cv::COLOR_GRAY2BGR);}
  else {out = view.clone();}
  return true;
}

void to_image(const std_msgs::Header & h, const cv::Mat & bgr, sensor_msgs::Image & out)
{
  out.header = h;
  out.height = static_cast<uint32_t>(bgr.rows);
  out.width = static_cast<uint32_t>(bgr.cols);
  out.encoding = "bgr8";
  out.is_bigendian = 0;
  out.step = static_cast<uint32_t>(bgr.cols * 3);
  out.data.resize(static_cast<size_t>(out.step) * out.height);
  cv::Mat dst(bgr.rows, bgr.cols, CV_8UC3, out.data.data(), out.step);
  bgr.copyTo(dst);
}
}  // namespace lite3_vision
