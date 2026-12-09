#include "lite3_vision/draw.hpp"

#include <cstdio>

#include <opencv2/imgproc.hpp>

namespace lite3_vision
{
void draw_detections(
  cv::Mat & img, const std::vector<Located> & located, const std::vector<std::string> & names)
{
  for (const auto & l : located) {
    cv::rectangle(img, l.det.box, cv::Scalar(0, 255, 0), 2);
    char text[96];
    std::snprintf(text, sizeof(text), "%s %.2f z=%.2fm", names[l.det.class_id].c_str(),
      l.det.conf, l.p.z);
    cv::putText(img, text, cv::Point(l.det.box.x, std::max(14, l.det.box.y - 4)),
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
  }
  cv::drawMarker(img, cv::Point(img.cols / 2, img.rows / 2), cv::Scalar(0, 0, 255),
    cv::MARKER_CROSS, 20, 1);
}
}  // namespace lite3_vision
