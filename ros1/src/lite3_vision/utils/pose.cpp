#include "lite3_vision/pose.hpp"

#include <opencv2/calib3d.hpp>

namespace lite3_vision
{
bool estimate_position(
  const Detection & d, double size_m, const cv::Mat & K, const cv::Mat & dist, cv::Point3d & out)
{
  if (K.empty() || size_m <= 0.0) {return false;}
  const float h = static_cast<float>(size_m * 0.5);
  const std::vector<cv::Point3f> obj = {{-h, h, 0.f}, {h, h, 0.f}, {h, -h, 0.f}, {-h, -h, 0.f}};
  const float x0 = static_cast<float>(d.box.x), y0 = static_cast<float>(d.box.y);
  const float x1 = static_cast<float>(d.box.x + d.box.width);
  const float y1 = static_cast<float>(d.box.y + d.box.height);
  const std::vector<cv::Point2f> img = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
  cv::Mat rvec, tvec;
  try {
    if (!cv::solvePnP(obj, img, K, dist, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE)) {
      return false;
    }
  } catch (const cv::Exception &) {
    return false;
  }
  out = cv::Point3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  return out.z > 0.0;
}

std::vector<Located> locate(
  const std::vector<Detection> & dets, const std::vector<double> & sizes,
  const cv::Mat & K, const cv::Mat & dist)
{
  std::vector<Located> out;
  for (const auto & d : dets) {
    if (d.class_id < 0 || d.class_id >= static_cast<int>(sizes.size())) {continue;}
    cv::Point3d p;
    if (estimate_position(d, sizes[d.class_id], K, dist, p)) {out.push_back({d, p});}
  }
  return out;
}

const Located * closest_of(const std::vector<Located> & located, int class_id)
{
  const Located * best = nullptr;
  for (const auto & l : located) {
    if (l.det.class_id == class_id && (!best || l.p.z < best->p.z)) {best = &l;}
  }
  return best;
}
}  // namespace lite3_vision
