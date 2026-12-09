#include "lite3_vision/detector.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <opencv2/imgproc.hpp>

namespace lite3_vision
{
cv::Mat make_input(const cv::Mat & frame, const DetectorConfig & c, Letterbox & lb)
{
  lb = Letterbox();
  cv::Mat in = frame;
  if (c.letterbox) {
    lb.scale = std::min(
      static_cast<float>(c.input_w) / frame.cols, static_cast<float>(c.input_h) / frame.rows);
    int nw = static_cast<int>(std::round(frame.cols * lb.scale));
    int nh = static_cast<int>(std::round(frame.rows * lb.scale));
    lb.pad_x = (c.input_w - nw) / 2;
    lb.pad_y = (c.input_h - nh) / 2;
    cv::Mat resized;
    cv::resize(frame, resized, cv::Size(nw, nh));
    in = cv::Mat(c.input_h, c.input_w, CV_8UC3, cv::Scalar(114, 114, 114));
    resized.copyTo(in(cv::Rect(lb.pad_x, lb.pad_y, nw, nh)));
  }
  cv::Mat blob;
  cv::dnn::blobFromImage(
    in, blob, 1.0 / 255.0, cv::Size(c.input_w, c.input_h), cv::Scalar(), true, false);
  return blob;
}

std::vector<Detection> decode_yolo(
  const cv::Mat & out, const cv::Size & frame, const DetectorConfig & c, const Letterbox & lb)
{
  std::vector<Detection> result;
  if (out.dims != 3) {return result;}
  const int d1 = out.size[1], d2 = out.size[2];
  const bool cf = d1 < d2;                 // channels first: [1, 4+classes, N]
  const int n = cf ? d2 : d1;
  const int nf = cf ? d1 : d2;
  if (nf < 5) {return result;}
  const int nc = nf - 4;

  const float sx = c.letterbox ? 1.f / lb.scale : static_cast<float>(frame.width) / c.input_w;
  const float sy = c.letterbox ? 1.f / lb.scale : static_cast<float>(frame.height) / c.input_h;
  const float px = c.letterbox ? static_cast<float>(lb.pad_x) : 0.f;
  const float py = c.letterbox ? static_cast<float>(lb.pad_y) : 0.f;
  auto at = [&](int i, int f) {return cf ? out.at<float>(0, f, i) : out.at<float>(0, i, f);};

  std::map<int, std::vector<int>> by_class;     // indices into cand
  std::vector<Detection> cand;
  for (int i = 0; i < n; ++i) {
    int best = -1;
    float score = 0.f;
    for (int k = 0; k < nc; ++k) {
      if (at(i, 4 + k) > score) {score = at(i, 4 + k); best = k;}
    }
    if (best < 0 || score < c.conf) {continue;}
    float cx = at(i, 0), cy = at(i, 1), w = at(i, 2), h = at(i, 3);
    cv::Rect box(
      static_cast<int>((cx - 0.5f * w - px) * sx), static_cast<int>((cy - 0.5f * h - py) * sy),
      static_cast<int>(w * sx), static_cast<int>(h * sy));
    box &= cv::Rect(0, 0, frame.width, frame.height);
    if (box.width <= 0 || box.height <= 0) {continue;}
    by_class[best].push_back(static_cast<int>(cand.size()));
    cand.push_back({best, score, box});
  }

  for (const auto & kv : by_class) {
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    for (int idx : kv.second) {boxes.push_back(cand[idx].box); scores.push_back(cand[idx].conf);}
    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, scores, c.conf, c.nms, keep);
    for (int k : keep) {result.push_back(cand[kv.second[k]]);}
  }
  return result;
}

Detector::Detector(const DetectorConfig & c) : cfg_(c)
{
  backend_ = make_backend(c.backend, c.model_path);
}

std::vector<Detection> Detector::infer(const cv::Mat & frame)
{
  Letterbox lb;
  cv::Mat blob = make_input(frame, cfg_, lb);
  cv::Mat out;
  if (!backend_->forward(blob, out)) {return {};}
  return decode_yolo(out, frame.size(), cfg_, lb);
}
}  // namespace lite3_vision
